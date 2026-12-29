"""Experimental relative visual servo for the isolated MissionBench inspection probes."""

import base64
import io
import json
from PIL import Image
from relative import infer, options


def structured(instruction, photo, properties):
    schema = dict(
        type="object",
        properties=properties,
        required=list(properties),
        additionalProperties=False,
    )
    url = "data:image/jpeg;base64," + base64.b64encode(photo).decode("ascii")
    reply = infer(
        dict(
            model="local",
            temperature=0,
            stream=False,
            max_tokens=110,
            messages=[
                dict(
                    role="user",
                    content=[
                        dict(type="text", text=instruction),
                        dict(type="image_url", image_url=dict(url=url)),
                    ],
                )
            ],
            response_format=dict(
                type="json_schema",
                json_schema=dict(name="evidence", strict=True, schema=schema),
            ),
        )
    )
    if not isinstance(reply, dict) or set(reply) != set(properties):
        raise ValueError("invalid visual response")
    return reply


def locate(brief, sample):
    task = json.dumps(brief.instruction, ensure_ascii=False)
    query = (
        "Localize one visible object needed for this task: "
        + task
        + " Choose the visible detail if you can locate it precisely. Otherwise select its visible "
        "parent object even when it is cropped by the image edge. Name the chosen physical thing "
        "in a few words. 'object' means a larger carrier, 'detail' means the specific part. "
        "Only use 'missing' if neither is visible. Return its bounding box [left,top,right,bottom] "
        "normalized to 0..1000. Return [0,0,0,0] for missing. No flight commands."
    )
    return structured(
        query,
        sample,
        dict(
            label=dict(type="string", maxLength=48),
            kind=dict(type="string", enum=["object", "detail", "missing"]),
            bbox_2d=dict(
                type="array",
                items=dict(type="integer", minimum=0, maximum=1000),
                minItems=4,
                maxItems=4,
            ),
        ),
    )


def region(evidence):
    box = evidence["bbox_2d"]
    if (
        not isinstance(box, list)
        or len(box) != 4
        or any(type(n) is not int or n < 0 or n > 1000 for n in box)
    ):
        raise ValueError("bad pixel coordinates")
    if evidence["kind"] == "missing":
        return None
    if evidence["kind"] not in ("object", "detail"):
        raise ValueError("bad visibility")
    l, t, r, b = box
    if l >= r or t >= b:
        return None
    return (l + r) / 2000.0, (t + b) / 2000.0, (r - l) / 1000.0, (b - t) / 1000.0


def verify(brief, photo, roi):
    u, v, w, h = roi
    img = Image.open(io.BytesIO(photo)).convert("RGB")
    width, height = img.size
    crop = img.crop(
        (
            max(0, int((u - max(w, 0.10)) * width)),
            max(0, int((v - max(h, 0.12)) * height)),
            min(width, int((u + max(w, 0.10)) * width)),
            min(height, int((v + max(h, 0.12)) * height)),
        )
    )
    crop.thumbnail((1100, 760))
    stream = io.BytesIO()
    crop.save(stream, format="JPEG", quality=96)
    prompt = (
        "Verify only what can be clearly seen in this crop. Task: "
        + json.dumps(brief.instruction)
        + " Mark complete only if the task's requested visual condition is met. If text is required and "
        "any character is unreadable, use incomplete with an empty answer. No guesses."
    )
    reply = structured(
        prompt,
        stream.getvalue(),
        dict(
            verdict=dict(type="string", enum=["complete", "incomplete"]),
            answer=dict(type="string", maxLength=64),
        ),
    )
    if reply["verdict"] not in ("complete", "incomplete") or not isinstance(
        reply["answer"], str
    ):
        raise ValueError("bad check")
    return reply


def steer(brief, roi, history, detail=False):
    """Control the centre error with image coordinates, never world coordinates."""

    def change(op, wanted):
        allowed = [item for item in options(brief) if item.startswith(op + " ")]
        return min(allowed, key=lambda item: abs(float(item.split()[1]) - wanted))

    if not roi:
        reverse = {
            "move_down": "move_up",
            "move_up": "move_down",
            "move_forward": "move_backward",
            "move_backward": "move_forward",
            "strafe_left": "strafe_right",
            "strafe_right": "strafe_left",
        }
        if not history:
            return None
        op, n = history[-1]["action"].split()
        if op not in reverse or history[-1]["observation"]["kind"] == "missing":
            return None
        return change(reverse[op], float(n))
    x, y, w, h = roi
    scale = max(w, h * 0.5625)
    if detail and scale > 0.36 or not detail and scale > 0.80:
        return None
    # Small details occupy less of an image than their parent. Slow down on approach.
    base = brief.step_m * (0.25 if detail or scale > 0.20 else 0.5)
    if abs(x - 0.5) > 0.105:
        return change(
            "strafe_right" if x > 0.5 else "strafe_left",
            base * min(1.0, abs(x - 0.5) * 3),
        )
    if y < 0.42:
        return change("move_forward", base)
    if y > 0.57:
        return change("move_down", base)
    last = history[-1]["action"].split()[0] if history else ""
    return change(
        "move_down" if last == "move_forward" else "move_forward", base * 0.65
    )


def decide(brief, photo, sample, history):
    evidence = locate(brief, sample)
    roi = region(evidence)
    check = None
    detail = evidence["kind"] == "detail"
    if (
        roi
        and (detail or max(roi[2:]) >= 0.26)
        and abs(roi[0] - 0.5) < 0.22
        and abs(roi[1] - 0.5) < 0.22
    ):
        check = verify(brief, photo, roi)
        if check["verdict"] == "complete":
            return dict(
                action="finish",
                observation=evidence,
                answer=check["answer"],
                verification=check,
            )
    step = steer(brief, roi, history, detail)
    return dict(action=step, observation=evidence, answer="", verification=check)


def _normal_read(value):
    return " ".join(value.split()).casefold()


def confirm_read(brief, step, history, photo):
    """Second *view* for literal reading tasks. No answer text is ever sent to the second query."""
    import hashlib
    from relative import DONE

    evidence = step["observation"]
    roi = region(evidence)
    prior = []
    for offset, item in enumerate(reversed(history[-3:]), 1):
        if item["observation"]["kind"] == "missing":
            break
        if item.get("reading"):
            prior.append((offset, item["reading"]))
    if step["action"] != DONE:
        if not prior:
            return step
        # After the first read, never resume a full-size approach. If the
        # second view does not verify a large carrier, end this attempt.
        step["answer"] = ""
        step["agreement"] = "unresolved"
        op = (step["action"] or "").split(" ", 1)[0]
        if (
            not roi
            or prior[-1][0] >= 2
            or not op
            or max(roi[2], roi[3] * 0.5625) >= 0.42
            or (op in ("move_forward", "move_down") and max(roi[2:]) >= 0.4)
        ):
            step["action"] = None
            return step
        step["action"] = min(
            (s for s in options(brief) if s.startswith(op + " ")),
            key=lambda s: float(s.split()[1]),
        )
        step["agreement"] = "awaiting_another_view"
        return step
    read = _normal_read(step["answer"])
    fingerprint = hashlib.sha256(photo).hexdigest()
    previous = [item for _, item in prior if item["frame"] != fingerprint]
    step["reading"] = dict(frame=fingerprint, text=step["answer"])
    x, y, w, h = roi
    aligned = abs(x - 0.5) <= 0.12 and abs(y - 0.5) <= 0.15
    if read and aligned and any(_normal_read(v["text"]) == read for v in previous):
        step["agreement"] = "confirmed"
        return step
    step["agreement"] = "awaiting_another_view"
    step["answer"] = ""
    step["action"] = None
    # Bounded attempt count and an actual small movement, never re-ask on the same crop.
    if (prior and prior[-1][0] >= 2) or max(w, h * 0.5625) > 0.42:
        step["agreement"] = "unresolved"
        return step
    if abs(x - 0.5) > 0.12:
        direction = "strafe_right" if x > 0.5 else "strafe_left"
    elif y > 0.56:
        direction = "move_down"
    elif y < 0.44:
        direction = "move_forward"
    else:
        direction = "strafe_left" if x < 0.5 else "strafe_right"
    candidates = [s for s in options(brief) if s.startswith(direction + " ")]
    step["action"] = min(candidates, key=lambda s: float(s.split()[1]))
    return step

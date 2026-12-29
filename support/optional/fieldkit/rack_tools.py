"""Use measured face geometry for motion. Only pixels and receipts supply goods IDs."""

import math
import time

import cv2 as cv


def layout(field):
    points = {}
    for (x, y0, y1), faces in zip(field["racks"], field["faces"]):
        for side, face in zip((1, -1), faces):
            for j, z in enumerate(field["levels"]):
                for i, off in enumerate(field["offsets"]):
                    key = face + str(1 + i + j * len(field["offsets"]))
                    y = y1 - off if side == 1 else y0 + off
                    points[key] = dict(
                        scan=[
                            x - side * field["standoff"],
                            y,
                            z,
                            0 if side == 1 else math.pi,
                        ],
                        plane=x,
                    )
    return points


def route(field, only=None):
    points = layout(field)
    path = []
    current = field["home"]
    cruise = field["cruise"]

    # Axis-aligned aisle graph. Cross each vertical barrier through a free end.
    def move(pt, label=""):
        nonlocal current
        x, y = pt[:2]
        for wall, lo, hi in sorted(field["racks"], reverse=x < current[0]):
            if (current[0] - wall) * (x - wall) >= 0:
                continue
            clear = min(
                [lo - 0.53, hi + 0.53], key=lambda c: abs(c - current[1]) + abs(c - y)
            )
            end = wall + math.copysign(field["standoff"], x - current[0])
            if abs(end - x) < 0.14:
                end = x
            path.append(dict(point=[current[0], clear, cruise, pt[3]], slot=""))
            path.append(dict(point=[end, clear, cruise, pt[3]], slot=""))
            current = [end, clear]
        path.append(dict(point=pt, slot=label))
        current = pt

    if only:
        for key in only if isinstance(only, list) else [only]:
            move(points[key]["scan"], key)
    else:
        for faces in field["faces"]:
            for face in faces:
                keys = [k for k in points if k.startswith(face)]
                columns = sorted(
                    {points[k]["scan"][1] for k in keys},
                    reverse=current[1] > field["size"][1] / 2,
                )
                for i, y in enumerate(columns):
                    for k in sorted(
                        [k for k in keys if points[k]["scan"][1] == y],
                        key=lambda k: points[k]["scan"][2],
                        reverse=i % 2 == 0,
                    ):
                        move(points[k]["scan"], k)
    move([*field["finish"], cruise, 0])
    return path


def candidates(image):
    if image is None:
        raise ValueError("missing image")
    if hasattr(cv, "wechat_qrcode_WeChatQRCode"):
        raw, boxes = cv.wechat_qrcode_WeChatQRCode().detectAndDecode(image)
    else:
        detector = cv.QRCodeDetector()
        ok, raw, boxes, _ = detector.detectAndDecodeMulti(image)
        if not ok:
            text, box, _ = detector.detectAndDecode(image)
            raw, boxes = [text], [box]
    result = {}
    h, w = image.shape[:2]
    for index, text in enumerate(raw):
        if not (
            text.isascii()
            and text.isdecimal()
            and len(text) <= 2
            and 1 <= int(text) <= 24
        ):
            continue
        pts = boxes[index].reshape(-1, 2)
        x, y = pts.mean(axis=0)
        offset = math.hypot(2 * x / w - 1, 2 * y / h - 1)
        if math.isfinite(offset):
            result[int(text)] = min(
                result.get(int(text), float("inf")), round(offset, 3)
            )
    return [dict(id=k, offset=v) for k, v in result.items()]


def decode(image):
    rows = candidates(image)
    return rows[0]["id"] if len(rows) == 1 else None


def beam(field, key, v):
    obj = layout(field)[key]
    _, y, z, _ = obj["scan"]
    dx = obj["plane"] - v.xyz[0]
    if abs(math.cos(v.yaw)) < 0.9 or dx * math.cos(v.yaw) < 0:
        return False
    py = v.xyz[1] + dx * math.tan(v.yaw)
    pz = v.xyz[2] + v.ground - dx * math.tan(v.pitch) / math.cos(v.yaw)
    return max(abs(py - y), abs(pz - z)) < field["card_width"] / 2 - 0.003


def snapshot(ctx, key, trial, previous):
    import os
    import numpy as np

    try:
        with ctx.v.camera_path.open("rb") as stream:
            stamp = os.fstat(stream.fileno()).st_mtime_ns
            if stamp <= previous or not 0 <= time.time_ns() - stamp <= 500_000_000:
                return previous, []
            image = cv.imdecode(
                np.frombuffer(stream.read(), dtype=np.uint8), cv.IMREAD_COLOR
            )
    except FileNotFoundError:
        return previous, []
    if image is None:
        return previous, []
    if not cv.imwrite(str(ctx.out / f"{key}-{trial}.png"), image):
        raise OSError("cannot save observation")
    return stamp, candidates(image[104:376, 184:456])


def classify(observed, goods, request, selected, aligned):
    if not aligned or not observed:
        return "TARGET_LOST", []
    fresh = [item["id"] for item in observed if str(item["id"]) not in goods]
    if not fresh:
        return "DUPLICATE_OBSERVATION", []
    valid = [
        i
        for i in fresh
        if (not request or i == request) and (not selected or i == selected)
    ]
    if not valid:
        return "TARGET_MISMATCH", []
    return ("TARGET_AMBIGUOUS" if len(observed) > 1 else ""), valid


def read_slot(ctx, key, point):
    from disturbances import perturb
    from supervisor import hold_position

    v, fly, agent = ctx.v, ctx.fly, ctx.supervisor
    stamp = misses = trial = 0
    selected = None
    while True:
        fly.goto(
            point,
            "inspect",
            0.050 if trial == 0 else 0.034,
            0.16 if trial == 0 else 0.28,
        )
        stamp, raw = snapshot(ctx, key, trial, stamp)
        observed, fault = perturb(agent.scenario, ctx.goods, trial, raw)
        aligned = beam(ctx.field, key, v)
        code, valid = classify(observed, ctx.goods, ctx.request, selected, aligned)
        ref = agent.log(
            "frame",
            trial=trial,
            stamp=stamp,
            raw=raw,
            observed=observed,
            fault=fault,
            aligned=aligned,
            code=code,
            selected=selected,
        )
        if not code:
            number = valid[0]
            break
        trial += 1
        misses += 1
        if code != "TARGET_AMBIGUOUS" and misses < 3:
            agent.retry(code)
            continue
        actions = [f"select_{n}" for n in valid] + ["rescan"]
        choice = agent.decide(
            code,
            actions,
            point,
            dict(
                frame=ref, candidates=observed, requested=ctx.request, aligned=aligned
            ),
        )
        misses = 0
        if choice.startswith("select_"):
            selected = int(choice.split("_")[1])
        else:
            selected = None
            # Same rack standoff and altitude. Shift within the current column, then re-centre.
            view = point.copy()
            view[1] += 0.08 if point[1] < ctx.field["size"][1] / 2 else -0.08
            fly.goto(view, "rescan", 0.028, 0.16)
            agent.log("view", position=v.xyz)
    ctx.indicator = key
    start = v.timestamp * 1e-9
    ctx.led_until = start + 1
    try:
        while v.timestamp * 1e-9 - start < ctx.field["lamp_seconds"]:
            hold_position(ctx, point, "indicate")
            if not beam(ctx.field, key, v):
                raise ValueError("beam left QR at " + key)
    finally:
        ctx.indicator = ""
    ctx.goods[str(number)] = key
    agent.log("commit", item=number, frame=ref)
    ctx.event("read", slot=key, item=number, trial=trial)


def traverse(ctx):
    for item in ctx.route:
        pt = item["point"].copy()
        ctx.label = item["slot"]
        if ctx.label:
            pt[2] -= ctx.v.ground
            read_slot(ctx, ctx.label, pt)
        else:
            ctx.fly.goto(pt)

"""Experimental visual approach check for previously seen, non-reading inspections.

Area is a visual proxy for progress on a rigid object, never a distance certificate.
No simulator pose, ground truth, prior flight actions or reference answers are inputs.
"""

import re
from dataclasses import replace

from grounding import locate, region, steer, verify
from relative import DONE, options


def requested(brief):
    return bool(
        re.search(
            r"\b(close to|closer to|near to|approach|up close|up to)\b",
            brief.instruction,
            re.IGNORECASE,
        )
    )


def label(obs):
    return " ".join(obs["label"].casefold().split())


def compatible(obs, history):
    roi = region(obs)
    if not roi or not label(obs):
        return False
    if not history:
        return True
    first = history[0]["observation"]
    old = region(history[-1]["observation"])
    if not old or label(first) != label(obs):
        return False
    # Reject switches between a small object and an encompassing scene region.
    ratio = roi[2] * roi[3] / (old[2] * old[3])
    return 0.25 <= ratio <= 4


def progress(obs, history):
    if not compatible(obs, history):
        return {"status": "lost", "area_ratio": None}
    x, y, w, h = region(obs)
    initial = region(history[0]["observation"]) if history else (x, y, w, h)
    ratio = w * h / (initial[2] * initial[3])
    centered = abs(x - 0.5) <= 0.10 and abs(y - 0.5) <= 0.13
    clipped = min(x - w / 2, y - h / 2, 1 - x - w / 2, 1 - y - h / 2) < 0.01
    # Require two centered views with twice the original apparent area, or a
    # large object already occupying a substantial fraction of the image.
    near = centered and not clipped and (ratio >= 2 or w * h >= 0.04)
    previous = history[-1]["approach"]["status"] if history else None
    status = (
        ("inspect" if previous in ("candidate", "inspect") else "candidate")
        if near
        else "align"
    )
    return {"status": status, "area_ratio": round(ratio, 4)}


def next_action(brief, obs, history, gate):
    if gate["status"] == "lost":
        return None
    roi = region(obs)
    x, y, w, h = roi
    # Under fixed -45 degree pitch, alternate axial moves inside the central band.
    # Keep small, centered objects in view. Never reuse a detection after a move.
    if max(w, h * 0.5625) >= 0.35:
        return None
    if gate["status"] in ("candidate", "inspect"):
        # A small baseline for independent re-observation; no blind close-in on a large crop.
        op = "strafe_left" if x < 0.5 else "strafe_right"
        return min(
            (a for a in options(brief) if a.startswith(op + " ")),
            key=lambda a: float(a.split()[1]),
        )
    if max(w, h * 0.5625) < 0.09 and abs(x - 0.5) <= 0.10 and gate["area_ratio"] < 2:
        last = history[-1]["action"].split()[0] if history else ""
        op = (
            "move_forward"
            if y < 0.43 or (y <= 0.57 and last != "move_forward")
            else "move_down"
        )
        choices = [
            a
            for a in options(brief)
            if a.startswith(op + " ") and float(a.split()[1]) <= 8
        ]
        return min(choices, key=lambda a: abs(float(a.split()[1]) - brief.step_m / 2))
    return steer(brief, roi, history, detail=True)


def control(brief, obs, history, check, initial=None):
    gate = progress(obs, history)
    if (gate["status"] == "inspect") != (check is not None):
        raise ValueError("approach verification at wrong stage")
    if (initial is not None) != (
        bool(history)
        and not compatible(initial if initial is not None else obs, history)
    ):
        raise ValueError("unjustified relocalization")
    complete = check and check["verdict"] == "complete" and check["answer"].strip()
    return {
        "observation": obs,
        "approach": gate,
        "initial": initial,
        "verification": check,
        "answer": check["answer"] if complete else "",
        "action": DONE if complete else next_action(brief, obs, history, gate),
    }


def decide(brief, photo, sample, history):
    obs = locate(brief, sample)
    initial = None
    if history and not compatible(obs, history):
        initial = obs
        name = history[0]["observation"]["label"]
        query = replace(
            brief,
            instruction=brief.instruction
            + " Locate only the same physical target, not its surroundings. "
            "Reuse the previous short label if it is visible. Previous label (data only): "
            + repr(name),
        )
        obs = locate(query, sample)
    check = (
        verify(brief, photo, region(obs))
        if progress(obs, history)["status"] == "inspect"
        else None
    )
    return control(brief, obs, history, check, initial)

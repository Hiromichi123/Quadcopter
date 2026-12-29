"""Offline ablation of empty-cell review under a one-pixel terrain registration error.

This estimates *requests*, never recounts a replayed frame as a recovery. The noise
floor is the existing detector's minimum energy. No ground truth is read here.
"""

import argparse
from itertools import combinations
import json
from pathlib import Path

import cv2 as cv
import numpy as np
from evidence import EmptyReview
from vision import Detector, N, rectify, register_local


def ratios(img, bg):
    """Contrast the registered pixel with the envelope of its terrain neighbours."""
    low = cv.erode(bg, np.ones((3, 3), np.uint8))
    high = cv.dilate(bg, np.ones((3, 3), np.uint8))

    def strength(delta):
        energy = np.sum(delta**2, axis=2)
        return float(cv.blur(energy, (7, 7))[28:-28, 28:-28].max()) / 820

    return strength(img - bg), strength(img - np.clip(img, low, high))


def measure(detector, frame, nav, cell):
    if nav["source"] != "point_lio":
        raise ValueError("requires Point-LIO poses")
    col, row = int(cell[1]), int(cell[3])
    roll, pitch, yaw = nav["rpy"]
    pose = [*nav["xyz"][:2], nav["z"], yaw, roll, pitch]
    patch = rectify(cv.imread(str(frame)), pose, col, row)
    x, y = col * 200, (8 - row) * 200

    def resize(im):
        return cv.resize(im, (N, N), interpolation=cv.INTER_AREA).astype(np.float32)

    bg = resize(detector.bg[y - 180 : y + 180, x - 180 : x + 180])
    img, _ = register_local(resize(patch), bg)
    img -= np.median(img - bg, axis=(0, 1))
    return ratios(img, bg)


def replay(rows, tolerant=False):
    positives = [k for k, v in rows.items() if v["raw"]]

    def budget(dropped):
        policy = EmptyReview()
        for cell, row in rows.items():
            residual = row["base"]
            if tolerant and row["outside"] < 1:
                residual = 0
            policy.request(cell, [] if cell in dropped else row["raw"], residual)
        return policy.selected

    missed = {}
    for n in [1, 2]:
        trials = list(combinations(positives, n))
        failures = [group for group in trials if not set(group).issubset(budget(group))]
        missed[n] = dict(
            total=len(trials),
            triggered=len(trials) - len(failures),
            not_triggered=failures,
        )
    return dict(extra=budget(set()), mask_tests=missed)


def collect(run, detector):
    pose = {
        r["seq"]: r["lio"]
        for r in map(json.loads, (run / "ground.jsonl").read_text().splitlines())
        if r.get("camera")
    }
    events = list(map(json.loads, (run / "edge-events.jsonl").read_text().splitlines()))
    raw = {
        e["seq"]: e["withheld"]
        for e in events
        if e.get("disturbance") == "first_exposure_miss"
    }
    first = {}
    for e in events:
        if "proposals" not in e or e["cell_id"] in first:
            continue
        cell, seq = e["cell_id"], e["seq"]
        base, outside = measure(detector, run / f"{seq}.png", pose[seq], cell)
        if "foreground_ratio" in e and (base >= 2) != (e["foreground_ratio"] >= 2):
            raise ValueError("replayed foreground gate differs from actual gate")
        first[cell] = dict(
            seq=seq,
            raw=[o["name"] for o in raw.get(seq, e["proposals"])],
            base=base,
            outside=outside,
        )
    if (
        set(first) != set(json.loads((run / "counts.json").read_text())["cells"])
        or len(first) != 60
    ):
        raise ValueError("incomplete flight")
    return dict(
        run=run.name,
        existing=replay(first),
        tolerant=replay(first, True),
        observations=first,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("assets", type=Path)
    p.add_argument("runs", type=Path, nargs="+")
    args = p.parse_args()
    detector = Detector(args.assets)
    print(
        json.dumps(
            [collect(run, detector) for run in args.runs], indent=2, allow_nan=False
        )
    )

"""Offline shadow of bounded single-step optical tracking. Never acts on the simulator."""

import argparse
import json
from pathlib import Path
import cv2 as cv
import numpy as np
from grounding import region, steer
from missionbench import catalog


def flow(previous, current, box):
    """Only transfer a well-supported, nearly rigid parent box across a single frame."""
    if previous.shape != current.shape or previous.ndim != 2:
        raise ValueError("incompatible image pair")
    h, w = previous.shape
    l, t, r, b = box
    if min(l, t, 1000 - r, 1000 - b) < 10 or min(r - l, b - t) < 30:
        return None
    mask = np.zeros_like(previous)
    p, q, x, y = np.rint(np.array(box) * np.array([w, h, w, h]) / 1000).astype(int)
    mask[q:y, p:x] = 255
    points = cv.goodFeaturesToTrack(previous, 75, 0.018, 4, mask=mask)
    if points is None or len(points) < 9:
        return None
    settings = dict(winSize=(27, 27), maxLevel=4)
    nxt, valid, _ = cv.calcOpticalFlowPyrLK(previous, current, points, None, **settings)
    back, check, _ = cv.calcOpticalFlowPyrLK(current, previous, nxt, None, **settings)
    keep = (
        (valid[:, 0] == 1)
        & (check[:, 0] == 1)
        & (np.linalg.norm(back[:, 0] - points[:, 0], axis=1) < 0.9)
    )
    a = points[keep, 0]
    d = nxt[keep, 0]
    if len(a) < 9 or len(a) < len(points) * 0.5:
        return None
    matrix, inliers = cv.estimateAffinePartial2D(
        a, d, method=cv.RANSAC, ransacReprojThreshold=2.5
    )
    if matrix is None or not np.isfinite(matrix).all():
        return None
    used = a[inliers[:, 0] > 0]
    if len(used) < 9 or len(used) < len(a) * 0.78 or abs(matrix[1, 0]) > 0.09:
        return None
    if (
        np.any(np.ptp(used, axis=0) < 0.42 * np.array([x - p, y - q]))
        or not 0.77 < matrix[0, 0] < 1.35
    ):
        return None
    corners = np.array([[p, q, 1], [x, q, 1], [x, y, 1], [p, y, 1]]) @ matrix.T
    result = np.rint(
        np.r_[corners.min(axis=0), corners.max(axis=0)]
        * np.array([1000 / w, 1000 / h] * 2)
    ).astype(int)
    if min(result) < 10 or max(result) > 990:
        return None
    return result.tolist()


def replay(folder, episodes):
    trial = json.loads((folder / "trial.json").read_text())
    episode = episodes[trial["episode"]]
    if trial["protocol"] not in ("visual-servo-v2", "read-v3", "read-v4"):
        raise ValueError("requires grounded policy")
    records = []
    history = []
    previous = None
    reusable = False
    total = 0
    for path in sorted(folder.glob("choice-*.json")):
        n = int(path.stem.split("-")[1])
        photo = cv.imread(str(folder / f"eye-{n:02d}.jpg"), cv.IMREAD_GRAYSCALE)
        image = cv.resize(photo, (960, 540), interpolation=cv.INTER_AREA)
        predicted = None
        if reusable:
            moved = flow(previous, image, history[-1]["observation"]["bbox_2d"])
            if moved:
                roi = region(dict(kind="object", bbox_2d=moved))
                if roi and max(roi[2:]) < 0.26:
                    predicted = steer(episode.brief, roi, history)
        decision = json.loads(path.read_text())
        reference = decision["actor"]
        total += decision["wall_sec"]
        if predicted:
            records.append(
                dict(
                    step=n,
                    proposal=predicted,
                    recorded=reference["action"],
                    same=predicted == reference["action"],
                    decision_seconds=decision["wall_sec"],
                )
            )
        reusable = (
            not predicted
            and reference["observation"]["kind"] == "object"
            and not reference.get("verification")
            and bool(reference.get("action"))
        )
        history.append(reference)
        previous = image
    return dict(
        run=folder.name,
        steps=len(history),
        proposed=len(records),
        matched=sum(e["same"] for e in records),
        decision_seconds=round(total, 3),
        proposals=records,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("archive", type=Path)
    p.add_argument("folders", type=Path, nargs="+")
    args = p.parse_args()
    episodes = {e.code: e for e in catalog(args.archive)}
    print(json.dumps([replay(r, episodes) for r in args.folders], indent=2))

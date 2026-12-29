"""Replay the first real exposure of every H25 scan. Analysis only, never a substitute for a new capture."""

import argparse
import json
from pathlib import Path

import cv2 as cv
from evidence import EmptyReview
from vision import Detector, rectify


def simulate(first, dropped=None):
    policy = EmptyReview()
    for key, (ratio, objects) in first.items():
        policy.request(key, [] if key == dropped else objects, ratio)
    return policy


def collect(run, detector):
    pose = {
        r["seq"]: r["lio"]
        for r in map(json.loads, (run / "ground.jsonl").read_text().splitlines())
        if r.get("camera")
    }
    first = {}
    disagreements = []
    for event in map(json.loads, (run / "edge-events.jsonl").read_text().splitlines()):
        if "proposals" not in event or event["cell_id"] in first:
            continue
        cell = event["cell_id"]
        frame = event["seq"]
        nav = pose[frame]
        if nav["source"] != "point_lio":
            raise ValueError("requires captured LIO poses")
        roll, pitch, yaw = nav["rpy"]
        exposure = [*nav["xyz"][:2], nav["z"], yaw, roll, pitch]
        a, b = int(cell[1]), int(cell[3])
        patch = rectify(cv.imread(str(run / f"{frame}.png")), exposure, a, b)
        quality = {}
        objects = detector.detect(patch, a, b, quality=quality)
        if sorted(o["name"] for o in objects) != sorted(
            o["name"] for o in event["proposals"]
        ):
            disagreements.append(cell)
        first[cell] = quality["foreground_ratio"], event["proposals"]
    if set(first) != set(json.loads((run / "counts.json").read_text())["cells"]):
        raise ValueError("incomplete set of first exposures")
    normal = simulate(first)
    positive = [c for c, (_, objects) in first.items() if objects]
    alerts = [c for c in positive if c in simulate(first, dropped=c).selected]
    return dict(
        run=run.name,
        scanned=len(first),
        positive=positive,
        no_proposals=len(first) - len(positive),
        extra_frames=normal.selected,
        budget_exhausted=normal.exhausted,
        one_dropped_cell_each=alerts,
        replay_species_count_disagreement=disagreements,
        residual_ratios={c: round(v[0], 4) for c, v in first.items()},
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("assets", type=Path)
    p.add_argument("runs", nargs="+", type=Path)
    args = p.parse_args()
    det = Detector(args.assets)
    print(json.dumps([collect(r, det) for r in args.runs], indent=2))

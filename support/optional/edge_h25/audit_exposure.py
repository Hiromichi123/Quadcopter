"""Rebuild proposals, both frame transforms and final votes from raw SITL camera evidence.

No access to scene layout, true pose, projected spots or postflight grades.
"""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import cv2 as cv
from evidence import CellVote, Ledger
from vision import Detector, rectify


def pose(nav):
    if nav["source"] != "point_lio":
        raise ValueError("missing local pose at acquisition")
    roll, pitch, yaw = nav["rpy"]
    return [*nav["xyz"][:2], nav["z"], yaw, roll, pitch]


def compare(got, logged):
    if len(logged) != len(got):
        raise ValueError("different number of proposals")
    delta = 0.0
    for observed, recorded in zip(got, logged):
        # Match in NMS order. Allow small CPU-dependent OpenCV score variation
        # but never a changed identity, rotation, coordinate or aim reference.
        if not math.isclose(observed["score"], recorded["score"], abs_tol=0.00200001):
            raise ValueError("matching score changed")
        if dict(observed, score=recorded["score"]) != recorded:
            raise ValueError("detection or aim point changed")
        delta = max(delta, abs(observed["score"] - recorded["score"]))
    return delta


def audit(folder, refs):
    def read(file):
        return json.loads(file.read_text())

    metadata = read(folder / "experiment.json")
    if (
        metadata["mode"] != "first"
        or metadata["drop_first"]
        or metadata["aim_profile"] not in ("classic", "damped", "interior")
    ):
        raise ValueError("expected unmodified observations in single-pass trials")
    host = folder / "host"
    if not host.exists():
        host = folder.with_name(folder.name + "-host")
    blocked = read(host / "field.json")["blocked"]
    detector = Detector(
        refs,
        [(int(k[1]), int(k[3])) for k in blocked],
        interior=metadata["aim_profile"] == "interior",
    )
    radius = read(Path(__file__).with_name("scheduling.json"))["confirm_radius_m"]
    poses = {}
    returned = {}
    with (folder / "ground.jsonl").open() as log:
        for line in log:
            row = json.loads(line)
            if row.get("camera"):
                k = row["seq"]
                if k in poses or row["phase"] != "scan":
                    raise ValueError("invalid image request")
                poses[k] = (row["label"], pose(row["lio"]))
            if row.get("capture") is not None:
                k = row["capture"]
                if (
                    k not in poses
                    or k in returned
                    or row["label"] != poses[k][0]
                    or not 0 <= row["seq"] - k <= 8
                ):
                    raise ValueError("invalid or repeated frame response")
                returned[k] = row["image_stamp"]
    ledger = Ledger()
    counts = {}
    votes = {}
    processed = set()
    used = Counter()
    gap = 0.0
    last = -1
    with (folder / "edge-events.jsonl").open() as log:
        for e in map(json.loads, log):
            if "proposals" not in e:
                continue
            k = e["seq"]
            label, at = poses[k]
            if returned[k] <= last or e["cell_id"] != label or k in processed:
                raise ValueError("mismatched or stale frame")
            processed.add(k)
            last = returned[k]
            col, row = int(label[1]), int(label[3])
            im = cv.imread(str(folder / f"{k}.png"))
            if im is None or im.shape != (480, 640, 3):
                raise ValueError("missing camera pixels")
            found = detector.detect(rectify(im, at, col, row), col, row)
            try:
                gap = max(gap, compare(found, e["proposals"]))
            except ValueError as ex:
                raise ValueError(f"{folder.name} {k} {label}: {ex}") from ex
            votes.setdefault(label, CellVote(label, radius)).add(k, e["proposals"])
    for cell, vote in votes.items():
        counts[cell] = ledger.commit(vote)
        used.update(p.get("aim_source", "coarse") for p in counts[cell])
    if counts != read(folder / "edge-cells.json"):
        raise ValueError("voted targets or assigned IDs differ")
    return dict(
        run=folder.name,
        frames=len(processed),
        unprocessed=sorted(set(poses) - processed),
        cells=len(votes),
        nonempty=sum(bool(v) for v in counts.values()),
        aim_sources=dict(used),
        max_score_delta=round(gap, 5),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("refs", type=Path)
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    print(
        json.dumps(
            [audit(run, args.refs) for run in args.folders], indent=2, allow_nan=False
        )
    )

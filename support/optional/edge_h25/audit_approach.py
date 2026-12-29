"""Postflight independent checks for the H25 adaptive aim references and feedback."""

import argparse
import json
import math
from pathlib import Path
from collections import defaultdict

from aim_control import Approach


def close(x, y, tolerance=1e-8):
    return len(x) == len(y) == 2 and math.dist(x, y) <= tolerance


def check_target(rows, point, profile, cfg):
    if not rows:
        raise ValueError("missing target")
    if profile not in ("classic", "damped", "interior"):
        raise ValueError("unknown aim version")
    tag = point["target_id"]
    cell = point["cell"]
    center = (int(cell[1]) * 0.5, int(cell[3]) * 0.5)
    fixed = point["local_hit"]
    dynamic = profile != "classic"
    observer = Approach()
    last = None
    output = None
    start = None
    best = 0.0
    max_shift = 0.0
    max_bias = 0.0
    checks = 0
    for idx, row in enumerate(rows):
        nav = row["lio"]
        if (
            row.get("target_id") != tag
            or row["label"] != cell
            or row["phase"] != "aim"
            or row["seq"] != rows[0]["seq"] + idx
            or not close(row["target"][:2], fixed)
            or not row["armed"]
            or row["mode"] != 6
            or nav["source"] != "point_lio"
        ):
            raise ValueError("reference, phase or input changed")
        t = nav["t"]
        if last is not None and not t > last:
            raise ValueError("repeated observation")
        if "pose_gap" in row or (
            last is not None
            and round(t * 1_000_000_000) - round(last * 1_000_000_000) > 100_000_000
        ):
            start = None
            observer.reset()
        last = t
        xy, vel = nav["xyz"][:2], nav["vel"][:2]
        if math.dist(xy, fixed) <= cfg["aim_radius_m"] and math.hypot(*vel) <= 0.05:
            if start is None:
                start = t
            best = max(best, t - start)
        else:
            start = None
        final = idx == len(rows) - 1
        if ("indication" in row) != final:
            raise ValueError("invalid receipt position")
        if ("aim_control" in row) != dynamic:
            raise ValueError("profile differs from measured data")
        if not dynamic:
            continue
        ctrl = row["aim_control"]
        if ctrl["profile"] != profile or "trim" in row or ctrl["advanced"] != final:
            raise ValueError("mixed compensation method or transition")
        if output is not None and not close(ctrl["previous"], output):
            raise ValueError("incorrect command history")
        output = ctrl["output"]
        if not final:
            observer.steer(t, fixed, xy, vel, ctrl["previous"], center)
        if not close(ctrl["offset"], observer.offset) or not close(
            ctrl["bias"], observer.bias
        ):
            raise ValueError("unreproducible correction")
        max_shift = max(max_shift, math.hypot(*ctrl["offset"]))
        max_bias = max(max_bias, math.hypot(*ctrl["bias"]))
        corrected = [x + y for x, y in zip(fixed, ctrl["offset"])]
        if (
            max_shift > 0.03200001
            or max_bias > 0.05500001
            or any(abs(x - y) >= 0.245 for x, y in zip(corrected, center))
        ):
            raise ValueError("command outside adjustment envelope")
        # The step ending an aim sends the next phase's command. All earlier
        # horizontal setpoints must agree with the unchanged C++ PID gains.
        if not final:
            expected = [
                max(-0.58, min(0.58, 2 * (a - b) - 0.51 * v))
                for a, b, v in zip(corrected, xy, vel)
            ]
            if not close(expected, output, 3e-6):
                raise ValueError("inconsistent horizontal controller output")
            checks += 1
    if rows[-1]["indication"] == "settled":
        if (
            start is None
            or round(last * 1_000_000_000) - round(start * 1_000_000_000)
            < round(cfg["aim_hold_s"] * 1_000_000_000)
            or round(last * 1_000_000_000) - round(rows[0]["lio"]["t"] * 1_000_000_000)
            >= round(cfg["aim_timeout_s"] * 1_000_000_000)
        ):
            raise ValueError("dwell or timeout failure")
    elif rows[-1]["indication"] != "expired":
        raise ValueError("unknown receipt")
    return dict(
        id=tag,
        cell=cell,
        frames=len(rows),
        checked_commands=checks,
        max_offset_mm=round(1000 * max_shift, 4),
        max_bias_mm_s=round(1000 * max_bias, 4),
        longest_hold_ms=round(1000 * best, 3),
        receipt=rows[-1]["indication"],
    )


def audit(folder, cfg):
    meta = json.loads((folder / "experiment.json").read_text())
    profile = meta["aim_profile"]
    events = map(json.loads, (folder / "edge-events.jsonl").read_text().splitlines())
    if [e["aim_profile"] for e in events if "aim_profile" in e] != [profile]:
        raise ValueError("no unique profile confirmation")
    points = [
        o
        for group in json.loads((folder / "edge-cells.json").read_text()).values()
        for o in group
    ]
    groups = defaultdict(list)
    for row in map(json.loads, (folder / "ground.jsonl").read_text().splitlines()):
        if row.get("target_id"):
            groups[row["target_id"]].append(row)
        elif "aim_control" in row:
            raise ValueError("correction outside an aim")
    if (
        not points
        or len(groups) != len(points)
        or set(groups) != {o["target_id"] for o in points}
    ):
        raise ValueError("incomplete target evidence")
    return dict(
        run=folder.name,
        profile=profile,
        targets=[check_target(groups[o["target_id"]], o, profile, cfg) for o in points],
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folders", nargs="+", type=Path)
    cfg = json.loads(Path(__file__).with_name("scheduling.json").read_text())
    print(
        json.dumps(
            [audit(d, cfg) for d in p.parse_args().folders], allow_nan=False, indent=2
        )
    )

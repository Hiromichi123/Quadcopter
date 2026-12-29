"""Explain H25 aim outcomes from Point-LIO samples without moving the reference point."""

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path


def diagnose(rows, cfg):
    slot = rows[0]["label"]
    ref = rows[0]["target"][:2]
    dist = []
    speeds = []
    best = 0.0
    entered = steady = None
    trims = []
    last = None
    for row in rows:
        if (
            row["label"] != slot
            or row["target"][:2] != ref
            or row["phase"] != "aim"
            or row["target_id"] != rows[0]["target_id"]
        ):
            raise ValueError("aim reference or target changed")
        nav = row["lio"]
        if nav["source"] != "point_lio" or not all(
            math.isfinite(float(v)) for v in (nav["t"], *nav["xyz"], *nav["vel"], *ref)
        ):
            raise ValueError("invalid estimate")
        t = nav["t"]
        if last is not None:
            if t < last:
                raise ValueError("time reversal")
            if (
                round(t * 1_000_000_000) - round(last * 1_000_000_000) > 100_000_000
                or "pose_gap" in row
            ):
                steady = None
        last = t
        dist.append(math.dist(nav["xyz"][:2], ref))
        speeds.append(math.hypot(*nav["vel"][:2]))
        if "trim" in row:
            trims.append(
                dict(
                    t=t,
                    shift_mm=[round(v * 1000, 2) for v in row["trim"]],
                    error_mm=round(dist[-1] * 1000, 2),
                )
            )
        if dist[-1] <= cfg["aim_radius_m"]:
            if entered is None:
                entered = t
            if speeds[-1] <= 0.05:
                if steady is None:
                    steady = t
                best = max(best, t - steady)
                continue
        steady = None
    status = rows[-1].get("indication", "missing")
    if status == "expired":
        reason = (
            "outside_radius"
            if entered is None
            else "speed_or_hold"
            if best < cfg["aim_hold_s"]
            else "deadline_or_reset"
        )
    else:
        reason = status
    return dict(
        id=rows[0]["target_id"],
        cell=slot,
        reference=ref,
        receipt=status,
        reason=reason,
        min_error_mm=round(min(dist) * 1000, 2),
        final_error_mm=round(dist[-1] * 1000, 2),
        fastest_inside_m_s=min(
            (v for d, v in zip(dist, speeds) if d <= cfg["aim_radius_m"]), default=None
        ),
        best_hold_ms=round(best * 1000, 2),
        trims=trims,
    )


def audit(run, cfg):
    rows = defaultdict(list)
    for row in map(json.loads, (run / "ground.jsonl").read_text().splitlines()):
        if "target_id" in row:
            rows[row["target_id"]].append(row)
    return [diagnose(seq, cfg) for seq in rows.values()]


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("config", type=Path)
    p.add_argument("runs", nargs="+", type=Path)
    args = p.parse_args()
    cfg = json.loads(args.config.read_text())
    print(
        json.dumps(
            {run.name: audit(run, cfg) for run in args.runs}, indent=2, allow_nan=False
        )
    )

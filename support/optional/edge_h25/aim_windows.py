"""Offline only. Compare measured H25 approach, local dwell and print clearance by ID."""

import argparse
from pathlib import Path
from collections import defaultdict, Counter
import json
import math
import numpy as np
import cv2 as cv

from aim_audit import diagnose


def extract(folder):
    grade = json.loads((folder / "score-v2.json").read_text())
    scores = {e["indication"]["id"]: e for e in grade["details"] if e["indication"]}
    if len(scores) != grade["identities"]["matched"]:
        raise ValueError("nonunique assignment or missing receipt")
    samples = defaultdict(list)
    for line in (folder / "ground.jsonl").read_text().splitlines():
        r = json.loads(line)
        if r.get("target_id") in scores:
            samples[r["target_id"]].append(
                {
                    k: r[k]
                    for k in (
                        "seq",
                        "phase",
                        "label",
                        "target_id",
                        "target",
                        "lio",
                        "t",
                        "xyz",
                        "vel",
                        "trim",
                        "indication",
                        "pose_gap",
                        "aim_control",
                    )
                    if k in r
                }
            )
    if set(samples) != set(scores):
        raise ValueError("incomplete aim windows")
    return dict(
        run=folder.name,
        texture=grade["texture_sha256"],
        windows=[dict(score=scores[k], rows=v) for k, v in sorted(samples.items())],
    )


def depth_map(item, draw, refs):
    (a,) = [
        a
        for a in draw["animals"]
        if a["species"] == item["name"]
        and math.dist([a["x_mm"] / 1000, a["y_mm"] / 1000], [item["x"], item["y"]])
        < 1e-6
    ]
    theta = math.radians(a["clockwise_deg"])
    img = cv.imread(str(refs / (item["name"] + ".png")), -1)
    mask = (img[:, :, 3] > 127).astype("uint8")
    m = cv.distanceTransform(mask, cv.DIST_L2, 5)
    h, w = m.shape
    scale = max(h, w) / (0.30 if item["name"] == "elephant" else 0.15)

    def depth(p):
        dx, dy = p[0] - item["x"], item["y"] - p[1]
        i = round((w - 1) / 2 + scale * (math.cos(theta) * dx + math.sin(theta) * dy))
        j = round((h - 1) / 2 + scale * (-math.sin(theta) * dx + math.cos(theta) * dy))
        return float(m[j, i]) / scale if 0 <= i < w and 0 <= j < h else 0.0

    return depth


def inspect(window, draw, refs, cfg):
    rows = window["rows"]
    item = window["score"]
    receipt = item["indication"]
    info = diagnose(rows, cfg)
    if (
        info["id"] != receipt["id"]
        or item["cell"] != info["cell"]
        or any(r["seq"] != rows[0]["seq"] + i for i, r in enumerate(rows))
    ):
        raise ValueError("non-contiguous or mismatched aim")
    ref = info["reference"]
    depth = depth_map(item, draw, refs)
    dist = []
    speed = []
    spot = []
    low = []
    bias = []
    last = first = None
    best = 0.0
    for r in rows:
        nav = r["lio"]
        d = math.dist(nav["xyz"][:2], ref)
        dist.append(d)
        speed.append(math.hypot(*nav["vel"][:2]))
        bias.append(math.dist(nav["xyz"][:2], r["xyz"][:2]))
        spot.append(1.1 < r["xyz"][2] < 1.3 and depth(r["xyz"]) >= 0.005)
        low.append(spot[-1] and math.hypot(*r["vel"][:2]) <= 0.075)
        if not low[-1]:
            first = last = None
            continue
        if last is None or not 0 < r["t"] - last <= 0.1:
            first = r["t"]
        last = r["t"]
        best = max(best, last - first)
    if abs(receipt["dwell_s"] - best) > 0.00006 or receipt["settled"] != (
        info["receipt"] == "settled"
    ):
        raise ValueError("independent dwell audit mismatch")

    def entering(limit):
        return next(
            (round(1000 * s, 2) for d, s in zip(dist, speed) if d <= limit), None
        )

    return dict(
        cell=info["cell"],
        name=item["name"],
        id=info["id"],
        accepted=receipt["accepted"],
        stable=receipt["settled"],
        sustained=receipt["sustained"],
        reason=info["reason"]
        if not receipt["settled"]
        else "ok"
        if receipt["accepted"]
        else "spot_or_speed",
        first_seq=rows[0]["seq"],
        last_seq=rows[-1]["seq"],
        duration_s=round(rows[-1]["lio"]["t"] - rows[0]["lio"]["t"], 4),
        trim_count=len(info["trims"]),
        start_mm=round(dist[0] * 1000, 2),
        enter_30_mm_s=entering(0.03),
        enter_9_mm_s=entering(cfg["aim_radius_m"]),
        best_hold_ms=info["best_hold_ms"],
        end_lio_error_mm=info["final_error_mm"],
        end_sim_error_mm=round(1000 * math.dist(rows[-1]["xyz"][:2], ref), 2),
        end_lio_sim_gap_mm=round(bias[-1] * 1000, 2),
        end_speed_mm_s=round(speed[-1] * 1000, 2),
        ref_depth_mm=round(1000 * depth(ref), 2),
        end_depth_mm=round(1000 * depth(rows[-1]["xyz"]), 2),
        spot_frames=sum(spot),
        slow_spot_frames=sum(low),
        best_spot_ms=round(best * 1000, 3),
    )


def summary(entries):
    def stats(field):
        values = [e[field] for e in entries if e[field] is not None]
        return dict(
            n=len(values),
            median=round(float(np.median(values)), 3) if values else None,
            p90=round(float(np.percentile(values, 90)), 3) if values else None,
        )

    return dict(
        n=len(entries),
        accepted=sum(r["accepted"] for r in entries),
        stable=sum(r["stable"] for r in entries),
        sustained=sum(r["sustained"] for r in entries),
        reasons=dict(Counter(r["reason"] for r in entries)),
        **{
            key: stats(key)
            for key in (
                "enter_30_mm_s",
                "enter_9_mm_s",
                "end_lio_error_mm",
                "end_lio_sim_gap_mm",
                "duration_s",
                "trim_count",
            )
        },
    )


def report(fixtures, draw, refs, cfg):
    cases = {}
    for f in fixtures:
        if f["texture"] != draw["texture_sha256"] or f["run"] in cases:
            raise ValueError("mismatched or duplicate runs")
        cases[f["run"]] = [inspect(w, draw, refs, cfg) for w in f["windows"]]
    flat = [r for case in cases.values() for r in case]
    return dict(overall=summary(flat), runs=cases)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("draw", type=Path)
    p.add_argument("refs", type=Path)
    p.add_argument("runs", nargs="+", type=Path)
    p.add_argument("--export", type=Path)
    args = p.parse_args()
    fixtures = []
    for folder in args.runs:
        d = extract(folder)
        if args.export:
            with (args.export / (folder.name + ".json")).open("x") as f:
                json.dump(d, f, allow_nan=False)
        fixtures.append(d)
    cfg = json.loads(Path(__file__).with_name("scheduling.json").read_text())
    print(
        json.dumps(
            report(fixtures, json.loads(args.draw.read_text()), args.refs, cfg),
            allow_nan=False,
            indent=2,
        )
    )

"""Summarize Linux and power samples over a specified wall-clock interval."""

import json
import sys
from pathlib import Path

import numpy as np


def summarise(rows, begin, end):
    z = [r for r in rows if begin <= r["t"] <= end and r.get("watts")]
    if len(z) < 2:
        return {}
    out = {"n": len(z), "time": round(end - begin, 3)}
    for key in (
        "used",
        "available",
        "rss",
        "gpu",
        "hot",
        "swap",
        "watts",
        "cache",
        "cpu",
    ):
        if key == "cpu":
            v = [
                100 * (b["busy"] - a["busy"]) / (b["ticks"] - a["ticks"])
                for a, b in zip(z, z[1:])
                if b["ticks"] > a["ticks"]
            ]
        else:
            v = [r[key] for r in z]
        out[key] = dict(
            zip(
                ("min", "avg", "p95", "peak"),
                [
                    round(float(f), 2)
                    for f in [min(v), np.mean(v), np.percentile(v, 95), max(v)]
                ],
            )
        )
    return out


if __name__ == "__main__":
    root = Path(sys.argv[1])
    rows = [json.loads(r) for r in (root / "resources.jsonl").read_text().splitlines()]
    for d in sorted(root.glob("*/events.jsonl")):
        events = [json.loads(r) for r in d.read_text().splitlines()]
        if not events:
            continue
        print(
            d.parent.name,
            json.dumps(summarise(rows, events[0]["wall"], events[-1]["wall"])),
        )

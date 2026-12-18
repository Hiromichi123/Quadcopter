#!/usr/bin/env python3
"""Offline metric aggregation only. Truth files never enter a planner request."""
import argparse
from collections import defaultdict
import json
from math import ceil
from pathlib import Path
from statistics import median

from mission_planner.contract import read
from mission_planner.history import history, score


def summarize(paths):
    results = defaultdict(list)
    for item in paths:
        events = history(Path(item["trace"]))
        start, end = events[0]["data"], events[-1]["data"]
        truth = read(item["truth"])
        if set(truth) != {k for k, spec in start["mission"]["outputs"].items() if spec["type"] != "receipt"}:
            raise ValueError("truth needs all semantic outputs")
        outcome = score(end, truth)
        calls = [e["data"] for e in events if e["event"] == "decision"]
        group = (item["group"], start["backend"], start["models"]["planner"], start["models"]["executor"])
        results[group].append({
            "ok": end["status"] == "succeeded",
            "correct": outcome["total"] == outcome["correct"] and end["status"] == "succeeded",
            "progress": outcome["correct"]/outcome["total"],
            "planned": any(c["role"] == "planner" for c in calls),
            "elapsed": end["elapsed_ms"], "calls": end["calls"], "decisions": end["decisions"],
            "latencies": [c["elapsed_ms"] for c in calls],
        })
    for group, rows in results.items():
        latencies = sorted(ms for row in rows for ms in row["latencies"])
        yield {
            "group": group[0], "backend": group[1], "planner": group[2], "executor": group[3],
            "runs": len(rows), "complete": sum(r["ok"] for r in rows),
            "all_correct": sum(r["correct"] for r in rows),
            "field_accuracy": sum(r["progress"] for r in rows)/len(rows),
            "decomposed": sum(r["planned"] for r in rows),
            "median_duration_ms": median(r["elapsed"] for r in rows),
            "median_calls": median(r["calls"] for r in rows),
            "median_decisions": median(r["decisions"] for r in rows),
            "response_p95_ms": latencies[ceil(.95*len(latencies))-1] if latencies else None,
        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    for report in summarize(read(parser.parse_args().manifest)):
        print(json.dumps(report, ensure_ascii=False))

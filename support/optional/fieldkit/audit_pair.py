"""Offline audit of the two separate 2024 sorties and their archived station index."""

import argparse
import json
from pathlib import Path

from audit import grade, rack_truth, read


def compare(first, second, inventory, lookup, index, requested):
    if (
        set(inventory) != set(map(str, range(1, 25)))
        or len(set(inventory.values())) != 24
    ):
        raise ValueError("expected 24 different cards and slots")
    if first != second:
        raise ValueError("rack layout changed between flights")
    expected = {str(item): slot for slot, item in first.items()}
    if expected != inventory or index != inventory:
        raise ValueError("station index does not describe the scanned layout")
    if requested not in index or lookup != {requested: index[requested]}:
        raise ValueError("ticket and re-observation disagree")
    return index[requested]


def audit(inventory, lookup, index, reference=None):
    folders = (inventory, lookup)
    if (
        not inventory.name.isdigit()
        or not lookup.name.isdigit()
        or int(inventory.name) >= int(lookup.name)
    ):
        raise ValueError("require two chronologically ordered run directories")
    requests = [read(f / "request.json") for f in folders]
    if [s["goal"] for s in requests] != ["inventory", "lookup"]:
        raise ValueError("expected inventory then lookup")
    if requests[0].get("index", "inventory") != requests[1].get("index", "inventory"):
        raise ValueError("different station indices")
    results = [read(f / "result.json") for f in folders]
    for f, r in zip(folders, results):
        if r.get("status") != "succeeded" or r["run"] != f.name:
            raise ValueError("incomplete flight or wrong run")
    grades = [grade(f) for f in folders]
    if not all(g["passed"] for g in grades):
        raise ValueError("independent audit did not pass")
    first, second = [rack_truth(f)[0] for f in folders]
    ticket = grades[1]["detail"]["request"]
    slot = compare(
        first,
        second,
        results[0]["results"]["goods"],
        results[1]["results"]["goods"],
        read(index),
        ticket,
    )
    summary = dict(
        passed=True,
        ticket=ticket,
        slot=slot,
        slots=len(first),
        flights=[
            dict(
                id=f.name,
                model=r["model"],
                duration_s=r["results"]["duration_s"],
                landing_m=r["results"]["landing_m"],
                checks=g["checks"],
            )
            for f, r, g in zip(folders, results, grades)
        ],
    )
    if reference:
        baseline = rack_truth(reference)[0]
        summary["reference"] = dict(
            run=reference.name,
            changed=sum(first[k] != baseline[k] for k in first),
            prior_slot=next(k for k, v in baseline.items() if str(v) == ticket),
        )
    return summary


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("inventory", type=Path)
    p.add_argument("lookup", type=Path)
    p.add_argument("index", type=Path)
    p.add_argument("--reference", type=Path)
    args = p.parse_args()
    print(
        json.dumps(
            audit(args.inventory, args.lookup, args.index, args.reference),
            indent=2,
            ensure_ascii=False,
        )
    )

"""Score static H25 model comparisons on the host after all requests have finished."""

import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np


def lines(file):
    return [json.loads(s) for s in file.read_text().splitlines() if s.strip()]


def summary(seq):
    a = np.array(seq, dtype=float)
    return (
        {
            k: round(float(f(a)), 4)
            for k, f in (
                ("median", np.median),
                ("mean", np.mean),
                ("p95", lambda a: np.percentile(a, 95)),
                ("max", np.max),
                ("min", np.min),
                ("sum", np.sum),
            )
        }
        if a.size
        else {}
    )


def assess(path, annotation):
    labels = json.loads(annotation.read_text())
    truth = {
        f"A{a}B{b}": []
        for a in range(1, 10)
        for b in range(1, 8)
        if f"A{a}B{b}" not in labels["blocked"]
    }
    for animal in labels["animals"]:
        a, b = [(animal[d + "_mm"] + 250) // 500 for d in "xy"]
        truth[f"A{a}B{b}"].append(animal["species"])
    positives = {k for k, v in truth.items() if v}
    nearby = [
        k
        for k, v in truth.items()
        if not v
        and any(abs(int(k[1]) - int(s[1])) + abs(int(k[3]) - int(s[3])) == 1 for s in positives)
    ]
    phases = {
        s.split()[1]: float(s.split()[0]) for s in (path / "phases.txt").read_text().splitlines()
    }
    runs = []
    for i in range(1, 4):
        d = path / f"static{i}"
        if not (d / "result.json").exists():
            runs.append({"ok": False, "error": "no result"})
            continue
        rec = json.loads((d / "result.json").read_text())
        calls = [e["data"] for e in lines(d / "journal.jsonl") if e["event"] == "decision"]
        cells = json.loads((d / "cells.json").read_text()) if (d / "cells.json").exists() else {}
        matched = sum(
            Counter(a["name"] for a in cells.get(k, [])) == Counter(v)
            for k, v in truth.items()
            if k in cells
        )
        total = rec.get("results", {}).get("total", {}).get("value")
        runs.append(
            dict(
                ok=rec["status"] == "succeeded"
                and matched == len(truth)
                and total == len(labels["animals"]),
                time_s=rec["elapsed_ms"] / 1000,
                total=total,
                matching_cells=matched,
                decisions=calls,
            )
        )
    probes = lines(path / "probes.jsonl")

    def score_grid(name):
        grid = lines(path / (name + ".jsonl"))
        cells = {r["cell"]: r for r in grid}
        if set(cells) != set(truth) or len(cells) != len(grid):
            raise ValueError("missing or duplicated cells")
        if len(probes) != 7 or len({p["cell"] for p in probes}) != 7:
            raise ValueError("incomplete count probe")
        counts = {k: len(r["animals"]) for k, r in cells.items() if "animals" in r}
        correct = {k for k, n in counts.items() if len(truth[k]) == n}
        exact = {k for k in counts if Counter(truth[k]) == Counter(cells[k]["animals"])}
        common = sum(
            sum((Counter(truth[k]) & Counter(cells[k]["animals"])).values()) for k in counts
        )
        mismatches = {
            k: {"truth": v, "pred": cells[k].get("animals"), "error": cells[k].get("error")}
            for k, v in truth.items()
            if k not in exact
        }

        return dict(
            n=len(truth),
            errors=len(grid) - len(counts),
            count_ok=len(correct),
            species_ok=len(exact),
            occupied=len(positives),
            occupied_count_ok=len(positives & correct),
            occupied_species_ok=len(positives & exact),
            empty=len(truth) - len(positives),
            empty_false=sum(counts.get(k, 0) > 0 for k in truth if not truth[k]),
            adjacent_empty=len(nearby),
            adjacent_false=sum(counts.get(k, 0) > 0 for k in nearby),
            total=sum(counts.values()),
            correct_species_instances=common,
            truth_total=len(labels["animals"]),
            wrong=mismatches,
            **inference(grid, [r["seconds"] for r in grid if "seconds" in r]),
        )

    def inference(records, seconds):
        ts = [r["timings"] for r in records if r.get("timings")]
        return dict(
            seconds=summary(seconds),
            decode_tps=summary([t["predicted_per_second"] for t in ts]),
            decoded_tokens=summary([t["predicted_n"] for t in ts]),
            prefill_ms=summary([t["prompt_ms"] for t in ts]),
        )

    resources = lines(path / "resources.jsonl")

    def usage(first, last):
        seq = [r for r in resources if phases[first] <= r["t"] <= phases[last]]
        if not seq:
            return {}
        energy = sum(
            (a["watts"] + b["watts"]) * 0.5 * (b["t"] - a["t"])
            for a, b in zip(seq, seq[1:])
            if a["watts"] and b["watts"]
        )
        return dict(
            used_GiB=summary([r["used"] / 1024 for r in seq]),
            free_GiB=summary([r["available"] / 1024 for r in seq]),
            swap_MiB=summary([r["swap"] for r in seq]),
            temp_C=summary([r["hot"] for r in seq]),
            watts=summary([r["watts"] for r in seq if r["watts"]]),
            gpu_pct=summary([r["gpu"] for r in seq]),
            energy_J=round(energy, 2),
            samples=len(seq),
        )

    return dict(
        load_s=round(phases["ready"] - phases["loading"], 3),
        agent=runs,
        agent_median_s=summary([r["time_s"] for r in runs if "time_s" in r]).get("median"),
        review=lines(path / "review.jsonl"),
        probes=dict(
            correct=sum(p["data"]["count"] == len(truth[p["cell"]]) for p in probes),
            n=len(probes),
            **inference(probes, [p["end"] - p["begin"] for p in probes]),
        ),
        grid=score_grid("grid"),
        roi=score_grid("roi") if "roi" in phases else None,
        resource=dict(
            all=usage("loading", "done"),
            agent=usage("static1", "probes"),
            grid=usage("grid", "roi" if "roi" in phases else "done"),
            roi=usage("roi", "lio" if "lio" in phases else "done") if "roi" in phases else None,
            lio=usage("lio", "done") if "lio" in phases else None,
            review=usage("review", "grid"),
        ),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument(
        "--draw",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "jxg_web_server/simulation/nuedc/draw.json",
    )
    args = parser.parse_args()
    print(json.dumps(assess(args.folder, args.draw), indent=2, ensure_ascii=False))

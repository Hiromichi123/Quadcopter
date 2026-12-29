"""Offline comparison of H25 runs on the same previously rendered habitat."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

from evaluate import evaluate, grid


def samples(run):
    events = [
        json.loads(line)
        for line in (run / "edge-events.jsonl").read_text().splitlines()
    ]
    ground = [
        json.loads(line) for line in (run / "ground.jsonl").read_text().splitlines()
    ]
    sent = [r for r in ground if r.get("image_sent")]
    images = {r["capture"]: r for r in sent}
    if len(images) != len(sent):
        raise ValueError("duplicate camera sample")
    previous_stamp = -1
    previous_seq = -1
    observations = defaultdict(list)
    faults = {}
    for e in events:
        if e.get("disturbance") == "first_exposure_miss":
            cell = e["cell_id"]
            if observations[cell] or cell in faults or not e["withheld"]:
                raise ValueError("invalid first-frame injection")
            faults[cell] = e
        if "proposals" in e:
            cell = e["cell_id"]
            seq = e["seq"]
            capture = images[seq]
            if (
                capture["label"] != cell
                or capture["phase"] != "scan"
                or capture["lio"]["source"] != "point_lio"
                or not (run / f"{seq}.png").is_file()
            ):
                raise ValueError("missing matched Point-LIO exposure")
            if seq <= previous_seq or capture["image_stamp"] <= previous_stamp:
                raise ValueError("exposure reused or out of order")
            previous_stamp, previous_seq = capture["image_stamp"], seq
            observations[cell].append(
                dict(
                    seq=seq,
                    stamp=capture["image_stamp"],
                    names=[o["name"] for o in e["proposals"]],
                    ratio=e["foreground_ratio"],
                )
            )
    for cell, row in faults.items():
        if not observations[cell]:
            raise ValueError("injection without a matching observation")
        first = observations[cell][0]
        if first["seq"] != row["seq"] or first["names"]:
            raise ValueError("disturbance not reflected in proposals")
    return observations, faults


def validate_injection(observations, faults, enabled):
    """Enforce the intended control, including the first eligible cell in each group."""
    if not enabled:
        if faults:
            raise ValueError("unexpected intervention")
        return
    expected = {}
    for cell, shots in observations.items():
        raw = faults.get(cell, {}).get("withheld", shots[0]["names"])
        if raw:
            expected.setdefault(min(2, len(raw)), cell)
    if len(expected) != 2 or set(expected.values()) != set(faults):
        raise ValueError("expected the first single and multi-candidate exposures")


def validate_receipts(observations, counts, evidence):
    """Each receipt needs its own ID and two actual detections from that cell."""
    tags = set()
    for cell, objects in counts.items():
        available = {s["seq"]: Counter(s["names"]) for s in observations[cell]}
        for item in objects:
            tag = item["target_id"]
            frames = item["evidence_frames"]
            if not tag or tag in tags or item["cell"] != cell:
                raise ValueError("duplicate or misassigned target")
            tags.add(tag)
            if len(frames) < 2 or frames != sorted(set(frames)):
                raise ValueError("insufficient independent frames")
            for seq in frames:
                if seq not in available or available[seq][item["name"]] <= 0:
                    raise ValueError("missing or reused supporting detection")
                available[seq][item["name"]] -= 1
    if tags != set(evidence["status"]) or len(tags) != evidence["targets"]:
        raise ValueError("evidence and target IDs differ")


def audit(run, refs, draw):
    cfg = json.loads((run / "experiment.json").read_text())
    cfg.setdefault("drop_first", False)
    gt = json.loads(draw.read_text())
    if cfg["texture_sha256"] != gt["texture_sha256"]:
        raise ValueError("experiment not matched")
    score = evaluate(run, refs, draw)
    observations, faults = samples(run)
    result = json.loads((run / "edge-result.json").read_text())
    metrics = result["scheduling"]
    review = metrics.get("empty_review")
    if (
        result["status"] != "succeeded"
        or cfg["mode"] not in ("first", "review")
        or (review is not None) != (cfg["mode"] == "review")
    ):
        raise ValueError("experiment mode differs from actual events")
    validate_injection(observations, faults, cfg.get("drop_first", False))
    counts = json.loads((run / "counts.json").read_text())["cells"]
    if counts != json.loads((run / "edge-cells.json").read_text()) or set(
        counts
    ) != set(observations):
        raise ValueError("edge and ground station disagree")
    validate_receipts(observations, counts, metrics["evidence"])
    truth = defaultdict(list)
    for a in gt["animals"]:
        truth[grid(a["x_mm"] * 0.001, a["y_mm"] * 0.001)].append(a["species"])
    selected = (review or {}).get("selected", [])
    if len(selected) > 6 or len(set(selected)) != len(selected):
        raise ValueError("invalid review budget")
    for key in selected:
        if len(observations[key]) < 2 or observations[key][0]["names"]:
            raise ValueError("review missing a new exposure")
    details = []
    for cell in dict.fromkeys([*faults, *selected]):
        targets = counts[cell]
        verified = [
            m["indication"]["id"]
            for m in score["details"]
            if m["cell"] == cell and (m["indication"] or {}).get("accepted")
        ]
        names = [o["name"] for o in targets]
        details.append(
            dict(
                cell=cell,
                withheld=[o["name"] for o in faults.get(cell, {}).get("withheld", [])],
                requested=cell in selected,
                shots=observations[cell],
                expected=truth[cell],
                reported=names,
                accepted=verified,
                recovered=bool(
                    truth[cell]
                    and not observations[cell][0]["names"]
                    and Counter(truth[cell]) == Counter(names)
                    and len(verified) == len(names)
                ),
            )
        )
    return dict(
        run=run.name,
        experiment=cfg,
        score=score,
        reviews=details,
        empty_review=review,
        vision_calls=metrics["reviews"],
        model_calls=metrics["planner_calls"],
        proposals=sum(map(len, observations.values())),
        unresolved=metrics["unresolved"],
        missed_in_first=[
            k
            for k, animals in truth.items()
            if animals and not observations[k][0]["names"]
        ],
    )


def compare(pair):
    first, review = pair
    a, b = first["experiment"], review["experiment"]
    if (
        [a["mode"], b["mode"]] != ["first", "review"]
        or first["run"] == review["run"]
        or any(
            a.get(k) != b.get(k)
            for k in (
                "texture_sha256",
                "trial",
                "drop_first",
                "temporary_storage",
                "navigation_transport",
                "host_sha256",
                "lio_test",
                "slow_station",
                "aim_profile",
            )
        )
    ):
        raise ValueError("mismatched trials")

    def withheld(report):
        return {
            x["cell"]: sorted(x["withheld"]) for x in report["reviews"] if x["withheld"]
        }

    return dict(
        runs=pair,
        same_injection=withheld(first) == withheld(review),
        delta={
            name: (
                round(review["score"][name] - first["score"][name], 4)
                if first["score"][name] is not None
                and review["score"][name] is not None
                else None
            )
            for name in (
                "camera_requests",
                "sim_sec",
                "wall_sec",
                "tp",
                "indication_verified",
                "proxy94",
            )
        },
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("draw", type=Path)
    p.add_argument("refs", type=Path)
    p.add_argument("runs", type=Path, nargs=2)
    args = p.parse_args()
    print(
        json.dumps(
            compare([audit(r, args.refs, args.draw) for r in args.runs]),
            indent=2,
            allow_nan=False,
        )
    )

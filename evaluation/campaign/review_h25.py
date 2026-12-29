"""Bundle actual vehicle samples and camera frames for offline inspection of targeted indications."""

import argparse
import base64
import json
import math
from pathlib import Path


def station_windows(folder, rows):
    path = folder / "station.jsonl"
    if not path.exists():
        return []
    events = []
    with path.open() as file:
        for line in file:
            event = json.loads(line)
            if "pause_ns" not in event:
                continue
            start, end = event["pause_ns"], event["resume_ns"]
            inside = [
                i
                for i, r in enumerate(rows)
                if start <= r.get("setpoint_ns", -1) <= end
            ]
            if not inside:
                events.append(
                    dict(
                        first=None,
                        last=None,
                        updates=0,
                        duration_ms=(end - start) / 1e6,
                    )
                )
                continue
            events.append(
                dict(
                    first=inside[0],
                    last=inside[-1],
                    updates=len(inside),
                    duration_ms=round((end - start) / 1e6, 3),
                )
            )
    return events


def collect(folder):
    rows = [json.loads(s) for s in (folder / "ground.jsonl").read_text().splitlines()]
    grade = json.loads((folder / "score-v2.json").read_text())
    metrics = json.loads((folder / "edge-result.json").read_text())["scheduling"]
    pictures = {}
    items = []
    experiment = folder / "experiment.json"
    title = None
    checks = []
    if experiment.exists():
        cfg = json.loads(experiment.read_text())
        title = (
            ("首帧漏检" if cfg.get("drop_first") else "自然观测")
            + " · "
            + ("空格复核" if cfg["mode"] == "review" else "基准")
        )
        probe = cfg.get("lio_test", "off")
        if probe != "off":
            label = {
                "short": "360 ms 定位中断",
                "long": "1.5 s 定位中断",
                "guard": "定位保护",
            }[probe]
            if cfg.get("aim_profile") and probe == "guard":
                label = {
                    "classic": "原始微调",
                    "damped": "阻尼与偏差补偿",
                    "interior": "阻尼与原图内点",
                }[cfg["aim_profile"]]
            if cfg.get("slow_station"):
                label = "地面站慢写测试"
            title = f"{label} · {folder.name[-7:]}"
            if cfg.get("aim_profile"):
                title += " · 图 " + cfg["texture_sha256"][:7]
        events = [
            json.loads(line)
            for line in (folder / "edge-events.jsonl").read_text().splitlines()
        ]
        withheld = {
            e["cell_id"]: [x["name"] for x in e["withheld"]]
            for e in events
            if e.get("disturbance") == "first_exposure_miss"
        }
        review = metrics.get("empty_review", {})
        for cell in dict.fromkeys(
            [*withheld, *review.get("selected", []), *review.get("exhausted", [])]
        ):
            shots = []
            for e in events:
                if e.get("cell_id") != cell or "proposals" not in e:
                    continue
                seq = e["seq"]
                pictures[seq] = base64.b64encode(
                    (folder / f"{seq}.png").read_bytes()
                ).decode()
                shots.append(
                    dict(
                        seq=seq,
                        names=[x["name"] for x in e["proposals"]],
                        ratio=e["foreground_ratio"],
                    )
                )
            checks.append(
                dict(
                    cell=cell,
                    withheld=withheld.get(cell, []),
                    exhausted=cell in review.get("exhausted", []),
                    shots=shots,
                )
            )
    for k, objects in json.loads((folder / "counts.json").read_text())["cells"].items():
        for obj in objects:
            tag = obj["target_id"]
            matches = [r for r in rows if r.get("target_id") == tag]
            frames = obj["evidence_frames"]
            for seq in frames:
                pictures[seq] = base64.b64encode(
                    (folder / f"{seq}.png").read_bytes()
                ).decode()
            detail = next(
                (
                    m["indication"]
                    for m in grade["details"]
                    if m["indication"] and m["indication"]["id"] == tag
                ),
                None,
            )
            items.append(
                dict(
                    id=tag,
                    name=obj["name"],
                    slot=k,
                    frames=frames,
                    begin=matches[0]["t"] if matches else None,
                    tool=metrics["evidence"]["status"][tag],
                    detail=detail,
                    trims=sum("trim" in r for r in matches),
                    aim_source=obj.get("aim_source"),
                    shift_mm=round(1000 * math.dist(obj["coarse_hit"], obj["hit"]), 2)
                    if "coarse_hit" in obj
                    else None,
                    control=any("aim_control" in r for r in matches),
                    local=[
                        [
                            round(r["t"], 4),
                            round(
                                1000 * math.dist(r["target"][:2], r["lio"]["xyz"][:2]),
                                3,
                            ),
                            round(1000 * math.hypot(*r["lio"]["vel"][:2]), 3),
                            round(1000 * math.hypot(*r["aim_control"]["offset"]), 3)
                            if "aim_control" in r
                            else None,
                            "pose_gap" in r,
                            math.dist(r["target"][:2], r["lio"]["xyz"][:2]) <= 0.009,
                            round(r["lio"]["t"], 5),
                        ]
                        for r in matches
                        if r.get("lio") and r.get("target")
                    ],
                )
            )
    motion = folder / "px4-aim.json"
    verified = None
    if motion.exists():
        log = json.loads(motion.read_text())
        if log["run"] != folder.name or type(log["passed"]) is not bool:
            raise ValueError("unmatched ULog check")
        if {x["id"] for x in log["targets"]} != {x["id"] for x in items if x["local"]}:
            raise ValueError("ULog target IDs do not match the replay")
        verified = log["passed"]
    samples = [
        [
            round(r["t"], 3),
            *[round(x, 4) for x in r["xyz"]],
            round(r["rpy"][2], 4),
            r.get("target_id"),
            r["phase"],
            round(r["lio"]["age"] * 1000, 2)
            if r.get("lio") and "age" in r["lio"]
            else None,
            "pose_gap" in r,
            round((r["setpoint_ns"] - r["sample_ns"]) / 1e6, 3)
            if "setpoint_ns" in r
            else None,
        ]
        for r in rows
    ]
    return dict(
        id=folder.name,
        grade=grade,
        items=items,
        pictures=pictures,
        samples=samples,
        title=title,
        px4_check=verified,
        station=station_windows(folder, rows),
        recoveries=[
            dict(
                index=i,
                label=r["label"],
                next_ms=(
                    rows[i + 1].get("control_interval_ms")
                    if i + 1 < len(rows)
                    else None
                ),
                sim_ms=(
                    round((rows[i + 1]["t"] - r["t"]) * 1000, 3)
                    if i + 1 < len(rows)
                    else None
                ),
                **r["lio_recovery"],
            )
            for i, r in enumerate(rows)
            if "lio_recovery" in r
        ],
        checks=checks,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("folders", type=Path, nargs="+")
    args = p.parse_args()
    template = Path(__file__).with_suffix(".html").read_text()
    docs = [collect(folder) for folder in args.folders]
    args.output.write_text(
        template.replace(
            "/*LOGS*/[]",
            json.dumps(docs, separators=(",", ":")).replace("<", "\\u003c"),
        )
    )

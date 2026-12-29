"""Offline-only host scorer, independent of the edge process. Approximate engineering rubric."""

import argparse
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2 as cv
import numpy as np


def grid(x, y):
    return f"A{math.floor(x * 2 + 0.5)}B{math.floor(y * 2 + 0.5)}"


def credited(records, obj, slot, inside_indices):
    """One receipt per ID. Count only contiguous samples while aiming at that ID."""
    tag = obj.get("target_id")
    if not tag:
        return None
    frames = obj.get("evidence_frames", [])
    images = {
        row["capture"]: row
        for row in records
        if row.get("capture") is not None
        and row.get("label") == slot
        and row["phase"] == "scan"
    }
    window = [i for i, r in enumerate(records) if r.get("target_id") == tag]
    valid_frames = (
        2 <= len(frames) <= 3
        and frames == sorted(set(frames))
        and all(f in images for f in frames)
        and all(
            images[a]["image_stamp"] < images[b]["image_stamp"]
            for a, b in zip(frames, frames[1:])
        )
    )
    if not window:
        return dict(
            id=tag,
            fresh=valid_frames,
            dwell_s=0.0,
            sustained=False,
            settled=False,
            accepted=False,
        )
    rows = [records[i] for i in window]
    consistent = window[-1] - window[0] + 1 == len(window) and all(
        r["phase"] == "aim" and r["label"] == slot and r["armed"] for r in rows
    )
    valid_aim = (
        consistent
        and [r["indication"] for r in rows if "indication" in r] == ["settled"]
        and rows[-1].get("indication") == "settled"
    )
    if valid_frames:
        valid_frames = images[frames[-1]]["seq"] < rows[0]["seq"]
    start = last = None
    best = 0.0
    for i in window:
        r = records[i]
        if i not in inside_indices or math.hypot(*r["vel"][:2]) > 0.075:
            start = last = None
            continue
        if last is None or not 0 < r["t"] - last <= 0.1:
            start = r["t"]
        last = r["t"]
        best = max(best, last - start)
    return dict(
        id=tag,
        fresh=valid_frames,
        dwell_s=round(best, 4),
        sustained=bool(consistent and best >= 0.08 - 1e-7),
        settled=valid_aim,
        accepted=bool(valid_frames and valid_aim and best >= 0.08 - 1e-7),
    )


def bind_targets(cells, animals):
    """Independent one-to-one postflight assignment, without relying on proposal order."""
    tags = Counter(o.get("target_id") for objects in cells.values() for o in objects)
    pairs = []
    for j, animal in enumerate(animals):
        x, y = animal["x_mm"] / 1000, animal["y_mm"] / 1000
        for obj in cells.get(grid(x, y), []):
            tag = obj.get("target_id")
            error = math.hypot(obj["x"] - x, obj["y"] - y)
            if (
                tag
                and tags[tag] == 1
                and obj["name"] == animal["species"]
                and error <= 0.065
            ):
                pairs.append((error, j, tag, obj))
    assigned, used = {}, set()
    for _, j, tag, obj in sorted(pairs):
        if j not in assigned and tag not in used:
            assigned[j] = obj
            used.add(tag)
    return assigned


def check_print(folder, gt):
    """Reject stale or mismatched labels before scoring a randomized flight."""
    root = folder / "survey"
    if (
        not root.exists()
        and not (folder / "experiment.json").exists()
        and "texture_sha256" not in gt
    ):
        return
    from draw_survey import BLOCKED, layout

    expected = [
        dict(species=name, x_mm=x, y_mm=y, clockwise_deg=angle)
        for name, x, y, angle in layout(gt.get("seed"))
    ]
    if (
        gt.get("version") != 1
        or gt.get("blocked") != list(BLOCKED)
        or gt.get("animals") != expected
    ):
        raise ValueError("labels do not match the declared draw")
    digest = gt.get("texture_sha256")
    fixture = json.loads((root / "fixture.json").read_text())
    if not digest or fixture.get("texture_sha256") != digest:
        raise ValueError("draw does not match the flight")
    stem = "survey_" + digest[:16]
    png = root / "textures" / (stem + ".png")
    scene = ET.parse(folder / "scene.world").find("world")
    materials = [s.text for s in scene.findall(".//visual/material/script/name")]
    if (
        hashlib.sha256(png.read_bytes()).hexdigest() != digest
        or fixture.get("material") != "NUEDC/" + stem
        or scene.get("name") != "nuedc_2025"
        or materials.count("NUEDC/" + stem) != 1
        or "NUEDC/habitat" in materials
        or f"texture {stem}.png" not in (root / "scripts/survey.material").read_text()
    ):
        raise ValueError("invalid archived survey material")


def identity_errors(cells, animals, assigned):
    """Count only extra IDs near an already matched animal as duplicate observations."""
    matched = {id(o) for o in assigned.values()}
    extras = []
    for cell, items in cells.items():
        for obj in items:
            if id(obj) in matched:
                continue
            nearby = []
            for j in assigned:
                a = animals[j]
                x, y = a["x_mm"] / 1000, a["y_mm"] / 1000
                error = math.hypot(obj["x"] - x, obj["y"] - y)
                if a["species"] == obj["name"] and error <= 0.065:
                    nearby.append((error, grid(x, y)))
            origin = min(nearby)[1] if nearby else None
            extras.append(
                dict(
                    cell=cell,
                    name=obj["name"],
                    target_id=obj.get("target_id"),
                    matched_origin=origin,
                    cross_cell=bool(origin and origin != cell),
                )
            )
    return dict(
        matched=len(assigned),
        missed=[a for j, a in enumerate(animals) if j not in assigned],
        extras=extras,
        cross_cell_duplicates=sum(o["cross_cell"] for o in extras),
    )


def evaluate(folder, refs, draw):
    gt = json.loads(Path(draw).read_text())
    check_print(folder, gt)
    data = json.loads((folder / "counts.json").read_text())
    records = [
        json.loads(line) for line in (folder / "ground.jsonl").read_text().splitlines()
    ]
    track = np.array([r["xyz"] for r in records])
    frames = [
        r for r in records if r["phase"] not in ("takeoff", "descent", "auto_land")
    ]
    trace = np.array([r["xyz"] for r in frames])
    plan = json.loads((folder / "route.json").read_text())
    blocked = set(gt["blocked"])
    free = {f"A{x}B{y}" for x in range(1, 10) for y in range(1, 8)} - blocked
    visited = {grid(x, y) for x, y, z in track}

    # Report both pre-flight nominal route and later in-cell pointing manoeuvres.
    def deviation(vertices):
        d = np.full(len(trace), np.inf)
        for u, v in zip(vertices, vertices[1:]):
            a = np.array(u)
            delta = np.array(v) - a
            q = trace[:, :2] - a
            closest = np.clip((q @ delta) / max(delta @ delta, 1.0e-9), 0.0, 1.0)
            d = np.minimum(d, np.linalg.norm(q - closest[:, None] * delta, axis=1))
        return dict(
            peak=float(d.max()),
            p95=float(np.percentile(d, 95)),
            within10cm=float((d <= 0.1).mean()),
        )

    segments = []
    for f in frames:
        pt = f["target"][:2]
        if not segments or segments[-1] != pt:
            segments.append(pt)
    nominal = deviation(plan["points"])
    actual = deviation(segments)
    matches = []
    total = Counter()
    truth = Counter()
    assigned = bind_targets(data["cells"], gt["animals"])
    for animal_index, animal in enumerate(gt["animals"]):
        name = animal["species"]
        x = animal["x_mm"] * 0.001
        y = animal["y_mm"] * 0.001
        k = grid(x, y)
        total[name] += 1
        truth[k, name] += 1
        alpha = cv.imread(str(refs / (name + ".png")), -1)[:, :, 3]
        h, w = alpha.shape
        theta = math.radians(animal["clockwise_deg"])
        scale = max(h, w) / (0.30 if name == "elephant" else 0.15)
        dx, dy = track[:, 0] - x, y - track[:, 1]
        ix = np.rint(
            (w - 1) / 2 + scale * (math.cos(theta) * dx + math.sin(theta) * dy)
        ).astype(int)
        iy = np.rint(
            (h - 1) / 2 + scale * (-math.sin(theta) * dx + math.cos(theta) * dy)
        ).astype(int)
        inside = (
            (ix >= 0)
            & (ix < w)
            & (iy >= 0)
            & (iy < h)
            & (track[:, 2] > 1.1)
            & (track[:, 2] < 1.3)
        )
        mask = (alpha > 127).astype("uint8")
        # Centre of vertical simulated laser must actually fall inside the cut-out.
        idx = np.flatnonzero(inside)
        margin = cv.distanceTransform(mask, cv.DIST_L2, 5)[iy[idx], ix[idx]] / scale
        matches.append(
            dict(
                cell=k,
                name=name,
                x=x,
                y=y,
                samples=int((margin > 0).sum()),
                full_spot_samples=int((margin >= 0.005).sum()),
                indication=credited(
                    records,
                    assigned.get(animal_index, {}),
                    k,
                    set(idx[margin >= 0.005]),
                ),
                max_inside_mm=round(float(margin.max(initial=0)) * 1000, 1),
                closest_mm=round(float(np.min(np.hypot(dx, dy))) * 1000, 1),
            )
        )
    pred = Counter(
        (k, obj["name"]) for k, objects in data["cells"].items() for obj in objects
    )
    tp = sum((pred & truth).values())
    f1 = 2 * tp / (sum(truth.values()) + sum(pred.values()))
    species_ok = sum(data["totals"].get(k, 0) == v for k, v in total.items())
    elapsed = records[-1]["t"] - records[0]["t"]
    wall = records[-1]["wall"] - records[0]["wall"]
    descent = [r for r in records if r["phase"] == "descent"]
    landing = math.dist(track[-1, :2], (4.5, 0.5))
    slope = None
    if descent:
        st = descent[0]["xyz"]
        slope = math.degrees(
            math.atan2(st[2] - track[-1, 2], math.dist(st[:2], track[-1, :2]))
        )
    # A single endpoint angle can hide a curved approach. Also fit the central descent.
    fit_angle = max_error = None
    if descent:
        z = np.array([r["xyz"][2] for r in descent])
        d = np.array([math.dist(r["xyz"][:2], (4.5, 0.5)) for r in descent])
        middle = (z >= 0.18) & (z <= 1.08)
        if middle.sum() > 2 and np.ptp(d[middle]) > 0.1:
            fit_angle = float(
                np.degrees(np.arctan(np.polyfit(d[middle], z[middle], 1)[0]))
            )
            max_error = float(np.max(np.abs(z[middle] - d[middle])) / math.sqrt(2.0))
    correct = not (visited & blocked) and free == set(plan["grid"])
    coverage = len(free & visited)
    height = float((abs(trace[:, 2] - 1.20) <= 0.10).mean())
    pointer = sum(m["samples"] > 0 for m in matches)
    # Per-item interpolation is our policy, not part of the published contest rules.
    pts = {
        "route": 8 * int(correct),
        "flight": 17
        * (coverage / 60)
        * height
        * nominal["within10cm"]
        * int(not (visited & blocked) and elapsed <= 300),
        "records": 20 * f1,
        "totals": 5 * species_ok / 5,
        "laser": 36 * pointer / len(matches),
        "landing": 4 * int(landing <= 0.25 and records[-1]["landed"])
        + 3 * int(slope is not None and 40 <= slope <= 50),
    }
    labelled = any(
        o.get("target_id") for objects in data["cells"].values() for o in objects
    )

    def count_flag(flag):
        return (
            sum(bool(m["indication"] and m["indication"][flag]) for m in matches)
            if labelled
            else None
        )

    result = dict(
        identities=identity_errors(data["cells"], gt["animals"], assigned),
        texture_sha256=gt.get("texture_sha256"),
        coverage=coverage,
        blocked=sorted(visited & blocked),
        missed=sorted(free - visited),
        height_min=float(trace[:, 2].min()),
        height_max=float(trace[:, 2].max()),
        height_ok=height,
        route=nominal,
        with_aim=actual,
        sim_sec=elapsed,
        wall_sec=wall,
        landed=records[-1]["landed"],
        n=len(records),
        obs=len(data["cells"]),
        tp=tp,
        predicted=sum(pred.values()),
        totals=data["totals"],
        exact_species=species_ok,
        angle=slope,
        middle_angle=fit_angle,
        middle_peak_line_error=max_error,
        full_spot=sum(m["full_spot_samples"] > 0 for m in matches),
        camera_requests=sum(bool(r.get("camera")) for r in records),
        feedback_hz=(len(frames) - 1) / (frames[-1]["wall"] - frames[0]["wall"]),
        ground_armed_end=records[-1]["armed"],
        peak_abs_rp_deg=np.rad2deg(
            np.max(np.abs([r["rpy"][:2] for r in records]), axis=0)
        ).tolist(),
        landing_error=landing,
        laser=pointer,
        indication_sustained=count_flag("sustained"),
        indication_settled=count_flag("settled"),
        indication_verified=count_flag("accepted"),
        details=matches,
        score=pts,
        proxy94=sum(pts.values()),
        time_p50_ms=float(np.median([r["ms"] for r in frames])),
        time_p99_ms=float(np.percentile([r["ms"] for r in frames], 99)),
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("refs", type=Path)
    parser.add_argument(
        "--draw",
        type=Path,
        default=Path(__file__).resolve().parents[1]
        / "jxg_web_server/simulation/nuedc/draw.json",
    )
    args = parser.parse_args()
    result = evaluate(args.folder, args.refs, args.draw)
    print(json.dumps(result, indent=2))

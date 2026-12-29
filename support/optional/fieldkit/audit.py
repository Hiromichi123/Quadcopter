"""Independent grading of completed, recorded competitions. Called only after the pilot has closed."""

import argparse
import hashlib
import re
import json
import math
from itertools import groupby
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2 as cv

HERE = Path(__file__).resolve().parent
TASKS = HERE.parents[2] / "tasks/simulation"
TRUTH = HERE.parent / "jxg_web_server/simulation/nuedc/draw.json"


def read(file):
    return json.loads(file.read_text())


def qr_code(path, camera=True):
    frame = cv.imread(str(path))
    if frame is None:
        return ""
    roi = frame[104:376, 184:456] if camera else frame
    if hasattr(cv, "wechat_qrcode_WeChatQRCode"):
        ids = cv.wechat_qrcode_WeChatQRCode().detectAndDecode(roi)[0]
        return ids[0] if len(ids) == 1 else ""
    return cv.QRCodeDetector().detectAndDecode(roi)[0]


def longest_span(rows, valid, limit=0.12):
    start = last = None
    best = 0
    for row in rows:
        t = row["t"]
        if not valid(row):
            start = last = None
            continue
        if last is None or not 0 <= t - last <= limit:
            start = t
        best = max(best, t - start)
        last = t
    return best


def rack_truth(out):
    """Identify physical card tiles, independent of seed, flight plan and receipts."""
    qr = read(TRUTH)["qr"]
    labels = [
        n.text
        for n in ET.parse(out / "scene.world").findall(".//visual/material/script/name")
        if (n.text or "").startswith(("NUEDC/rack_", "NUEDC/draw_"))
    ]
    if sorted(labels) == ["NUEDC/rack_" + f for f in "ABCD"]:
        names = [s[-1] for s in labels]
        return {k: qr[names[ord(k[0]) - 65] + k[1]] for k in qr}, names
    if len(labels) != 4 or not re.fullmatch(r"NUEDC/draw_[0-9a-f]{16}_A", labels[0]):
        raise ValueError("missing field materials")
    tag = labels[0].split("_")[1]
    if labels != [f"NUEDC/draw_{tag}_{face}" for face in "ABCD"]:
        raise ValueError("inconsistent draw materials")

    def tiles(path):
        img = cv.imread(str(path))
        if img is None or img.shape != (1200, 2000, 3):
            raise ValueError("missing or invalid rack texture")
        for y in (400, 800):
            for x in (500, 1000, 1500):
                yield img[y - 95 : y + 95, x - 95 : x + 95].tobytes()

    original = TRUTH.parent.parent / "models/nuedc/materials/textures"
    reference = {
        raw: qr[face + str(i)]
        for face in "ABCD"
        for i, raw in enumerate(tiles(original / f"rack_{face}.png"), 1)
    }
    truth = {}
    digest = hashlib.sha256()
    for face in "ABCD":
        for i, raw in enumerate(
            tiles(out / "draw/textures" / f"draw_{tag}_{face}.png"), 1
        ):
            if raw not in reference:
                raise ValueError("unknown rack card")
            digest.update(raw)
            truth[face + str(i)] = reference[raw]
    if digest.hexdigest()[:16] != tag or sorted(truth.values()) != list(range(1, 25)):
        raise ValueError("corrupt rack permutation")
    return truth, labels


def warehouse_audit(out, task, field, rows, result):
    truth, names = rack_truth(out)
    table = result["goods"]
    groups = [(k, list(v)) for k, v in groupby(rows, key=lambda x: x["beam"]) if k]
    matches = []
    for k, samples in groups:
        face = k[0]
        j = int(k[1]) - 1
        side = 1 if face in "AC" else -1
        wall = 1.5 if face in "AB" else 3.5
        target_y = 2 + side * (1 - j % 3) * 0.5
        target_z = 1.4 - 0.4 * (j // 3)
        errors = []
        for s in samples:
            x, y, h = s["xyz"]
            _, pitch, yaw = s["rpy"]
            d = wall - x
            errors.append(
                max(
                    abs(y + d * math.tan(yaw) - target_y),
                    abs(h + 0.053 - d * math.tan(pitch) / math.cos(yaw) - target_z),
                )
            )
        saved = sorted(out.glob(k + "-*.png"))
        code = qr_code(saved[-1]) if saved else ""
        duration = samples[-1]["t"] - samples[0]["t"]
        ok = (
            0.42 <= duration <= 0.63
            and longest_span(samples, lambda r: True) >= 0.42
            and max(errors) < 0.092
            and str(truth[k]) == code
            and table.get(code) == k
            and all(s["led"] for s in samples)
        )
        matches.append(
            dict(
                slot=k,
                code=code,
                ok=ok,
                beam_s=round(duration, 3),
                worst_axis_m=round(max(errors), 4),
            )
        )
    expected = 24 if task["goal"] == "inventory" else 1
    if task["goal"] == "inspection":
        expected = len(task["binding"]["slots"])
    valid = len(groups) == len(set(k for k, _ in groups)) == len(
        table
    ) == expected and all(i["ok"] for i in matches)
    itinerary = [x["slot"] for x in read(out / "route.json") if x["slot"]]
    checks = dict(qr_and_beam=valid, route_matches=itinerary == [k for k, _ in groups])
    if task["goal"] == "inspection":
        checks["requested_order"] = itinerary == task["binding"]["slots"]
    intervals = [list(g) for t, g in groupby(rows, key=lambda r: r["led"]) if t]
    spans = [longest_span(i, lambda r: r["led"]) for i in intervals]
    checks["led"] = len(spans) == expected and all(
        0.88 <= duration <= 1.08 for duration in spans
    )
    detail = dict(draw=names, observations=matches, led_sample_s=spans)
    if task["goal"] == "lookup":
        card = out / "ticket.png"
        if not card.is_file() and task.get("request_card") == "ticket.png":
            card = HERE / "ticket.png"
        code = qr_code(card, camera=False) if card.is_file() else ""
        checks["request_match"] = bool(code) and list(table) == [code]
        detail.update(request=code)
    return detail, checks


def relaunch_observations(deck):
    """Classify only what the trace shows, including gaps during PX4 arming."""
    stopped = first_armed = None
    context = "unknown"
    observed_parked = False
    for row in deck:
        p = row["deck"]
        speed = math.hypot(p["vx"], p["vy"])
        parked = p["d"] >= 7.7123 and speed < 0.001
        if parked and stopped is None:
            stopped = p["elapsed"]
        if row["phase"] == "wait_straight" and not row["armed"]:
            observed_parked = parked
        if row["phase"] == "relaunch" and row["armed"] and first_armed is None:
            first_armed = p["elapsed"]
            if speed > 0.04 and stopped is None:
                context = "moving"
            elif parked and observed_parked:
                context = "stopped"
    return {
        "first_stop_observed_s": stopped,
        "first_relaunch_armed_observed_s": first_armed,
        "relaunch_context": context,
    }


def circuit_audit(task, field, rows):
    def metric(r):
        x, y, h = r["xyz"]
        p = r["deck"]
        return math.hypot(x - p["x"], y - p["y"]), abs(h - 0.230)

    deck = [r for r in rows if r.get("deck")]
    if not deck:
        raise ValueError("missing platform trace")
    b = next((r["deck"]["elapsed"] for r in deck if r["deck"]["d"] >= 1.5), None)
    last = deck[-1]["deck"]

    def stable(r, phase="intercept"):
        return (
            r["phase"] == phase
            and metric(r)[0] < 0.12
            and abs(r["xyz"][2] - 1.5) < 0.10
            and math.hypot(r["deck"]["vx"] - r["vel"][0], r["deck"]["vy"] - r["vel"][1])
            < 0.11
            and abs(math.remainder(r["deck"]["yaw"] - r["rpy"][2], math.tau)) < 0.20
        )

    inside = [r for r in deck if stable(r)]
    reached = inside[-1]["deck"]["d"] if inside else math.inf
    checks = dict(
        lap=last["d"] >= 7.7123 and last["elapsed"] <= 90,
        nonstop=all(
            math.hypot(r["deck"]["vx"], r["deck"]["vy"]) > 0.04
            for r in deck
            if 0 < r["deck"]["d"] < 7.7123
        ),
        formation=longest_span(deck, stable) >= 0.16,
    )
    stats = dict(
        front_B_s=b, lap_s=last["elapsed"], formation_d=reached if inside else None
    )
    if task["goal"] == "delivery":
        stats["hold_s"] = longest_span(
            rows,
            lambda r: (
                r["phase"] == "hover"
                and abs(r["xyz"][2] - 1.5) <= 0.1
                and math.dist(r["xyz"][:2], field["home"]) < 0.09
                and math.hypot(*r["vel"]) < 0.12
            ),
        )
        checks["hover"] = stats["hold_s"] >= 3
        checks["before_B"] = reached < 1.5

        def settled(p):
            if not p["parcel"]:
                return False
            x, y, z = p["parcel"]
            return abs(z - 0.248) < 0.015 and math.hypot(x - p["x"], y - p["y"]) < 0.15

        delivered = [r["deck"] for r in deck if settled(r["deck"])]
        checks["before_D"] = bool(delivered) and delivered[0]["d"] < 5.35619
        checks["parcel_stayed"] = settled(last)
        if delivered:
            x, y, z = last["parcel"]
            stats.update(
                parcel_D=delivered[0]["d"],
                final_error_m=math.hypot(x - last["x"], y - last["y"]),
            )
    elif task["goal"] == "escort":
        track = [r for r in deck if r["phase"] == "follow"]
        stats["follow_s"] = longest_span(
            deck, lambda r: stable(r, "follow") and r["armed"]
        )
        checks["continuous_follow"] = stats["follow_s"] >= task["binding"]["follow_s"]
        interruptions = [
            r["t"]
            for r in rows
            if r["phase"] in ("link_hold", "decision_hold", "reacquire")
        ]
        if interruptions:
            restart = max(interruptions)
            checks["fresh_formation"] = (
                longest_span(
                    rows,
                    lambda r: (
                        r["t"] > restart
                        and r.get("deck_valid")
                        and r.get("deck")
                        and stable(r, "follow")
                        and r["armed"]
                    ),
                )
                >= task["binding"]["follow_s"]
            )
        checks["no_contact"] = (
            bool(track)
            and all(
                r["armed"] and r["xyz"][2] > 1.25
                for r in deck
                if r["phase"] in ("intercept", "follow", "return")
            )
            and not any(
                r["phase"] in ("dock", "ride", "deliver", "relaunch")
                or r["deck"]["parcel"]
                for r in deck
            )
        )
        if track:
            stats["max_offset_m"] = max(metric(r)[0] for r in track)
            stats["min_clearance_m"] = min(
                r["xyz"][2] - field["deck_height"] for r in track
            )
    else:
        ride = [r for r in deck if r["phase"] == "ride"]
        checks["B_in_15s"] = b is not None and b <= 15
        checks["landed_before_D"] = bool(ride) and ride[0]["deck"]["d"] < 5.35619
        span = longest_span(deck, lambda r: r["phase"] == "ride")
        checks["stayed"] = span >= 5 and all(
            metric(r)[0] < 0.12 and metric(r)[1] < 0.015 and not r["armed"]
            for r in ride
        )
        checks["relaunch"] = any(
            r["phase"] == "relaunch" and r["armed"] and abs(r["xyz"][2] - 1.5) < 0.10
            for r in rows
        )
        stats.update(ride_s=span, **relaunch_observations(deck))
        if ride:
            stats.update(max_deck_error_m=max(metric(s)[0] for s in ride))
    return stats, checks


def runtime_audit(out, rows, result):
    """Cross-check the serialized decisions, their sensor evidence and the actual motion."""
    stats = result["runtime"]
    path = out / "runtime.jsonl"
    events = (
        list(map(json.loads, path.read_text().splitlines())) if path.exists() else []
    )
    incidents = [e for e in events if e["kind"] == "incident"]
    decisions = [e for e in events if e["kind"] == "decision"]
    frames = {e["seq"]: e for e in events if e["kind"] == "frame"}
    commits = [e for e in events if e["kind"] == "commit"]
    complete = result["status"] == "succeeded"
    valid = len(incidents) == len(decisions) == stats["incidents"] <= 4
    held, max_gap, drift, calls = True, 0, 0, 0
    for incident, decision in zip(incidents, decisions):
        number, target = incident["number"], incident["target"]
        artifact = read(out / f"runtime-{number}.json")
        reply = artifact["reply"]
        action = decision["action"]
        valid &= (
            decision["number"] == number
            and decision["target"] == target
            and decision["code"] == incident["context"]["code"]
            and decision["seq"] > incident["seq"]
            and action in incident["actions"] + ["abort"]
            and artifact["applied"]["action"] == action
        )
        if decision["source"] == "model":
            valid &= not reply["error"] and json.loads(reply["answer"]) == {
                "action": action
            }
        else:
            valid &= action == incident["actions"][-1]
        if decision["source"] == "model" or reply["error"]:
            calls += 1
            samples = [
                r
                for r in rows
                if r["phase"] == "decision_hold"
                and r["runtime"]["incidents"] == number
                and r["runtime"]["pending"]
            ]
            held &= bool(samples) and all(
                r["armed"] and not r.get("beam") for r in samples
            )
            times = [incident["t"], *[r["t"] for r in samples], decision["t"]]
            max_gap = max(max_gap, max(b - a for a, b in zip(times, times[1:])))
            for r in samples:
                drift = max(drift, math.dist(r["xyz"], incident["point"][:3]))
        later = [
            e for e in events if e["target"] == target and e["seq"] > decision["seq"]
        ]
        if action.startswith("select_"):
            selected = int(action.removeprefix("select_"))
            frame = frames[incident["context"]["evidence"]["frame"]]
            valid &= selected in [item["id"] for item in frame["observed"]]
            checks = [e for e in later if e["kind"] == "frame"]
            valid &= (
                bool(checks)
                and checks[0]["selected"] == selected
                and checks[0]["stamp"] > frame["stamp"]
            )
        elif action == "rescan":
            views = [e for e in later if e["kind"] == "view"]
            valid &= bool(views) and any(
                r["phase"] == "rescan"
                and r["slot"] == target
                and decision["t"] <= r["t"] <= views[0]["t"]
                and abs(r["xyz"][1] - incident["point"][1]) >= 0.045
                for r in rows
            )
        elif action == "reacquire":
            fixes = [e for e in later if e["kind"] == "reacquire"]
            valid &= (
                bool(fixes)
                and fixes[0]["stamp"] > fixes[0]["previous"] >= decision["t"] - 0.18
                and any(
                    e["kind"] == "rejoined" and e["seq"] > fixes[0]["seq"]
                    for e in later
                )
            )
    goods = {}
    fresh = True
    for e in commits:
        f = frames[e["frame"]]
        item, slot = str(e["item"]), e["target"]
        fresh &= (
            f["aligned"]
            and f["target"] == slot
            and not f["fault"]
            and not f["code"]
            and f["raw"] == f["observed"]
            and [str(x["id"]) for x in f["raw"]] == [item]
            and f["selected"] in (None, e["item"])
            and f["stamp"] > 0
            and e["t"] - f["t"] >= 0.49
            and item not in goods
            and slot not in goods.values()
        )
        goods[item] = slot
    checks = dict(
        bounded_decisions=valid and calls == stats["calls"],
        control_continuity=held and drift <= 0.2 and max_gap <= 0.16,
        unique_confirmation=fresh and goods == result["results"].get("goods", {}),
    )
    scenario = stats.get("scenario")
    faults = {e["fault"] for e in frames.values() if e["fault"]}
    if scenario == "deck-loss":
        intervals = [e for e in events if e["kind"] == "mute"]
        checks["broadcast_masked"] = len(intervals) == 1 and all(
            longest_span(
                rows,
                lambda r: (
                    e["t"] < r["t"] < e["until"]
                    and r.get("deck_valid") is False
                    and not r.get("deck")
                    and r["armed"]
                ),
            )
            >= 0.85
            for e in intervals
        )
    elif scenario in ("mixed", "misleading", "blackout"):
        expected = {
            "mixed": {"distractor", "stale", "drop"},
            "misleading": {"false_centre"},
            "blackout": {"blackout"},
        }
        checks["observation_injected"] = expected[scenario] == faults
    if not complete:
        checks["stopped"] = bool(rows and rows[-1]["landed"] and not rows[-1]["armed"])
    return dict(
        calls=calls,
        max_hold_gap_s=round(max_gap, 4),
        max_hold_error_m=round(drift, 4),
        commits=len(commits),
        actions=[e["action"] for e in decisions],
    ), checks


def grade(out, result=None):
    task = read(out / "request.json")
    field = read(TASKS / (task["field"] + ".json"))
    if result is None:
        result = read(out / "result.json")
    rows = [json.loads(row) for row in (out / "states.jsonl").read_text().splitlines()]
    runtime, controls = (
        runtime_audit(out, rows, result) if result.get("runtime") and rows else ({}, {})
    )
    if result["status"] != "succeeded" or not rows:
        detail = {"runtime": runtime}
        reason = result["results"].get("message", "")
        px4_log = out / "px4.log"
        if reason.startswith("Arm SITL:") and px4_log.is_file():
            detail["accel_range_warnings"] = px4_log.read_text(errors="replace").count(
                "Preflight Fail: Accel Range"
            )
        return dict(
            checks=controls,
            detail=detail,
            passed=False,
            run=out.name,
            code=result["code"],
            reason=reason,
        )
    stats = result["results"]
    checks = dict(
        landed=rows[-1]["landed"]
        and not rows[-1]["armed"]
        and math.dist(rows[-1]["xyz"][:2], field["finish"]) < field["return_radius"],
        altitude=any(
            r["phase"] == "takeoff" and abs(r["xyz"][2] - 1.5) <= 0.10 for r in rows
        ),
        time=stats["duration_s"] <= task["deadline"],
    )
    if field["year"] == 2024:
        detail, more = warehouse_audit(out, task, field, rows, stats)
    else:
        detail, more = circuit_audit(task, field, rows)
    checks.update(more)
    if runtime:
        detail["runtime"] = runtime
        checks.update(controls)
    if "binding" in task:
        for where, phase, location in [
            ("start_s", "hover", "home"),
            ("finish_s", "hold_finish", "finish"),
        ]:
            seconds = task["binding"][where]
            if seconds:
                span = longest_span(
                    rows,
                    lambda r: (
                        r["phase"] == phase
                        and r["armed"]
                        and abs(r["xyz"][2] - field["cruise"]) <= 0.1
                        and math.dist(r["xyz"][:2], field[location]) < 0.09
                        and math.hypot(*r["vel"]) < 0.12
                    ),
                )
                detail[where] = round(span, 3)
                checks[phase] = span >= seconds
        # Cross-check the bound parameters and the actual sequence, not just the requested route.
        from composition import contract, check

        expected = contract(task["field"], task["objective"], read(out / "goal.json"))
        plan = read(out / "plan.json")["tools"]
        check(expected, plan)
        checks["binding"] = all(task[k] == v for k, v in expected.items())
        checks["observed_tools"] = [k for k, _ in groupby(r["tool"] for r in rows)] == [
            key
            for key in plan
            if key
            not in ("plan_slots", "plan_all", "plan_one", "lookup", "read_ticket")
        ]
    return dict(
        run=out.name,
        goal=task["goal"],
        model=result["model"],
        checks=checks,
        detail=detail,
        passed=all(checks.values()),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+", type=Path)
    for out in parser.parse_args().runs:
        report = grade(out)
        (out / "audit.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False)
        )
        print(out.name, report["passed"], report.get("checks", report.get("reason")))

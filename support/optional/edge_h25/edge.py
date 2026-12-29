"""AGX-side bounded survey skill and planner. No flight hardware or MAVLink on the board."""

import base64
import collections
import hashlib
import json
import math
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2 as cv
import numpy as np
from mission_planner.contract import encode, load_mission
from mission_planner.history import Journal
from mission_planner.models import Chat
from mission_planner.planner import Planner
from quad_flight import FlightSystem
from evidence import CellVote, EmptyReview, Ledger
from routes import plan
from scheduling import Aim, Schedule, confirm
from vision import Detector, rectify

HERE = Path(__file__).resolve().parent
cfg = json.loads((HERE / "field.json").read_text())
root = Path.home() / "quad-edge"
mode, runid = sys.argv[1:3]
if not runid.replace("-", "").replace("_", "").isalnum():
    raise ValueError("invalid id")
save = root / "runs" / runid
save.mkdir(exist_ok=False, parents=True)
log = (save / "events.jsonl").open("w", buffering=1)


def event(**obj):
    print(encode(dict(wall=time.time(), **obj)), file=log)


def recv():
    return json.loads(input())


def send(**obj):
    print(encode(obj), flush=True)


def detect_frame(payload, pose, cell, repeat, detector):
    # The worker owns the captured frame, including the pose at exposure.
    raw = np.frombuffer(base64.b64decode(payload, validate=True), np.uint8)
    image = cv.imdecode(raw, cv.IMREAD_COLOR)
    if image is None:
        raise ValueError("invalid camera image")
    col, row = int(cell[1]), int(cell[3])
    patch = rectify(image, pose, col, row)
    path = save / (
        cell + ("_third" if repeat == 2 else "_repeat" if repeat else "") + ".png"
    )
    if not cv.imwrite(str(path), patch):
        raise OSError("cannot save frame evidence")
    quality = {}
    found = detector.detect(patch, col, row, quality=quality)
    return patch, found, quality["foreground_ratio"]


def survey(p, det, schedule, pool):
    # The outer control loop stays on the Jetson.
    sysctl = FlightSystem(
        kp=2.0, kd=0.51, horizontal=0.58, vertical=0.5, yaw_gain=1.4, angular=0.6
    )
    send(op="start", plan=p, blocked=cfg["blocked"])
    steps = collections.deque()
    seen = set()
    for k, point in zip(p["grid"], p["points"]):
        steps.append(("scan" if k not in seen else "transit", k, point))
        seen.add(k)
    steps.append(("approach", "", p["points"][-2]))
    h = cfg["height"]
    phase = "takeoff"
    target = [4.5, 0.5, h, 0.0]
    keyname = ""
    results = {}
    imgs = []
    settled = None
    started = False
    previous_position = None
    expected_seq = 0
    since = start_descent = 0.0
    first, found = [], []
    future = None
    pending = None
    last_capture = -1
    last_stamp = -1
    repeat = 0
    ledger = Ledger() if schedule.policy == "adaptive" else None
    queued_ids = collections.deque()
    active_id = vote = None
    review = EmptyReview() if ledger and os.getenv("H25_EMPTY_REVIEW") == "1" else None
    fault = None
    if os.getenv("H25_SITL_DROP") == "1":
        if mode != "sitl" or HERE.parent != root / "trials" or not ledger:
            raise ValueError("only isolated adaptive SITL trials may inject misses")
        from survey_fault import FirstMiss

        fault = FirstMiss()
    aim = None
    profile = os.getenv("H25_AIM_PROFILE", "classic")
    if profile not in ("classic", "damped", "interior"):
        raise ValueError("unknown aim profile")
    if profile != "classic":
        if not (
            ledger
            and mode == "sitl"
            and HERE.parent == root / "trials"
            and fault is None
        ):
            raise ValueError("experimental aim requires private adaptive SITL")
        from aim_control import Approach
    event(aim_profile=profile)
    approach = None
    last_output = None
    previous_tick = None
    while True:
        s = recv()
        if s.get("done"):
            event(final=s["final"])
            if not s["final"]["landed"]:
                raise ValueError("unconfirmed")
            sysctl.confirmed_landed()
            if ledger:
                schedule.metrics["evidence"] = ledger.summary()
                if review:
                    schedule.metrics["empty_review"] = dict(
                        selected=review.selected, exhausted=review.exhausted
                    )
                event(indications=ledger.summary())
                (save / "targets.json").write_text(
                    encode(dict(objects=ledger.targets, **ledger.summary()))
                )
            return results, imgs
        if s["seq"] != expected_seq:
            raise RuntimeError("out-of-order simulation sample")
        expected_seq += 1
        now = time.monotonic_ns()
        if (
            s.get("probe_dt")
            and mode == "sitl"
            and HERE.parent == root / "trials"
            and previous_tick is not None
        ):
            interval_ms = (now - previous_tick) / 1e6
            if interval_ms > 100:
                event(
                    control_interval_ms=round(interval_ms, 3),
                    seq=s["seq"],
                    phase=phase,
                    nav_t=s["t"],
                    sample_age_ms=round(1000 * s["age"], 3),
                    reset="pose_gap" in s,
                )
        previous_tick = now
        t = s["t"]
        x, y, z = s["xyz"]
        roll, pitch, yaw = s["rpy"]
        xyz = (x, y, z, yaw)
        vel = s["vel"]
        if "pose_gap" in s:
            # This is a new control action after a validated brake. Do not tick
            # the previous PID across a gap or change the core stale-data limit.
            if (
                phase not in {"scan", "aim", "transit", "approach"}
                or not started
                or not 0 < s["pose_gap"] <= 1
                or not s["armed"]
                or s["mode"] != 6
                or math.dist(previous_position, (x, y, z)) > 0.4
                or abs(z - h) > 0.18
                or math.hypot(*vel) > 0.7
            ):
                raise RuntimeError("cannot re-acquire the SITL target")
            settled = None
            if aim is not None:
                aim.stable = None
            if approach is not None:
                approach.reset()
            sysctl.maintain(target, 45.0, now)
            event(reacquired=keyname, gap=s["pose_gap"], phase=phase, seq=s["seq"])
        previous_position = (x, y, z)
        if not started:
            sysctl.takeoff(target, 25.0, now)
            event(start=t)
            started = True
        done, _, v = sysctl.tick(xyz, vel, now, now)
        meta = dict(phase=phase, target=target, label=keyname)
        request = False
        advance = False
        if phase == "takeoff":
            if done:
                advance = True
        elif phase == "descent":
            # Follow the approach line, then hand the last centimetres to simulated Auto Land.
            fraction = min(1.0, (t - start_descent) / 4.0)
            target = [
                p["points"][-2][0] * (1 - fraction) + 4.5 * fraction,
                p["points"][-2][1] * (1 - fraction) + 0.5 * fraction,
                max(0.075, h * (1 - fraction)),
                0.0,
            ]
            if fraction >= 1 and (
                math.dist((x, y), (4.5, 0.5)) < 0.06 or t - start_descent > 6
            ):
                sysctl.land()
                send(op="land", seq=s["seq"], meta=meta)
                continue
            sysctl.maintain(target, 10.0, now)
            _, _, v = sysctl.tick(xyz, vel, now, now)
        else:
            err = math.dist((x, y), target[:2])
            if phase == "transit":
                advance = err < 0.105
            elif phase == "aim":
                if active_id:
                    meta["target_id"] = active_id
                speed = math.hypot(*vel[:2])
                if aim is None:
                    advance = (err < 0.015 and speed < 0.065) or t - since > 3.5
                else:
                    delta = [target[0] - x, target[1] - y]
                    outcome, shift = aim.step(
                        t - since, delta, speed, allow_trim=approach is None
                    )
                    if approach is not None:
                        if not s.get("probe_dt") or last_output is None:
                            raise RuntimeError("unverified aim timing")
                        if outcome == "waiting":
                            center = (int(keyname[1]) * 0.5, int(keyname[3]) * 0.5)
                            old = approach.offset
                            new = approach.steer(
                                t, target[:2], (x, y), vel[:2], last_output, center
                            )
                            if old != new:
                                shift = new
                        meta["aim_control"] = dict(
                            profile=profile,
                            offset=approach.offset,
                            bias=approach.bias,
                            previous=last_output,
                        )
                    if shift:
                        correction = [target[0] + shift[0], target[1] + shift[1]]
                        # Never leave the current cell for a trim correction.
                        center = [int(keyname[1]) * 0.5, int(keyname[3]) * 0.5]
                        if all(abs(a - b) < 0.245 for a, b in zip(correction, center)):
                            if approach is None:
                                meta["trim"] = shift
                            sysctl.maintain([*correction, h, 0.0], 10.0, now)
                            _, _, v = sysctl.tick(xyz, vel, now, now)
                        else:
                            outcome = "waiting"
                    if outcome in ("settled", "expired"):
                        ledger.finish(active_id, outcome)
                        meta["indication"] = outcome
                    if outcome != "waiting":
                        schedule.metrics["aim_" + outcome] += 1
                        event(
                            aim=outcome,
                            target_id=active_id,
                            cell_id=keyname,
                            error_mm=round(err * 1000, 1),
                            elapsed_s=round(t - since, 2),
                        )
                    advance = outcome in ("settled", "expired")
            elif phase == "approach":
                advance = err < 0.03 and math.hypot(*vel[:2]) < 0.07
            elif phase == "scan":
                if (
                    err < 0.045
                    and math.hypot(*vel[:2]) < 0.09
                    and max(abs(roll), abs(pitch)) < 0.034
                ):
                    settled = settled if settled is not None else t
                else:
                    settled = None
                if "png" in s:
                    if (
                        future
                        or pending is None
                        or s.get("capture", s["seq"]) != pending
                    ):
                        raise RuntimeError("unmatched camera response")
                    frame = pending
                    pending = None
                    stamp = s.get("image_stamp", frame)
                    if (
                        stamp <= last_stamp
                        or s["seq"] - frame > 8
                        or not 0 <= s["frame_ms"] <= 250
                    ):
                        event(stale_frame=frame, cell_id=keyname)
                        settled = None
                    else:
                        last_stamp = stamp
                        last_capture = frame
                        begin = time.monotonic()
                        job = "detect"
                        pose = s.get("exposure", [x, y, s["z"], yaw, roll, pitch])
                        future = pool.submit(
                            detect_frame, s["png"], pose, keyname, repeat, det
                        )
                if pending is not None and s["seq"] - pending > 10:
                    raise TimeoutError("camera response overdue")
                if future is not None and future.done():
                    reply = future.result()
                    future = None
                    if job == "detect":
                        patch, found, residual = reply
                        if fault and fault.drop(found, repeat):
                            event(
                                disturbance="first_exposure_miss",
                                cell_id=keyname,
                                seq=frame,
                                withheld=found,
                            )
                            found = []
                        event(
                            proposals=found,
                            foreground_ratio=round(residual, 5),
                            cell_id=keyname,
                            ms=round((time.monotonic() - begin) * 1000, 2),
                            seq=frame,
                        )
                        if ledger:
                            if not repeat:
                                vote = CellVote(keyname, schedule.cfg.confirm_radius_m)
                            vote.add(frame, found)
                        if (
                            review
                            and not repeat
                            and review.request(keyname, found, residual)
                        ):
                            repeat = 1
                            settled = None
                            schedule.metrics["repeats"] += 1
                            schedule.record("recheck", "empty_foreground", cell=keyname)
                        elif repeat and ledger:
                            advance = True
                        elif repeat:
                            matched = confirm(
                                first, found, schedule.cfg.confirm_radius_m
                            )
                            if len(matched) != len(first) or len(matched) != len(found):
                                schedule.unresolved.append(keyname)
                                event(
                                    disagreement=keyname,
                                    first=len(first),
                                    second=len(found),
                                    matched=len(matched),
                                )
                            found = matched
                            advance = True
                        else:
                            reason = schedule.classify(keyname, found)
                            if reason == "pass":
                                advance = True
                            else:
                                job = "review"
                                future = pool.submit(
                                    schedule.check,
                                    keyname,
                                    found,
                                    patch,
                                    reason,
                                    36 - (t - since),
                                )
                    else:
                        schedule.finish_check(keyname, reply)
                        if reply["tool"] == "recheck":
                            repeat = True
                            # Require another settled frame, even if the rule was instantaneous.
                            settled = None
                            first = found
                        else:
                            advance = True
                    if advance and ledger and vote.needs_frame():
                        repeat = len(vote.frames)
                        advance = False
                        settled = None
                        schedule.metrics["repeats"] += 1
                        schedule.record(
                            "recheck",
                            "independent_frame" if repeat == 1 else "disagreement",
                            cell=keyname,
                        )
                    if advance:
                        repeat = 0
                        if ledger:
                            found = ledger.commit(vote)
                            if len(found) < len(vote.tracks) or vote.outside:
                                schedule.unresolved.append(keyname)
                                event(
                                    disagreement=keyname,
                                    frames=vote.frames,
                                    clusters=len(vote.tracks),
                                    confirmed=len(found),
                                    outside=vote.outside,
                                )
                        results[keyname] = found
                        event(cell=keyname, objects=found, seq=frame)
                        meta.update(cell=keyname, objects=found, evidence=frame)
                        if found:
                            imgs.append((keyname, patch))
                        for obj in reversed(found):
                            pt = obj[
                                "local_hit" if schedule.policy == "adaptive" else "hit"
                            ]
                            if all(abs(a - b) < 0.245 for a, b in zip(pt, target[:2])):
                                steps.appendleft(("aim", keyname, pt))
                                if ledger:
                                    queued_ids.appendleft(obj["target_id"])
                            elif ledger:
                                ledger.finish(obj["target_id"], "outside")
                                event(
                                    aim="outside",
                                    cell_id=keyname,
                                    target_id=obj["target_id"],
                                )
                elif (
                    future is None
                    and pending is None
                    and settled is not None
                    and t - settled > 0.22
                ):
                    request = True
                    pending = s["seq"] + 1
                    if pending <= last_capture:
                        raise RuntimeError("camera request order")
            if t - since > (38 if phase == "scan" else 12):
                raise TimeoutError(str((phase, keyname, xyz)))
        if advance:
            if steps:
                phase, keyname, pt = steps.popleft()
            else:
                phase, keyname, pt = "descent", "", p["points"][-2]
                start_descent = t
            target = [*pt, h, 0.0]
            active_id = queued_ids.popleft() if ledger and phase == "aim" else None
            aim = (
                Aim(schedule.cfg)
                if phase == "aim" and schedule.policy == "adaptive"
                else None
            )
            approach = Approach() if aim is not None and profile != "classic" else None
            settled = None
            since = t
            sysctl.maintain(target, 45.0, now)
            _, _, v = sysctl.tick(xyz, vel, now, now)
        last_output = tuple(v[:2])
        if "aim_control" in meta:
            # The final command may already be for the next action.
            meta["aim_control"].update(output=last_output, advanced=advance)
        send(op="velocity", v=v, seq=s["seq"], camera=request, meta=meta)


def panel(samples):
    # Positive ROIs only, ordered by visit, without labels for species.
    rows = []
    for k, roi in samples[:16]:
        im = cv.resize(roi[40:200, 40:200], (192, 192))
        cv.putText(im, k, (5, 22), cv.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        rows.append(im)
    if not rows:
        return None
    while len(rows) % 4:
        rows.append(np.zeros_like(rows[0]))
    return np.vstack([np.hstack(rows[i : i + 4]) for i in range(0, len(rows), 4)])


class Scan:
    name = "h25_jetson"

    def __init__(self, images, schedule):
        self.images = images
        self.schedule = schedule
        self.det = Detector(
            root / "assets",
            [(int(k[1]), int(k[3])) for k in cfg["blocked"]],
            interior=(
                mode == "sitl"
                and HERE.parent == root / "trials"
                and os.getenv("H25_AIM_PROFILE") == "interior"
            ),
        )

    def call(self, skill, index, node, remaining):
        if index or skill not in ("rows", "cols"):
            raise ValueError("one full scan only")
        schedule = self.schedule
        p = schedule.plans[skill]
        schedule.record("scan", skill)
        (save / "route.json").write_text(encode(p))
        if mode == "sitl":
            with ThreadPoolExecutor(max_workers=1) as pool:
                cells, imgs = survey(p, self.det, schedule, pool)
        elif mode == "static":
            cells = {}
            imgs = []
            for k in p["grid"]:
                if k in cells:
                    continue
                patch = cv.imread(str(root / "static" / (k + ".png")))
                t = time.monotonic()
                cells[k] = self.det.detect(patch, int(k[1]), int(k[3]))
                event(cell=k, objects=cells[k], ms=(time.monotonic() - t) * 1000)
                reason = schedule.classify(k, cells[k], static=True)
                if reason != "pass":
                    reply = schedule.check(k, cells[k], patch, reason, remaining)
                    schedule.finish_check(k, reply, static=True)
                if cells[k]:
                    imgs.append((k, patch))
        else:
            raise ValueError(mode)
        if set(cells) != set(p["grid"]):
            raise ValueError("incomplete survey")
        totals = collections.Counter(
            obj["name"] for items in cells.values() for obj in items
        )
        info = dict(
            count=sum(totals.values()),
            by_species=dict(totals),
            coverage=len(cells),
            by_cell={k: [o["name"] for o in v] for k, v in cells.items() if v},
        )
        if schedule.unresolved:
            info["unresolved_cells"] = schedule.unresolved
        mosaic = panel(imgs)
        if mosaic is not None:
            data = cv.imencode(".png", mosaic)[1].tobytes()
            (save / "panel.png").write_bytes(data)
            info["image_sha256"] = hashlib.sha256(data).hexdigest()
            self.images[info["image_sha256"]] = data
        (save / "cells.json").write_text(encode(cells))
        event(summary=info)
        return dict(phase="succeeded", observation=info)


def main():
    if mode not in ("static", "sitl"):
        raise ValueError("invalid mode or id")
    if mode == "sitl":
        s = recv()
        if s.get("kind") != "Gazebo-Iris-SITL" or not s["ready"] or s["start"]["armed"]:
            raise ValueError("simulator required")
    images = {}
    mission = load_mission(HERE / "mission.json")
    mission.spec["requirements"].append(cfg["goal"])
    plans = {axis: plan(cfg, axis) for axis in mission.skills}
    for axis, skill in mission.skills.items():
        skill["description"] += f"，总长度{plans[axis]['length']}米"
    chat = Chat(
        "http://127.0.0.1:18080/v1/chat/completions", "local", None, None, images
    )
    policy = os.environ.get("QUAD_H25_POLICY", "agent")
    schedule = Schedule(policy, chat, plans, event)
    if policy == "adaptive" and (
        mission.spec["id"] != schedule.cfg.task or set(plans) != {"rows", "cols"}
    ):
        raise ValueError("adaptive schedule requires H25Survey")
    model = os.environ.get("QUAD_H25_MODEL", "local")
    event(begin=mode, model=model, policy=policy)
    schedule.record("start", mode)
    with (save / "journal.jsonl").open("x") as f:
        result = Planner(mission, Scan(images, schedule), schedule, Journal(f)).run()
    result["scheduling"] = dict(
        schedule.metrics, model=model, unresolved=schedule.unresolved
    )
    schedule.record("complete", result["code"])
    event(finish=result)
    (save / "result.json").write_text(encode(result))
    print(encode(result), file=sys.stderr)
    return int(result["status"] != "succeeded")


if __name__ == "__main__":
    sys.exit(main())

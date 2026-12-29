"""Verify an inspection recording against a fixed pilot before reporting local metrics."""

import argparse
import json
import math
import hashlib
from pathlib import Path
from statistics import median
from zipfile import ZipFile
from missionbench import checked

from PIL import Image
from mb_split import candidates, needs_read
from mb_audit import evaluate
from relative import command, goal, DONE
from grounding import region, steer, confirm_read


def read(folder, name):
    return json.loads((folder / name).read_text())


def same(a, b):
    return len(a) == len(b) == 4 and math.dist(a, b) < 1e-5


def verify_motion(state, action, magnitude, move):
    target = goal(state, action, magnitude)
    end = move["actual"]
    if (
        not same(target, move["goal"])
        or not math.isclose(
            math.dist(end[:3], state[:3]), move["translation_m"], abs_tol=1e-5
        )
        or not math.isclose(
            math.dist(end[:3], target[:3]), move["residual_m"], abs_tol=1e-5
        )
    ):
        raise ValueError("inconsistent relative move")
    if move["collision"]:
        return "collision"
    if move["residual_m"] > 1.5 or abs(math.remainder(end[3] - target[3], 360)) > 9:
        return "movement_error"
    return None


def check_action(brief, step, history, photo, protocol):
    """Replay deterministic control with the recorded detector and crop responses."""
    observation = step["observation"]
    roi = region(observation)
    if protocol == "approach-v1":
        from mb_approach import control

        if step != control(
            brief, observation, history, step["verification"], step["initial"]
        ):
            raise ValueError("approach disagreement")
        return roi
    detail = observation["kind"] == "detail"
    wants_check = bool(
        roi
        and (detail or max(roi[2:]) >= 0.26)
        and abs(roi[0] - 0.5) < 0.22
        and abs(roi[1] - 0.5) < 0.22
    )
    check = step["verification"]
    if (check is not None) != wants_check:
        raise ValueError("missing or spurious crop check")
    complete = wants_check and check["verdict"] == "complete"
    expected = dict(
        action=DONE if complete else steer(brief, roi, history, detail),
        observation=observation,
        answer=check["answer"] if complete else "",
        verification=check,
    )
    if protocol == "read-v4":
        expected = confirm_read(brief, expected, history, photo)
    if expected != step:
        raise ValueError("action does not follow recorded perception")
    return roi


def guard_report(folder):
    """Summarize recorded samples only. A missing or interrupted guard is not a pass."""
    path = folder / "resources.jsonl"
    if not path.is_file() or not path.stat().st_size:
        return dict(samples=0, observed_ok=False)
    data = [json.loads(line) for line in path.read_text().splitlines()]
    floor = data[0]["reserve_mib"]
    if type(floor) is not int or floor < 8704:
        raise ValueError("unsafe memory reserve")
    previous = None
    largest_gap = 0.0
    for row in data:
        t, free, psi = row["time"], row["available_mib"], row["pressure"]
        if (
            type(free) is not int
            or free < 0
            or not math.isfinite(t)
            or not math.isfinite(psi)
            or not 0 <= psi <= 100
            or row["reserve_mib"] != floor
            or (row["abort"] is not None and not isinstance(row["abort"], str))
        ):
            raise ValueError("invalid resource sample")
        if previous is not None:
            if t < previous["time"] or previous["abort"] is not None:
                raise ValueError("invalid resource timeline")
            largest_gap = max(largest_gap, t - previous["time"])
        previous = row
    low = min(row["available_mib"] for row in data)
    high = max(row["pressure"] for row in data)
    abort = data[-1]["abort"]
    return dict(
        samples=len(data),
        reserve_mib=floor,
        min_available_mib=low,
        min_margin_mib=low - floor,
        peak_app_pressure=high,
        longest_log_gap_s=round(largest_gap, 3),
        abort=abort,
        observed_ok=abort is None and low >= floor and high < 3 and largest_gap <= 3,
    )


def trace(folder, episode, source):
    meta = read(folder, "trial.json")
    result = read(folder, "result.json")
    protocol = "read-v4" if needs_read(episode.brief) else "visual-servo-v2"
    comparison = meta.get("split") == "comparison"
    if comparison:
        from mb_approach import requested

        if needs_read(episode.brief) or not requested(episode.brief):
            raise ValueError("invalid approach task")
        protocol = "approach-v1"
    if (
        meta.get("split") not in {"held_out", "retry", "comparison"}
        or comparison != ("comparison_of" in meta)
        or (meta["split"] == "retry") != ("retry_of" in meta)
        or meta.get("selection") != "inspection-v1"
        or meta["protocol"] != protocol
        or meta["limit"] != 20
        or meta["episode"] != episode.code
        or meta["full"]
        or meta["model"] != "8b"
        or result["episode"] != episode.code
        or result["official_score"] is not None
    ):
        raise ValueError("wrong trial protocol")
    names = [
        "mb_run.py",
        "missionbench.py",
        "grounding.py",
        "relative.py",
        "mb_split.py",
    ]
    if (source / "mb_resource.py").exists():
        names.append("mb_resource.py")
    if comparison:
        names.append("mb_approach.py")
    if set(meta["source_sha256"]) != set(names):
        raise ValueError("incomplete pilot source manifest")
    for name in names:
        if (
            meta["source_sha256"][name]
            != hashlib.sha256((source / name).read_bytes()).hexdigest()
        ):
            raise ValueError("different pilot source: " + name)
    reason = result["reason"]
    if reason == "error":
        return dict(detail=result.get("detail"), verified=False)
    steps = result["history"]
    total = len(steps) + (reason in ("step_limit", "unresolved_target"))
    if reason == "step_limit" and len(steps) != min(
        meta["limit"], episode.brief.max_actions
    ):
        raise ValueError("wrong budget")
    if (
        not total
        or len(list(folder.glob("state-*.json"))) != total
        or len(list(folder.glob("eye-*.jpg"))) != total
    ):
        raise ValueError("missing or extra frame")
    poses = []
    delays = []
    residuals = []
    frames = set()
    pauses = []
    labels = []
    seen = checks = 0
    resolved = None
    previous = []
    for i in range(total):
        s = read(folder, f"state-{i:02d}.json")
        origin = s["actual"]
        if s["step"] != i:
            raise ValueError("wrong frame index")
        if i and not same(origin, poses[-1]):
            # Keep the failed continuity check. Geometry is still independently
            # calculable from the recorded move endpoints, never impute a pose.
            pauses.append(
                dict(
                    index=i,
                    delta_m=math.dist(origin[:3], poses[-1][:3]),
                    delta_yaw_deg=abs(math.remainder(origin[3] - poses[-1][3], 360)),
                )
            )
        if i == 0 and (
            math.dist(origin[:3], episode.spawn[:3]) >= 0.5
            or abs(math.remainder(origin[3] - episode.spawn[3], 360)) >= 1
        ):
            raise ValueError("invalid starting pose")
        path = folder / f"eye-{i:02d}.jpg"
        with Image.open(path) as img:
            if img.size != (1920, 1080):
                raise ValueError("wrong camera")
            img.verify()
        if reason == "step_limit" and i == len(steps):
            resolved = "step_limit"
            break
        record = read(folder, f"choice-{i:02d}.json")
        step = record["actor"]
        delays.append(record["wall_sec"])
        found = check_action(episode.brief, step, previous, path.read_bytes(), protocol)
        seen += bool(found)
        labels.append(step["observation"]["label"])
        checks += step["verification"] is not None
        if step.get("reading"):
            if (
                step["reading"]["frame"]
                != hashlib.sha256(path.read_bytes()).hexdigest()
            ):
                raise ValueError("wrong reading source")
            frames.add(step["reading"]["frame"])
        if i == len(steps):
            if step["action"] is not None:
                raise ValueError("missing movement")
            resolved = "unresolved_target"
            break
        if step != steps[i]:
            raise ValueError("mismatched decision")
        action, n = command(episode.brief, step["action"], previous)
        previous.append(step)
        if action == DONE:
            if not found or step["verification"]["verdict"] != "complete":
                raise ValueError("report without visible evidence")
            if protocol == "read-v4" and (
                len(frames) < 2 or step.get("agreement") != "confirmed"
            ):
                raise ValueError("OCR without two views")
            resolved = "reported"
        else:
            move = read(folder, f"move-{i:02d}.json")
            resolved = verify_motion(origin, action, n, move)
            residuals.append(move["residual_m"])
            poses.append(move["actual"])
        if resolved and i != total - 1:
            raise ValueError("activity after termination")
    if (
        not resolved
        or resolved != reason
        or len(delays) != len(list(folder.glob("choice-*.json")))
    ):
        raise ValueError("incorrect termination")
    return dict(
        verified=not pauses,
        pause_mismatches=pauses,
        motion_reproduced=True,
        protocol=protocol,
        observations=total,
        decisions=len(delays),
        detections=seen,
        labels=labels,
        checks=checks,
        read_views=len(frames),
        motion_count=len(poses),
        max_residual_m=round(max(residuals, default=0), 3),
        decision_s=round(sum(delays), 3),
        median_s=round(median(delays), 3),
        answer=steps[-1]["answer"] if reason == "reported" else None,
    )


def interrupted_prefix(folder, episode, protocol):
    """Do not infer movement from intent or assign a terminal score to an abort."""
    frames = sorted(folder.glob("state-*.json"))
    choices = sorted(folder.glob("choice-*.json"))
    moves = sorted(folder.glob("move-*.json"))
    if not len(moves) <= len(choices) <= len(frames) <= len(moves) + 1:
        raise ValueError("inconsistent interrupted trial")
    history = []
    times = []
    gaps = []
    last = None
    checks = 0
    for i in range(len(frames)):
        state = read(folder, f"state-{i:02d}.json")
        if state["step"] != i:
            raise ValueError("interrupted frame order")
        pose = state["actual"]
        if last is not None and not same(pose, last):
            gaps.append(i)
        if i >= len(choices):
            break
        decision = read(folder, f"choice-{i:02d}.json")
        actor = decision["actor"]
        check_action(
            episode.brief,
            actor,
            history,
            (folder / f"eye-{i:02d}.jpg").read_bytes(),
            protocol,
        )
        times.append(decision["wall_sec"])
        checks += actor.get("verification") is not None
        history.append(actor)
        if i >= len(moves):
            break
        op, n = command(episode.brief, actor["action"], history[:-1])
        move = read(folder, f"move-{i:02d}.json")
        anomaly = verify_motion(pose, op, n, move)
        if anomaly and i < len(moves) - 1:
            raise ValueError("activity after interrupted movement anomaly")
        last = move["actual"]
    return dict(
        observations=len(frames),
        decisions=len(choices),
        checks=checks,
        completed_moves=len(moves),
        decision_s=round(sum(times), 3),
        labels=[a["observation"]["label"] for a in history],
        unacknowledged=history[-1]["action"] if len(choices) > len(moves) else None,
        pause_mismatches=gaps,
        collision=any(
            read(folder, f"move-{i:02d}.json")["collision"] for i in range(len(moves))
        )
        if moves
        else None,
    )


def report(upstream, archive, source, folders):
    index = candidates(archive)
    rows = evaluate(upstream, archive, folders)
    if len({r["episode"] for r in rows}) != len(rows):
        raise ValueError("duplicate attempt in batch")
    for row, folder in zip(rows, folders, strict=True):
        episode = index[row["episode"]]
        row.update(trace(folder, episode, source))
        meta = read(folder, "trial.json")
        if (source / "mb_resource.py").exists() and "decisions" in row:
            row["relocalizations"] = sum(
                read(folder, f"choice-{i:02d}.json")["actor"].get("initial") is not None
                for i in range(row["decisions"])
            )
            row["inference_requests"] = (
                row["decisions"] + row["checks"] + row["relocalizations"]
            )
        if meta["split"] == "comparison":
            row["comparison_of"] = meta["comparison_of"]
        if meta["split"] == "retry":
            row["retry_of"] = meta["retry_of"]
        if (source / "mb_resource.py").exists():
            row["resource_guard"] = guard_report(folder)
            if not row["resource_guard"]["observed_ok"]:
                row["verified"] = False
    # Only after the run has been scored and its action evidence checked.
    with ZipFile(archive) as z:
        for folder, row in zip(folders, rows, strict=True):
            if row["reason"] == "error" and "resource_guard" not in row:
                continue
            episode = index[row["episode"]]
            if row["reason"] == "error":
                part = interrupted_prefix(
                    folder, episode, read(folder, "trial.json")["protocol"]
                )
                row["partial"] = part
                if not part["observations"]:
                    continue
            target = checked(z, episode.config_path)["ground_truth"]["waypoint_gt"]
            xyz = [target.get(k, 0.0) for k in ("x", "y", "z")]
            points = [episode.spawn] + [
                read(folder, "move-%02d.json" % i)["actual"]
                for i in range(
                    row["motion_count"]
                    if row["reason"] != "error"
                    else row["partial"]["completed_moves"]
                )
            ]
            curve = [round(math.dist(p[:3], xyz), 3) for p in points]
            if row["reason"] == "error":
                row["partial"].update(
                    distances_m=curve, closest_m=min(curve), last_recorded_m=curve[-1]
                )
                continue
            if min(curve) != row["closest_m"] or curve[-1] != row["end_m"]:
                raise ValueError("range trace disagrees with upstream geometry")
            row["distances_m"] = curve
            tol = checked(z, episode.config_path)["tolerances"]
            gaps = [abs(points[-1][i] - v) for i, v in enumerate(xyz)]
            gaps.append(abs(math.remainder(points[-1][3] - target.get("yaw", 0), 360)))
            axis = {
                k: dict(
                    error=round(v, 4),
                    limit=tol.get(k, 15 if k == "yaw" else 5),
                    passed=v <= tol.get(k, 15 if k == "yaw" else 5),
                )
                for k, v in zip(("x", "y", "z", "yaw"), gaps)
            }
            if all(d["passed"] for d in axis.values()) != row["end_within_tolerance"]:
                raise ValueError("axis check disagrees with upstream geometry")
            row["final_axes"] = axis
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("upstream", type=Path)
    ap.add_argument("archive", type=Path)
    ap.add_argument("source", type=Path, help="directory of frozen pilot scripts")
    ap.add_argument("folders", type=Path, nargs="+")
    print(
        json.dumps(
            report(**vars(ap.parse_args())),
            ensure_ascii=False,
            allow_nan=False,
            indent=2,
        )
    )

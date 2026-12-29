"""Post-flight, optimistic movement-budget bound for visual-servo-v2 and read-v4.

Reference poses may be read only from a completed recording and its offline
evaluation archive. Never import this module into the action-selection path.
"""

import argparse
import json
import math
from pathlib import Path
from zipfile import ZipFile

from mb_split import candidates
from missionbench import checked
from relative import TRANSLATIONS, options


def budget(displacement, limits, cap, slots, pending, residual=1.5):
    """Relax headings and obstacles. Include one decision for submitting the answer.

    Each command changes either horizontal range or height. Credit the full error
    allowance on BOTH axes at each step, even when that would be unattainable.
    A failed bound implies a shortfall; passing gives no guarantee.
    """
    if not (
        cap > 0
        and slots >= 1
        and residual >= 0
        and all(math.isfinite(t) for t in (*displacement, *limits, cap, residual))
    ):
        raise ValueError("invalid flight budget")
    op, amount = pending.split()
    amount = float(amount)
    if op not in TRANSLATIONS or not (0 < amount <= cap):
        raise ValueError("pending motion is outside the controller envelope")
    dx, dy, dz = [
        max(0.0, abs(d) - limit) for d, limit in zip(displacement, limits, strict=True)
    ]
    horizontal = math.hypot(dx, dy)
    vertical = op in ("move_up", "move_down")
    moves = slots - 1
    allocations = []
    for h in range(moves + 1):
        v = moves - h
        if (vertical and not v) or (not vertical and not h):
            continue
        horizontal_cap = h * cap - (0 if vertical else cap - amount) + moves * residual
        vertical_cap = v * cap - (cap - amount if vertical else 0) + moves * residual
        allocations.append(
            {
                "horizontal_moves": h,
                "vertical_moves": v,
                "optimistic_horizontal_m": horizontal_cap,
                "optimistic_vertical_m": vertical_cap,
                "not_ruled_out": horizontal_cap >= horizontal and vertical_cap >= dz,
            }
        )
    return {
        "decision_slots": slots,
        "reserved_for_submission": 1,
        "max_m": cap,
        "pending": pending,
        "minimum_horizontal_m": round(horizontal, 3),
        "minimum_vertical_m": round(dz, 3),
        "residual_allowance_m": residual,
        "ruled_out": not any(x["not_ruled_out"] for x in allocations),
        "allocations": allocations,
    }


def analyze(archive, folder):
    def read(name):
        return json.loads((folder / name).read_text())

    trial = read("trial.json")
    result = read("result.json")
    if (
        result.get("episode") != trial.get("episode")
        or trial["protocol"] not in {"visual-servo-v2", "read-v4"}
        or result.get("reason") != "error"
        or not (folder / "resources.jsonl").exists()
    ):
        raise ValueError("expected an interrupted, guarded inspection")
    ep = candidates(archive)[trial["episode"]]
    count = len(list(folder.glob("move-*.json")))
    if len(list(folder.glob("choice-*.json"))) != count + 1:
        raise ValueError("expected one unacknowledged decision")
    pose = read(f"state-{count:02d}.json")["actual"]
    step = read(f"choice-{count:02d}.json")["actor"]["action"]
    if step not in options(ep.brief):
        raise ValueError("unavailable action")
    with ZipFile(archive) as z:
        config = checked(z, ep.config_path)
    target = config["ground_truth"]["waypoint_gt"]
    delta = [target[k] - pose[i] for i, k in enumerate("xyz")]
    limits = [config["tolerances"][k] for k in "xyz"]
    sizes = [
        float(a.split()[1]) for a in options(ep.brief) if a.startswith("move_forward ")
    ]
    cap = min(sizes, key=lambda a: abs(a - ep.brief.step_m / 2))
    return {
        "run": folder.name,
        "episode": ep.code,
        "completed": count,
        **budget(
            delta, limits, cap, min(ep.brief.max_actions, trial["limit"]) - count, step
        ),
    }


def headroom(
    horizontal, vertical, available_moves, h_cap, v_cap, small_view=0, residual=1.5
):
    """Relax headings and charge an optional small verification translation.

    Both axes benefit from the full residual allowance and small translation.
    This can exclude a schedule but cannot confirm one.
    """
    if (
        type(available_moves) is not int
        or available_moves < 0
        or not all(
            math.isfinite(x) and x >= 0
            for x in (horizontal, vertical, h_cap, v_cap, small_view, residual)
        )
        or not min(h_cap, v_cap) > 0
    ):
        raise ValueError("invalid headroom problem")
    extra = available_moves * residual + small_view
    need_h = math.ceil(max(0, horizontal - extra) / h_cap)
    need_v = math.ceil(max(0, vertical - extra) / v_cap)
    return available_moves - need_h - need_v - int(small_view > 0)


def timing_curve(archive, folder):
    """Retrospective audit of an interrupted, unconfirmed read-v4 approach only."""

    def read(name):
        return json.loads((folder / name).read_text())

    trial = read("trial.json")
    result = read("result.json")
    if (
        result["reason"] != "error"
        or result["episode"] != trial["episode"]
        or trial["protocol"] != "read-v4"
        or trial["velocity_cap_mps"] != 2.25
        or not (folder / "resources.jsonl").is_file()
    ):
        raise ValueError("expected an interrupted read-v4 recording")
    ep = candidates(archive)[trial["episode"]]
    with ZipFile(archive) as z:
        cfg = checked(z, ep.config_path)
    sizes = [
        float(x.split()[1]) for x in options(ep.brief) if x.startswith("move_forward ")
    ]
    cap = min(sizes, key=lambda n: abs(n - ep.brief.step_m * 0.5))
    # Existing motion timeouts are 28s for XY, 20s for Z. Use constant-speed
    # travel as the most optimistic model of a command respecting the setpoint.
    h_cap = max(n for n in sizes if n <= cap and n / min(2.25, max(0.6, 0.5 * n)) <= 28)
    v_cap = max(
        n for n in sizes if n <= cap and n / min(2.25, max(0.8, 0.65 * n)) <= 20
    )
    timeline = []
    for k in range(len(list(folder.glob("state-*.json")))):
        state = read(f"state-{k:02d}.json")
        if state["step"] != k:
            raise ValueError("inconsistent frame index")
        if k and read(f"choice-{k - 1:02d}.json")["actor"].get("reading"):
            break
        gap = [
            max(
                0.0,
                abs(cfg["ground_truth"]["waypoint_gt"][axis] - state["actual"][j])
                - cfg["tolerances"][axis],
            )
            for j, axis in enumerate("xyz")
        ]
        h, v = math.hypot(*gap[:2]), gap[2]
        moves = min(ep.brief.max_actions, trial["limit"]) - k - 1
        if moves < 0:
            break
        timeline.append(
            {
                "completed": k,
                "horizontal_m": round(h, 3),
                "vertical_m": round(v, 3),
                "moves_before_submission": moves,
                "relaxed": headroom(h, v, moves, cap, cap),
                "with_read": headroom(h, v, moves, cap, cap, min(sizes)),
                "nominal_with_read": headroom(h, v, moves, h_cap, v_cap, min(sizes)),
            }
        )
    return {
        "episode": ep.code,
        "run": folder.name,
        "cap_m": cap,
        "nominal_xy_cap_m": h_cap,
        "nominal_z_cap_m": v_cap,
        "small_view_m": min(sizes),
        "reserve_submission": 1,
        "timeline": timeline,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--timing", action="store_true")
    args = parser.parse_args()
    inspect_run = timing_curve if args.timing else analyze
    print(json.dumps(inspect_run(args.archive, args.folder), allow_nan=False, indent=2))

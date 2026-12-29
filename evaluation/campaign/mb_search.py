"""Offline first-difference replay for a bounded cold-start yaw search.

Only the action proposal is observable in a previous run. Do not infer that the
target would be visible after the first unobserved turn.
"""

import argparse
import json
from pathlib import Path

from missionbench import catalog
from relative import command, options


def sweep(brief):
    # Leave at least two decisions after a full sweep, for approach and verification.
    if brief.max_actions < 5 or not 0 < brief.fov_degrees < 180:
        return ()
    angles = {
        float(action.split()[1]): action
        for action in options(brief)
        if action.startswith("turn_right ")
    }
    # Keep overlap with the central view. Reject turns near the simulator's 2° tolerance.
    candidates = [
        a for a in angles if 5 <= a <= brief.fov_degrees / 2 and 2 * a in angles
    ]
    if not candidates:
        return ()
    a = max(candidates)
    return (angles[a], angles[2 * a].replace("right", "left"), angles[a])


def cold_start(brief, step, history):
    """Propose turns only on an explicit, uninterrupted sequence of missing observations."""
    plan = sweep(brief)
    i = len(history)
    if i >= len(plan) or step["action"] is not None:
        return None
    if any(
        old["action"] != expected
        for old, expected in zip(history, plan[:i], strict=True)
    ):
        return None
    for item in [*history, step]:
        obs = item["observation"]
        if (
            obs["kind"] != "missing"
            or obs["bbox_2d"] != [0, 0, 0, 0]
            or item.get("verification") is not None
            or item.get("answer")
            or item.get("reading")
        ):
            return None
    command(brief, plan[i], history)
    return plan[i]


def replay(brief, folder):
    result = json.loads((folder / "result.json").read_text())
    if result["reason"] == "error":
        return {"run": folder.name, "status": "incomplete"}
    history = []
    for i, path in enumerate(sorted(folder.glob("choice-*.json"))):
        step = json.loads(path.read_text())["actor"]
        proposed = cold_start(brief, step, history)
        if proposed:
            return {
                "run": folder.name,
                "status": "diverged",
                "index": i,
                "recorded": step["action"],
                "proposed": proposed,
                "outcome": None,
            }
        history.append(step)
    return {"run": folder.name, "status": "unchanged", "decisions": len(history)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    briefs = {
        e.code: e.brief
        for split in ("unit", "test")
        for e in catalog(args.archive, split)
    }
    summary = []
    for folder in args.folders:
        trial = json.loads((folder / "trial.json").read_text())
        summary.append(replay(briefs[trial["episode"]], folder))
    print(json.dumps(summary, indent=2, allow_nan=False))

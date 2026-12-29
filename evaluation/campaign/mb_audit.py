"""Post-flight audit only. Reuse the upstream geometry function without sending results to pilots."""

import argparse
import importlib.util
import json
import math
from pathlib import Path
from zipfile import ZipFile
from missionbench import catalog, checked
from relative import command, DONE


def scorer(upstream):
    spec = importlib.util.spec_from_file_location(
        "upstream_geometry", upstream / "experiment_automation/recalculate_metrics.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.recalculate_evaluation


def coordinates(values):
    if len(values) != 4 or not all(math.isfinite(v) for v in values):
        raise ValueError("invalid pose")
    return dict(zip(("x", "y", "z", "yaw"), values))


def compare(answer, expected):
    """Literal comparison for diagnostic OCR only, with case/outer whitespace normalized."""
    return (
        answer.strip().casefold() == expected.strip().casefold()
        if expected.strip()
        else None
    )


def audit(folder, episodes, z, geometry):
    def read(name):
        return json.loads((folder / name).read_text())

    trial = read("trial.json")
    result = read("result.json")
    episode = episodes[trial["episode"]]
    reason = result["reason"]
    if result["episode"] != episode.code:
        raise ValueError("episode mismatch")
    row = dict(
        run=folder.name,
        episode=episode.code,
        scene=episode.environment,
        reason=reason,
        official_score=None,
    )
    if reason in ("error", "observation_only"):
        return row
    poses = []
    history = []
    reported = False
    collision = False
    answer = ""
    if (
        not 0
        <= result["actions"]
        == len(result["history"])
        <= min(episode.brief.max_actions, trial["limit"])
    ):
        raise ValueError("action count mismatch")
    for index, step in enumerate(result["history"]):
        actor = read(f"choice-{index:02d}.json")["actor"]
        if actor != step or reported or collision:
            raise ValueError("inconsistent control trace")
        op, _ = command(episode.brief, actor["action"], history)
        history.append(actor)
        if op == DONE:
            reported = True
            answer = actor["answer"]
        else:
            move = read(f"move-{index:02d}.json")
            poses.append(coordinates(move["actual"]))
            collision = move["collision"]
    if (
        reported != (reason == "reported")
        or collision != (reason == "collision")
        or len(poses) != len(list(folder.glob("move-*.json")))
    ):
        raise ValueError("termination inconsistent with evidence")
    doc = checked(z, episode.config_path)
    truth = doc["ground_truth"]
    stats = geometry(
        coordinates(episode.spawn), poses, truth["waypoint_gt"], doc["tolerances"]
    )
    row.update(
        movements=len(poses),
        collision=collision,
        reported=reported,
        closest_m=round(stats["min_distance_to_target"], 3),
        end_m=round(stats["final_distance_to_target"], 3),
        visited_5m=bool(stats["oracle_success"]),
        end_within_tolerance=bool(stats["success_rate"]),
        answer_exact=compare(answer, truth.get("task_gt") or ""),
    )
    return row


def evaluate(upstream, archive, folders):
    geometry = scorer(upstream)
    episodes = {
        e.code: e for split in ("test", "unit") for e in catalog(archive, split)
    }
    with ZipFile(archive) as z:
        return [audit(f, episodes, z, geometry) for f in folders]


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("upstream", type=Path)
    p.add_argument("archive", type=Path)
    p.add_argument("folders", type=Path, nargs="+")
    args = p.parse_args()
    print(
        json.dumps(
            evaluate(args.upstream, args.archive, args.folders),
            indent=2,
            allow_nan=False,
        )
    )

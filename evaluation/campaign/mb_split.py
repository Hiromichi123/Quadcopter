"""Select first-attempt visual inspections by public manifest ID, never by answer."""

import argparse
import json
import re
from pathlib import Path
from missionbench import catalog


def candidates(archive):
    development = {e.code for e in catalog(archive)}
    return {e.code: e for e in catalog(archive, "test") if e.code not in development}


def attempts(root):
    seen = {}
    for file in sorted((root / "runs").glob("*/trial.json")):
        record = json.loads(file.read_text())
        seen.setdefault(record["episode"], []).append(file.parent.name)
    return seen


def select(root, codes):
    if not codes or len(set(codes)) != len(codes):
        raise ValueError("expected distinct held-out mission IDs")
    index = candidates(root / "test_dataset.zip")
    seen = attempts(root)
    selected = []
    for code in codes:
        e = index.get(code)
        if not e or e.category != "Visual_Inspection":
            raise ValueError(f"{code} is not a reserved visual inspection")
        if code in seen:
            raise ValueError(f"already attempted {code}: {seen[code]}")
        if (e.brief.pitch_degrees, e.brief.fov_degrees) != (-45, 90):
            raise ValueError("unsupported camera calibration")
        selected.append(e)
    return selected


def retry_init(root, run):
    """Recover one diagnosed pre-observation interruption, never another first attempt."""
    if not re.fullmatch(r"[0-9]{19}", run):
        raise ValueError("invalid interrupted run ID")
    folder = root / "runs" / run
    trial = json.loads((folder / "trial.json").read_text())
    result = json.loads((folder / "result.json").read_text())
    logs = (folder / "resources.jsonl").read_text().splitlines()
    code = trial["episode"]
    episode = candidates(root / "test_dataset.zip").get(code)
    if (
        episode is None
        or episode.category != "Visual_Inspection"
        or (episode.brief.pitch_degrees, episode.brief.fov_degrees) != (-45, 90)
        or attempts(root).get(code) != [run]
        or trial.get("split") != "held_out"
        or trial.get("selection") != "inspection-v1"
        or result.get("episode") != code
        or result.get("reason") != "error"
        or not logs
        or json.loads(logs[-1]).get("abort")
        not in {"application pressure", "low host memory", "competing renderer"}
        or any(
            any(folder.glob(pattern))
            for pattern in ("eye-*.jpg", "state-*.json", "choice-*.json", "move-*.json")
        )
    ):
        raise ValueError("expected a single guarded interruption before observation")
    return episode


def needs_read(brief):
    """Register transcription policy using only the wording of the request."""
    return bool(
        re.search(
            r"\b(?:read|letters?|characters?|alphabet|words?|numbers?|digits?|text|inscription|license plate|registration plate|what (?:does|is).*say)\b",
            brief.instruction,
            re.I,
        )
    )


def inventory(root):
    seen = attempts(root)
    return [
        dict(
            code=e.code,
            scene=e.environment,
            category=e.category,
            limit=e.brief.max_actions,
            max_m=e.brief.step_m,
            runs=seen.get(e.code, []),
        )
        for e in candidates(root / "test_dataset.zip").values()
    ]


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    print(json.dumps(inventory(p.parse_args().root), indent=2))


def select_approach(root, run):
    """A separate, explicitly labeled comparison on an already reported case."""
    from mb_approach import requested

    if not re.fullmatch(r"[0-9]{19}", run):
        raise ValueError("invalid comparison ID")
    folder = root / "runs" / run
    trial = json.loads((folder / "trial.json").read_text())
    result = json.loads((folder / "result.json").read_text())
    episode = candidates(root / "test_dataset.zip").get(trial["episode"])
    if (
        episode is None
        or episode.category != "Visual_Inspection"
        or trial.get("split") != "held_out"
        or trial.get("protocol") != "visual-servo-v2"
        or result.get("reason") != "reported"
        or result.get("episode") != episode.code
        or attempts(root).get(episode.code) != [run]
        or (episode.brief.pitch_degrees, episode.brief.fov_degrees) != (-45, 90)
        or needs_read(episode.brief)
        or not requested(episode.brief)
    ):
        raise ValueError("expected a single completed visual approach baseline")
    return episode

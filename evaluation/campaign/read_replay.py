"""Check the first change to a previously captured read policy, never simulate its unknown outcome."""

import argparse
from pathlib import Path
import json
from grounding import region, steer, confirm_read
from missionbench import catalog
from relative import DONE


def replay(episodes, folder):
    meta = json.loads((folder / "trial.json").read_text())
    if (
        meta["protocol"] not in ("read-v3", "read-v4")
        or not (folder / "result.json").is_file()
    ):
        raise ValueError("expected a completed reading trial")
    brief = episodes[meta["episode"]].brief
    history = []
    for p in sorted(folder.glob("choice-*.json")):
        i = int(p.stem.split("-")[-1])
        a = json.loads(p.read_text())["actor"]
        check = a.get("verification") or {}
        observation = a["observation"]
        if check.get("verdict") == "complete":
            action, answer = DONE, check["answer"]
        else:
            action = steer(
                brief, region(observation), history, observation["kind"] == "detail"
            )
            answer = ""
        proposed = confirm_read(
            brief,
            dict(observation=observation, action=action, answer=answer),
            history,
            (folder / f"eye-{i:02d}.jpg").read_bytes(),
        )
        if proposed["action"] != a["action"] or proposed["answer"] != a["answer"]:
            return dict(
                run=folder.name,
                same_prefix=len(history),
                first_difference=i,
                recorded=a["action"],
                proposed=proposed["action"],
                agreement=proposed.get("agreement"),
            )
        history.append(proposed)
    return dict(run=folder.name, same_prefix=len(history), first_difference=None)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("archive", type=Path)
    p.add_argument("folders", nargs="+", type=Path)
    args = p.parse_args()
    episodes = {e.code: e for e in catalog(args.archive)}
    print(json.dumps([replay(episodes, f) for f in args.folders], indent=2))

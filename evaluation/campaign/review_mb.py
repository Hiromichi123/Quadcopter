"""Bundle local diagnostic trials. Includes failed initializations and the ungraded final frame."""

import argparse
import base64
import hashlib
import json
from pathlib import Path
import statistics

from missionbench import catalog


def read(path):
    return json.loads(path.read_text()) if path.exists() else None


def collect(folder, episodes):
    trial = read(folder / "trial.json")
    result = read(folder / "result.json")
    if not result:
        raise ValueError(f"trial not complete: {folder}")
    if (
        result["episode"] != trial["episode"]
        or result.get("official_score") is not None
    ):
        raise ValueError("unexpected trial metadata")
    episode = episodes[trial["episode"]]
    states = []
    for path in sorted(folder.glob("state-*.json")):
        k = path.stem.split("-")[-1]
        photo = folder / f"eye-{k}.jpg"
        raw = photo.read_bytes()
        states.append(
            dict(
                index=int(k),
                sha256=hashlib.sha256(raw).hexdigest(),
                decision=read(folder / f"choice-{k}.json"),
                motion=read(folder / f"move-{k}.json"),
                image=base64.b64encode(raw).decode("ascii"),
            )
        )
    elapsed = [step["decision"]["wall_sec"] for step in states if step["decision"]]
    moves = [step["motion"] for step in states if step["motion"]]
    return dict(
        id=folder.name,
        scene=episode.environment,
        instruction=episode.brief.instruction,
        trial=trial,
        init=read(folder / "init.json"),
        frames=states,
        reason=result["reason"],
        median_wall_sec=round(statistics.median(elapsed), 3) if elapsed else None,
        decision_sec=round(sum(elapsed), 3),
        movements=len(moves),
        distance_m=round(sum(t["translation_m"] for t in moves), 3),
        error=result.get("detail", ""),
        official_score=None,
    )


def export(output, archive, folders, audits=None):
    episodes = {
        e.code: e for split in ("test", "unit") for e in catalog(archive, split)
    }
    runs = [collect(f, episodes) for f in folders]
    if len(set(r["id"] for r in runs)) != len(runs):
        raise ValueError("duplicate trial")
    if audits is not None:
        for row, checks in zip(runs, audits, strict=True):
            if (row["id"], row["trial"]["episode"], row["reason"]) != (
                checks["run"],
                checks["episode"],
                checks["reason"],
            ):
                raise ValueError("different recordings in audit")
            row["audit"] = checks
    template = Path(__file__).with_suffix(".html").read_text()
    output.write_text(
        template.replace(
            "/*RUNS*/[]",
            json.dumps(runs, separators=(",", ":"), allow_nan=False).replace(
                "<", "\\u003c"
            ),
        )
    )
    for row in runs:
        for frame in row["frames"]:
            del frame["image"]
    output.with_suffix(".json").write_text(
        json.dumps(runs, ensure_ascii=False, indent=2, allow_nan=False)
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("archive", type=Path)
    p.add_argument("folders", nargs="+", type=Path)
    p.add_argument("--audit", type=Path)
    args = p.parse_args()
    export(
        args.output,
        args.archive,
        args.folders,
        json.loads(args.audit.read_text()) if args.audit else None,
    )

"""Build an offline flight review, using logged samples with no interpolated positions."""

import argparse
import base64
import json
from pathlib import Path

from audit import grade, read


def recording(folder):
    task = read(folder / "request.json")
    result = read(folder / "result.json")
    rows = [
        json.loads(row) for row in (folder / "states.jsonl").read_text().splitlines()
    ]
    if not rows:
        raise ValueError(f"No flight samples in {folder}")
    verdict = grade(folder)
    saved = []
    phases = []
    t0 = rows[0]["t"]
    last = None
    for r in rows:
        t = round(r["t"] - t0, 3)
        key = r["phase"], r["slot"], r["beam"], r["led"]
        if last != key or t - saved[-1][0] >= 0.12 or r is rows[-1]:
            p = r.get("deck")
            deck = (
                None
                if not p
                else [round(p[k], 3) for k in ("x", "y", "yaw", "elapsed", "d")]
                + [p["parcel"]]
            )
            saved.append(
                [t, *[round(v, 4) for v in r["xyz"]], round(r["rpy"][2], 4), *key, deck]
            )
        if last is None or last[0] != key[0]:
            phases.append([t, key[0]])
        last = key
    events = []
    injected = False
    timeline = folder / "runtime.jsonl"
    if timeline.exists():
        for e in map(json.loads, timeline.read_text().splitlines()):
            injected |= e["kind"] == "mute" or bool(e.get("fault"))
            if e["kind"] != "frame":
                events.append(dict(at=round(e["t"] - t0, 3), **e))
    frames = {}
    for info in verdict.get("detail", {}).get("observations", []):
        key = info["slot"]
        raw = sorted(folder.glob(key + "-*.png"))[-1].read_bytes()
        frames[key] = [info["code"], base64.b64encode(raw).decode()]
    return dict(
        id=folder.name,
        title=task["goal"],
        goal=task["objective"],
        samples=saved,
        runtime=result.get("runtime"),
        events=events,
        injected=injected,
        expected=len(task.get("binding", {}).get("slots", [])) or len(frames),
        tools=read(folder / "plan.json")["tools"],
        frames=frames,
        stages=phases,
        result=result["results"],
        verdict=verdict,
    )


def export(path, folders):
    data = [
        dict(label=title, **recording(Path(directory))) for title, directory in folders
    ]
    template = Path(__file__).with_name("replay.html").read_text()
    path.write_text(
        template.replace(
            "/*DATA*/[]",
            json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace(
                "<", "\\u003c"
            ),
        )
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("folders", nargs="+", help="label=/artifacts/flight/<run>")
    args = parser.parse_args()
    export(args.output, [entry.split("=", 1) for entry in args.folders])

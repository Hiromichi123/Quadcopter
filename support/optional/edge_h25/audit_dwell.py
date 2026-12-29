"""Replay only the receipt clock on recorded local trajectories, without rescoring."""

import argparse
import json
import math
from pathlib import Path

from scheduling import Aim, Settings


def replay(folder, cfg):
    previous = None
    active = None
    results = []
    with (folder / "ground.jsonl").open() as log:
        for row in map(json.loads, log):
            tag = row.get("target_id")
            if tag:
                if (
                    previous is None
                    or row["seq"] != previous["seq"] + 1
                    or row["phase"] != "aim"
                ):
                    raise ValueError("missing preceding control sample")
                if active is None:
                    active = tag
                    since = previous["lio"]["t"]
                    check = Aim(cfg)
                    predicted = None
                    reference = row["target"][:2]
                nav = row["lio"]
                if (
                    active != tag
                    or nav["source"] != "point_lio"
                    or reference != row["target"][:2]
                ):
                    raise ValueError("mixed target or sensor")
                if predicted is None:
                    if "pose_gap" in row:
                        check.stable = None
                    delta = [x - y for x, y in zip(reference, nav["xyz"][:2])]
                    state, _ = check.step(
                        nav["t"] - since,
                        delta,
                        math.hypot(*nav["vel"][:2]),
                        allow_trim=False,
                    )
                    if state in ("expired", "settled"):
                        predicted = (state, row["seq"], nav["t"])
                if "indication" in row:
                    outcome, seq, t = predicted or ("not_seen", None, None)
                    results.append(
                        dict(
                            id=tag,
                            cell=row["label"],
                            recorded=row["indication"],
                            recorded_seq=row["seq"],
                            replayed=outcome,
                            replayed_seq=seq,
                            earlier_ms=round((nav["t"] - t) * 1000, 3)
                            if t is not None
                            else None,
                        )
                    )
                    active = None
            elif active is not None:
                raise ValueError("non-contiguous receipt")
            previous = row
    if (
        active is not None
        or not results
        or len(set(v["id"] for v in results)) != len(results)
    ):
        raise ValueError("missing or duplicate receipt")
    return dict(run=folder.name, receipts=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    cfg = Settings(
        **json.loads(Path(__file__).with_name("scheduling.json").read_text())
    )
    print(
        json.dumps(
            [replay(p, cfg) for p in parser.parse_args().runs],
            indent=2,
            allow_nan=False,
        )
    )

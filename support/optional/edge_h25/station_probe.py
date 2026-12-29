"""Controlled host-only replay of recorded H25 station data against a stub velocity sink."""

import argparse
import hashlib
import json
from pathlib import Path
import time

from audit_station import load_rows, window
from lio_recovery import tick_delay
from station import draw
from station_io import StationWriter, apply_velocity


class Stub:
    def __init__(self):
        self.calls = 0

    def velocity(self, *values):
        self.calls += 1

    def brake(self):
        raise AssertionError("unexpected stub assignment overrun")


def make_fixture(run):
    rows = load_rows(run / "ground.jsonl")
    cells = [r for r in rows if "cell" in r]
    if len({r["cell"] for r in cells}) != 60:
        raise ValueError("need all 60 free cells")
    first = cells[-1]["seq"]
    recorded = [r for r in rows if first < r.get("seq", -1) <= first + 45]
    if len(recorded) != 45 or any("cell" in r for r in recorded):
        raise ValueError("need 45 following ticks without further cell updates")
    fields = ("seq", "cell", "objects", "phase", "t", "lio")
    return dict(
        run=run.name,
        plan=json.loads((run / "route.json").read_text()),
        blocked=json.loads((run / "host/field.json").read_text())["blocked"],
        rows=[{k: r[k] for k in fields if k in r} for r in cells + recorded],
    )


def probe(fixture, out):
    out.mkdir()
    synced, async_dir = out / "inline", out / "writer"
    synced.mkdir()
    async_dir.mkdir()
    plan = fixture["plan"]
    blocked = fixture["blocked"]
    rows = fixture["rows"]
    cells = {r["cell"]: r["objects"] for r in rows if "cell" in r}
    track = [r["lio"]["xyz"][:2] for r in rows[:60]]
    if len(rows) != 105 or len(cells) != 60:
        raise ValueError("unexpected fixture")
    stub = Stub()
    velocity = (0.0, 0.0, 0.0, 0.0)
    # Previous order, only the bottleneck. A reply is available before drawing.
    sample = time.monotonic()
    reply = time.monotonic()
    time.sleep(1.10)
    draw(synced, plan, blocked, cells, track)
    try:
        apply_velocity(stub, velocity, sample, reply)
    except TimeoutError as exc:
        refusal = str(exc)
    else:
        raise AssertionError("late command accepted")
    baseline = dict(
        assigned=stub.calls,
        reason=refusal,
        elapsed_ms=round(1000 * (time.monotonic() - sample), 3),
    )
    # Same immutable data at the first redraw. Replay the next 45 ticks at
    # 25 Hz; all deadlines use the actual host monotonic clock.
    commands = []
    writer = StationWriter(async_dir, draw, slow=True)
    writer.start(plan, blocked)
    previous = None
    try:
        for row in rows[:59]:
            writer.record(row)
        for i, row in enumerate(rows[59:]):
            if previous is not None:
                time.sleep(tick_delay(previous, previous, time.monotonic()))
            writer.check()
            previous = time.monotonic()
            stamps = apply_velocity(stub, velocity, previous, time.monotonic())
            cmd = dict(row, **stamps)
            commands.append(cmd)
            writer.record(cmd, refresh=i == 0)
    finally:
        writer.close()
    trace = load_rows(async_dir / "station.jsonl")
    stalls = [b for b in trace if "pause_ns" in b]
    if len(stalls) != 1:
        raise ValueError("expected exactly one station stall")
    blocked_at = stalls[0]
    metrics = window(commands, blocked_at["pause_ns"], blocked_at["resume_ns"])
    digests = {}
    for filename in ("grid.png", "counts.json"):
        data = (synced / filename).read_bytes()
        if data != (async_dir / filename).read_bytes():
            raise ValueError("different rendered products")
        digests[filename] = hashlib.sha256(data).hexdigest()
    if load_rows(async_dir / "ground.jsonl") != rows[:59] + commands:
        raise ValueError("lost journal data")
    return dict(
        source=fixture["run"],
        last_cell_seq=rows[59]["seq"],
        inline=baseline,
        background=dict(
            assigned=stub.calls,
            rows=len(rows),
            max_batch=max(r["batch"] for r in trace),
            **metrics,
        ),
        matched=digests,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("input", type=Path, help="archived SITL run or fixture JSON")
    p.add_argument("output", type=Path, help="new directory")
    args = p.parse_args()
    fixture = (
        make_fixture(args.input)
        if args.input.is_dir()
        else json.loads(args.input.read_text())
    )
    result = probe(fixture, args.output)
    (args.output / "fixture.json").write_text(json.dumps(fixture, allow_nan=False))
    (args.output / "result.json").write_text(
        json.dumps(result, allow_nan=False, indent=2)
    )
    print(json.dumps(result, indent=2))

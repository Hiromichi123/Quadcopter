"""Audit private SITL station output with host monotonic timestamps only."""

import argparse
from collections import Counter
import json
from pathlib import Path

from audit_timing import summary_ms


def load_rows(path):
    with path.open() as f:
        return [json.loads(line) for line in f]


def window(commands, start, finish):
    """Include the two gaps straddling the artificial stall, not just its interior."""
    left = [i for i, v in enumerate(commands) if v["setpoint_ns"] < start]
    right = [i for i, v in enumerate(commands) if v["setpoint_ns"] > finish]
    if not left or not right or finish <= start:
        raise ValueError("no control samples bracketing station pause")
    span = commands[left[-1] : right[0] + 1]
    if any(b["seq"] != a["seq"] + 1 for a, b in zip(span, span[1:])):
        raise ValueError("gap in control sequence")
    ticks = [
        (b["setpoint_ns"] - a["setpoint_ns"]) / 1e6 for a, b in zip(span, span[1:])
    ]
    if min(ticks) <= 0:
        raise ValueError("setpoint time reversal")
    during = span[1:-1]
    late = max((v["setpoint_ns"] - v["sample_ns"]) / 1e6 for v in span)
    reset = any("pose_gap" in v for v in span[1:])
    return dict(
        duration_ms=round((finish - start) / 1e6, 4),
        first_bracket=span[0]["seq"],
        last_bracket=span[-1]["seq"],
        inside=len(during),
        setpoint_spacing_ms=summary_ms(ticks),
        max_assignment_age_ms=round(late, 4),
        reset=reset,
        continuous=bool(during and max(ticks) <= 200 and late <= 200 and not reset),
        within_two_ticks=bool(
            during and max(ticks) <= 80 and late <= 200 and not reset
        ),
    )


def audit(folder):
    meta = json.loads((folder / "experiment.json").read_text())
    status = json.loads((folder / "edge-result.json").read_text())["status"]
    rows = load_rows(folder / "ground.jsonl")
    batches = load_rows(folder / "station.jsonl")
    if not batches or not rows:
        raise ValueError("empty station evidence")
    controls = [r for r in rows if r["phase"] != "auto_land"]
    if controls != rows[: len(controls)] or not controls:
        raise ValueError("invalid landing order")
    velocities = []
    for i, r in enumerate(controls):
        sample, reply = r["sample_ns"], r["reply_ns"]
        if (
            r["seq"] != i
            or not 0 < sample <= reply
            or (
                i
                and sample
                <= controls[i - 1].get("setpoint_ns", controls[i - 1]["reply_ns"])
            )
        ):
            raise ValueError("invalid control order")
        if abs((reply - sample) / 1e6 - r["exchange_ms"] - r["prepare_ms"]) > 0.0011:
            raise ValueError("inconsistent reply time")
        if (
            i
            and abs(
                (sample - controls[i - 1]["sample_ns"]) / 1e6 - r["control_interval_ms"]
            )
            > 0.001
        ):
            raise ValueError("inconsistent control interval")
        if r["command"] == "velocity":
            if not reply <= r["setpoint_ns"] <= sample + 200_000_000:
                raise ValueError("expired or premature setpoint")
            velocities.append(r)
        elif r["command"] != "land" or i != len(controls) - 1 or "setpoint_ns" in r:
            raise ValueError("invalid landing command")
    if not velocities:
        raise ValueError("missing velocity evidence")
    total = last_ns = redraws = paints = 0
    cells = {}
    holds = []
    for b in batches:
        pending = rows[total : b["rows"]]
        if not pending or len(pending) != b["batch"] or total + b["batch"] != b["rows"]:
            raise ValueError("incomplete station journal")
        total = b["rows"]
        if not (
            0 < b["queued_ns"] <= b["start_ns"] <= b["journal_ns"] <= b["finish_ns"]
            and last_ns <= b["start_ns"]
            and "error" not in b
        ):
            raise ValueError("invalid station timing or writer error")
        last_ns = b["finish_ns"]
        first = pending[0]
        if first.get("setpoint_ns", first.get("reply_ns", 0)) > b["queued_ns"]:
            raise ValueError("journal predates setpoint")
        requests = 0
        for v in pending:
            if "cell" in v:
                cells[v["cell"]] = v["objects"]
            if v["phase"] == "auto_land":
                requests += int(v["landed"] and abs(v["xyz"][2]) < 0.06)
            else:
                requests += int(
                    "cell" in v or v["seq"] % 50 == 0 or v["command"] == "land"
                )
        if (
            requests != b["requests"]
            or len(cells) != b["cells"]
            or b["seq"] != pending[-1].get("seq")
        ):
            raise ValueError("station snapshot mismatch")
        paints += int(requests > 0)
        redraws += requests
        if "pause_ns" in b or "resume_ns" in b:
            if not (
                b["journal_ns"] <= b["pause_ns"] < b["resume_ns"] <= b["finish_ns"]
                and b["resume_ns"] - b["pause_ns"] >= 1_100_000_000
                and requests
                and len(cells) == 60
            ):
                raise ValueError("inconsistent controlled station delay")
            holds.append(window(velocities, b["pause_ns"], b["resume_ns"]))
    if len(rows) != total:
        raise ValueError("unaccounted journal tail")
    if len(holds) != int(meta["slow_station"]):
        raise ValueError("wrong number of station pauses")
    if holds and (
        meta["lio_test"] != "guard" or meta["drop_first"] or meta["mode"] != "first"
    ):
        raise ValueError("conflicting station experiment")
    counts = json.loads((folder / "counts.json").read_text())
    totals = Counter(o["name"] for objects in cells.values() for o in objects)
    if counts["cells"] != cells or counts["totals"] != totals:
        raise ValueError("terminal counts do not match journal")
    disarmed = bool(
        rows[-1]["phase"] == "auto_land"
        and rows[-1]["landed"]
        and not rows[-1]["armed"]
    )
    terminal_paint = bool(batches[-1]["final"] and batches[-1]["requests"] > 0)
    if status == "succeeded" and not (
        disarmed
        and terminal_paint
        and controls[-1]["command"] == "land"
        and len(cells) == 60
        and cells == json.loads((folder / "edge-cells.json").read_text())
    ):
        raise ValueError("missing terminal station or landing evidence")
    return dict(
        run=folder.name,
        status=status,
        disarmed=disarmed,
        terminal_paint=terminal_paint,
        observations=total,
        velocity_assignments=len(velocities),
        cells=len(cells),
        objects=sum(totals.values()),
        redraw_requests=redraws,
        paints=paints,
        merged=redraws - paints,
        largest_batch=max(b["batch"] for b in batches),
        queue_delay_ms=summary_ms(
            (b["start_ns"] - b["queued_ns"]) / 1e6 for b in batches
        ),
        rendering_ms=summary_ms(
            (b["finish_ns"] - b["journal_ns"]) / 1e6 for b in batches if b["requests"]
        ),
        setpoint_age_ms=summary_ms(
            (v["setpoint_ns"] - v["sample_ns"]) / 1e6 for v in velocities
        ),
        after_reply_ms=summary_ms(
            (v["setpoint_ns"] - v["reply_ns"]) / 1e6 for v in velocities
        ),
        setpoint_spacing_ms=summary_ms(
            (b["setpoint_ns"] - a["setpoint_ns"]) / 1e6
            for a, b in zip(velocities, velocities[1:])
        ),
        pauses=holds,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    print(
        json.dumps(
            [audit(folder) for folder in parser.parse_args().runs],
            allow_nan=False,
            indent=2,
        )
    )

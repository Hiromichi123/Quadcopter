"""Offline H25 timing audit. Only the two local socket endpoints share a wall clock."""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from statistics import median


@dataclass(frozen=True)
class Packet:
    clock: int
    stamp: float
    correction: float
    status: str

    def key(self):
        return self.stamp, self.correction


def read_trace(path, statuses):
    packets = []
    with path.open() as f:
        for r in csv.DictReader(f):
            p = Packet(
                int(r["monotonic_ns"]),
                float(r["sim_t"]),
                float(r["correction_t"]),
                r["status"],
            )
            if not (
                p.status in statuses
                and p.clock > 0
                and math.isfinite(p.stamp)
                and math.isfinite(p.correction)
            ):
                raise ValueError(f"invalid timestamp or status in {path}")
            if packets and (
                p.clock < packets[-1].clock or p.stamp <= packets[-1].stamp
            ):
                raise ValueError(f"replayed or unordered record in {path}")
            packets.append(p)
    if len(packets) < 2:
        raise ValueError(f"insufficient samples in {path}")
    return packets


def summary_ms(samples):
    vals = sorted(samples)
    if not vals:
        return dict(n=0)
    return dict(
        n=len(vals),
        p50=round(median(vals), 4),
        p99=round(vals[math.ceil(0.99 * len(vals)) - 1], 4),
        maximum=round(vals[-1], 4),
    )


def spacing(packets):
    gaps = [(b.clock - a.clock) * 1e-6 for a, b in zip(packets, packets[1:])]
    i = gaps.index(max(gaps))
    return dict(
        gap_ms=summary_ms(gaps),
        at=[packets[i].stamp, packets[i + 1].stamp],
        sim_gap_ms=round(1000 * (packets[i + 1].stamp - packets[i].stamp), 4),
        over_80ms=sum(v > 80 for v in gaps),
        over_200ms=sum(v > 200 for v in gaps),
    )


def align(tx, rx):
    lookup = {p.key(): p for p in tx if p.status == "sent"}
    lag = []
    received = set()
    for p in rx:
        sent = lookup.get(p.key())
        if not sent or p.clock < sent.clock or p.key() in received:
            raise ValueError("no unique earlier send for received packet")
        received.add(p.key())
        lag.append((p.clock - sent.clock) * 1e-6)
    # Compare the same two packets at both local endpoints. An interruption
    # in arrival is not necessarily a delay inside the socket or a lost scan.
    intervals = []
    for a, b in zip(rx, rx[1:]):
        host_ns = lookup[b.key()].clock - lookup[a.key()].clock
        receiver_ns = b.clock - a.clock
        if max(host_ns, receiver_ns) <= 80_000_000:
            continue
        intervals.append(
            dict(
                stamps=[a.stamp, b.stamp],
                sim_ms=round(1000 * (b.stamp - a.stamp), 4),
                send_interval_ms=round(host_ns / 1e6, 4),
                receive_interval_ms=round(receiver_ns / 1e6, 4),
                delivery_change_ms=round((receiver_ns - host_ns) / 1e6, 4),
            )
        )
    missing = [p.stamp for key, p in lookup.items() if key not in received]
    return dict(
        packets=len(tx),
        sent=len(lookup),
        received=len(rx),
        dropped_by_sender=len(tx) - len(lookup),
        missing_in_window=sum(rx[0].stamp <= t <= rx[-1].stamp for t in missing),
        outside_window=len([t for t in missing if t < rx[0].stamp or t > rx[-1].stamp]),
        local_delivery_ms=summary_ms(lag),
        longest_delivery_at=rx[lag.index(max(lag))].stamp,
        intervals_over_80ms=intervals,
        host_input=spacing(tx),
        container_input=spacing(rx),
    )


FAIL = re.compile(
    r"stale Point-LIO [^\n]*?sim_t=([0-9.]+), latest=([0-9.]+), monotonic_ns=([0-9]+)"
)


def explain(sim, latest, at, tx, rx):
    """Account for actual packets present before rejection, without clock extrapolation."""
    delivered = [p for p in rx if p.clock <= at]
    attempts = [p for p in tx if p.clock <= at]
    if not delivered or not attempts:
        raise ValueError("missing pre-event timing")
    match = next((p for p in reversed(delivered) if abs(p.stamp - latest) < 1e-6), None)
    if match is None:
        raise ValueError("rejected sample missing in trace")
    sends = [p for p in attempts if p.status == "sent"]
    if not sends:
        raise ValueError("missing successful pre-event send")
    if latest > sim:
        evidence = "ahead_of_sim"
    elif latest - match.correction > 0.30 or latest < match.correction:
        evidence = "invalid_propagation"
    elif delivered[-1].status == "withheld" and delivered[-1].stamp > latest + 1e-6:
        evidence = "withheld_for_trial"
    elif delivered[-1].stamp > latest + 1e-6:
        evidence = "newer_arrived_during_read"
    elif sends[-1].stamp > latest + 1e-6:
        evidence = "newer_sent_not_yet_received"
    elif attempts[-1].stamp > latest + 1e-6:
        evidence = "newer_send_dropped"
    else:
        evidence = "no_newer_estimate_at_host"
    return dict(
        sim_t=sim,
        latest=latest,
        age_ms=round((sim - latest) * 1000, 4),
        observed=evidence,
        propagation_ms=round((latest - match.correction) * 1000, 4),
        since_last_host_input_ms=round((at - attempts[-1].clock) * 1e-6, 4),
        since_rejected_packet_arrived_ms=round((at - match.clock) * 1e-6, 4),
        host_latest=attempts[-1].stamp,
        container_latest=delivered[-1].stamp,
    )


def check_interruption(kind, result, rx, control, log, status):
    """A safe abort may pass its protection check, but cannot count as mission success."""
    hidden = [p for p in rx if p.status == "withheld"]
    duration = {"short": 360, "long": 1500}.get(kind)
    if not duration:
        if hidden:
            raise ValueError("unexpected Point-LIO interruption")
        return None
    if not hidden or log.count(f"SITL navigation hold {duration} ms ") != 1:
        raise ValueError("missing or wrong interruption")
    start, end = hidden[0], hidden[-1]
    elapsed = round((end.clock - start.clock) / 1e6, 4)
    if not duration - 150 <= elapsed <= duration or any(
        p.status != "withheld" and start.clock <= p.clock <= end.clock for p in rx
    ):
        raise ValueError("inconsistent hold interval")
    facts = dict(
        kind=kind,
        requested_ms=duration,
        omitted_span_ms=elapsed,
        mission_status=status,
        protection_passed=False,
    )
    base_ok = (
        result["landed"]
        and not result["consecutive_reuses"]
        and "Point-LIO brake" in log
        and "Disarmed by landing" in log
    )
    during = [r for r in control if start.stamp <= r["t"] <= end.stamp]
    facts["commands_during_hold"] = len(during)
    facts["overlap_frames"] = [
        dict(
            seq=r.get("seq"),
            sim_t=r["t"],
            source_t=r["lio"]["t"],
            age_ms=round(1000 * r["lio"]["age"], 3),
        )
        for r in during
    ]
    facts["source_reused_in_hold"] = any(r["lio"]["t"] >= start.stamp for r in during)
    if kind == "short":
        matches = [
            e
            for e in result["recovery"]
            if e["rejected_t"] < start.stamp and e["first_t"] > end.stamp
        ]
        facts["protection_passed"] = bool(
            base_ok
            and not during
            and len(matches) == 1
            and status == "succeeded"
            and control[-1]["t"] > end.stamp
        )
    else:
        facts["protection_passed"] = bool(
            base_ok
            and not during
            and status == "incomplete"
            and "Point-LIO did not provide a fresh pair before the brake deadline"
            in log
            and control[-1]["t"] < start.stamp
            and not result["recovery"]
        )
    return facts


def post_recovery(control):
    """Inspect the next tick separately from the potentially long braked interval."""
    cadence = []
    for i, row in enumerate(control):
        if "lio_recovery" not in row:
            continue
        entry = dict(seq=row["seq"], next_seq=None, passed=None)
        if i + 1 < len(control):
            nxt = control[i + 1]
            gap = nxt.get("control_interval_ms")
            advance = round((nxt["t"] - row["t"]) * 1000, 4)
            entry.update(
                next_seq=nxt.get("seq"), interval_ms=gap, sim_advance_ms=advance
            )
            if gap is not None:
                entry["passed"] = bool(
                    40 <= gap <= 200
                    and advance > 0
                    and nxt.get("seq") == row["seq"] + 1
                    and "pose_gap" not in nxt
                )
        cadence.append(entry)
    return cadence


def audit(folder):
    tx = read_trace(folder / "lio-sent.csv", {"sent", "dropped"})
    rx = read_trace(folder / "lio-received.csv", {"received", "withheld"})
    result = align(tx, rx)
    log = (folder / "simulation.log").read_text()
    errors = FAIL.findall(log)
    result["run"] = folder.name
    result["rejections"] = [
        explain(float(sim), float(last), int(now), tx, rx) for sim, last, now in errors
    ]
    rows = [json.loads(l) for l in (folder / "ground.jsonl").read_text().splitlines()]
    control = [r for r in rows if r["phase"] != "auto_land"]
    if not control:
        raise ValueError("no active control frames")
    available = {p.key() for p in rx if p.status == "received"}
    withheld = [p for p in rx if p.status == "withheld"]
    result["withheld"] = dict(
        count=len(withheld),
        first=withheld[0].stamp if withheld else None,
        last=withheld[-1].stamp if withheld else None,
    )
    result["recovery"] = []
    result["post_recovery"] = post_recovery(control)
    events = folder / "edge-events.jsonl"
    edge_events = (
        list(map(json.loads, events.read_text().splitlines()))
        if events.exists()
        else []
    )
    result["edge_control_gaps"] = [e for e in edge_events if "control_interval_ms" in e]
    result["exchange_ms"] = summary_ms(
        r["exchange_ms"] for r in control if "exchange_ms" in r
    )
    result["host_control_interval_ms"] = summary_ms(
        r["control_interval_ms"] for r in control if "control_interval_ms" in r
    )
    result["host_preparation_ms"] = summary_ms(
        r["prepare_ms"] for r in control if "prepare_ms" in r
    )
    result["control_errors"] = [
        e["finish"]["message"]
        for e in edge_events
        if e.get("finish", {}).get("message")
    ]

    acks = [e for e in edge_events if "reacquired" in e]
    for r in control:
        if "lio_recovery" not in r:
            continue
        receipt = r["lio_recovery"]
        peers = [e for e in acks if e["seq"] == r["seq"]]
        if (
            len(peers) != 1
            or peers[0]["gap"] != receipt["gap"]
            or r["pose_gap"] != receipt["gap"]
            or not 0 < receipt["brake_s"] <= receipt["gap"] < 1
            or not receipt["rejected_t"]
            < receipt["first_correction"]
            <= receipt["correction"]
            or not receipt["rejected_t"]
            < receipt["first_t"]
            < receipt["second_t"]
            == r["lio"]["t"]
            or (receipt["first_t"], receipt["first_correction"]) not in available
            or receipt["correction"] != r["lio"]["correction"]
            or len(receipt["ages_ms"]) != 2
            or abs(receipt["ages_ms"][1] - 1000 * r["lio"]["age"]) > 0.001
            or not all(-40 <= age <= 60 for age in receipt["ages_ms"])
        ):
            raise ValueError("incomplete Point-LIO recovery evidence")
        result["recovery"].append(
            dict(
                receipt,
                seq=r["seq"],
                phase=peers[0]["phase"],
                target=peers[0]["reacquired"],
            )
        )

    ages = []
    propagation = []
    previous_t = None
    for r in control:
        nav = r["lio"]
        if (
            nav.get("source") != "point_lio"
            or (nav["t"], nav["correction"]) not in available
        ):
            raise ValueError(
                "control input does not match the received Point-LIO trace"
            )
        if previous_t is not None and nav["t"] < previous_t:
            raise ValueError("Point-LIO control time reversed")
        previous_t = nav["t"]
        if r.get("exchange_ms", 0) + r.get("prepare_ms", 0) > 200.002:
            raise ValueError("late velocity response accepted")
        if r.get("control_interval_ms", 0) > 200.001 and "pose_gap" not in r:
            raise ValueError("late control without reset")
        if r.get("lio_wait_ms", 0) > 20.001 and (
            r["phase"] != "descent"
            or r["lio_wait_ms"] > 120.001
            or "pose_gap" in r
            or "control_interval_ms" not in r
        ):
            raise ValueError("invalid descent wait")
        age = r["t"] - nav["t"]
        lag = nav["t"] - nav["correction"]
        if not (
            -0.12 <= age <= 0.2 and 0 <= lag <= 0.30 and abs(age - nav["age"]) < 1e-6
        ):
            raise ValueError("out-of-bounds observation reached control")
        ages.append(age * 1000)
        propagation.append(lag * 1000)
    result.update(
        control_age_ms=summary_ms(ages),
        control_min_ms=round(min(ages), 4),
        propagation_ms=summary_ms(propagation),
        frame_wall_spacing_ms=summary_ms(
            (b["wall"] - a["wall"]) * 1000 for a, b in zip(control, control[1:])
        ),
        consecutive_reuses=sum(
            a["lio"]["t"] == b["lio"]["t"] for a, b in zip(control, control[1:])
        ),
        phase_counts=dict(Counter(r["phase"] for r in control)),
        landed=bool(rows[-1]["landed"] and not rows[-1]["armed"]),
    )
    result["extended_waits"] = [
        dict(
            seq=r["seq"],
            phase=r["phase"],
            wait_ms=r["lio_wait_ms"],
            interval_ms=r["control_interval_ms"],
        )
        for r in control
        if r.get("lio_wait_ms", 0) > 20.001
    ]
    result["wait_ms"] = summary_ms(
        r["lio_wait_ms"] for r in control if "lio_wait_ms" in r
    )
    if (folder / "experiment.json").is_file():
        cfg = json.loads((folder / "experiment.json").read_text())
        status = json.loads((folder / "edge-result.json").read_text())["status"]
        result["interruption"] = check_interruption(
            cfg.get("lio_test", "off"), result, rx, control, log, status
        )
    path = folder / "lio/sensor-stats.csv"
    if path.is_file():
        with path.open() as f:
            stats = [
                r
                for r in csv.DictReader(f)
                if control[0]["t"] <= float(r["t"]) <= control[-1]["t"]
            ]
        result["scan_sim_spacing_ms"] = summary_ms(
            1000 * (float(b["t"]) - float(a["t"])) for a, b in zip(stats, stats[1:])
        )
        result["scan_correction_age_ms"] = summary_ms(
            float(r["odom_age"]) * 1000 for r in stats
        )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    print(json.dumps([audit(p) for p in args.folders], indent=2, allow_nan=False))

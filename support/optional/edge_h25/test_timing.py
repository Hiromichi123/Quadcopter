"""Verify timing attribution without simulating a successful mission."""

import csv
import json

import pytest

from audit_timing import Packet, align, audit, explain, read_trace


def packet(ms, t, status="sent"):
    return Packet(int(ms * 1e6), t, t - 0.1, status)


def test_window_separates_local_queue_drop_and_shutdown():
    tx = [
        packet(10, 1.0),
        packet(30, 1.02),
        packet(50, 1.04, "dropped"),
        packet(70, 1.06),
        packet(90, 1.08),
        packet(110, 1.10),
    ]
    rx = [packet(31, 1.02, "received"), packet(100, 1.08, "received")]
    result = align(tx, rx)
    assert result["local_delivery_ms"]["maximum"] == 10
    assert result["missing_in_window"] == 1
    assert result["outside_window"] == 2
    assert result["dropped_by_sender"] == 1
    with pytest.raises(ValueError):
        align(tx, [packet(70, 1.04, "received")])
    with pytest.raises(ValueError):
        align(tx, [packet(29, 1.02, "received")])


@pytest.mark.parametrize(
    "status,received,case",
    [
        ("sent", False, "newer_sent_not_yet_received"),
        ("sent", True, "newer_arrived_during_read"),
        ("dropped", False, "newer_send_dropped"),
        (None, False, "no_newer_estimate_at_host"),
    ],
)
def test_rejection_never_uses_future_frames(status, received, case):
    tx = [packet(10, 1.0)]
    rx = [packet(11, 1.0, "received")]
    if status:
        tx.append(packet(210, 1.20, status))
    if received:
        rx.append(packet(211, 1.20, "received"))
    tx.append(packet(231, 1.22))
    rx.append(packet(232, 1.22, "received"))
    result = explain(1.215, 1.0, 225000000, tx, rx)
    assert result["observed"] == case
    assert result["age_ms"] == 215 and result["since_rejected_packet_arrived_ms"] == 214


def write_trace(path, rows):
    with path.open("w", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(["monotonic_ns", "sim_t", "correction_t", "status"])
        for p in rows:
            out.writerow([p.clock, p.stamp, p.correction, p.status])


def test_audit_rejects_stale_or_unmatched_control_frames(tmp_path):
    tx = [packet(100, 1.0), packet(120, 1.02)]
    rx = [packet(101, 1.0, "received"), packet(121, 1.02, "received")]
    write_trace(tmp_path / "lio-sent.csv", tx)
    write_trace(tmp_path / "lio-received.csv", rx)
    (tmp_path / "simulation.log").write_text(
        "RuntimeError: stale Point-LIO 0.205, propagation 0.100, sim_t=1.225000, latest=1.020000, monotonic_ns=325000000\n"
    )
    ground = tmp_path / "ground.jsonl"

    def record(t, stamp):
        ground.write_text(
            json.dumps(
                dict(
                    t=t,
                    phase="scan",
                    lio=dict(
                        t=stamp,
                        age=t - stamp,
                        correction=stamp - 0.1,
                        source="point_lio",
                    ),
                    armed=True,
                    landed=False,
                )
            )
            + "\n"
        )

    record(1.03, 1.02)
    result = audit(tmp_path)
    assert (
        not result["landed"]
        and result["rejections"][0]["observed"] == "no_newer_estimate_at_host"
    )
    record(1.221, 1.02)
    with pytest.raises(ValueError, match="out-of-bounds"):
        audit(tmp_path)
    record(1.061, 1.06)
    with pytest.raises(ValueError, match="does not match"):
        audit(tmp_path)


@pytest.mark.parametrize(
    "tail",
    [
        packet(9, 1.02),
        packet(20, 1.0),
        packet(20, float("nan")),
        packet(20, 1.02, "received"),
    ],
)
def test_invalid_clock_or_identity_is_not_silently_sorted(tmp_path, tail):
    path = tmp_path / "invalid.csv"
    write_trace(path, [packet(10, 1.0), tail])
    with pytest.raises(ValueError):
        read_trace(path, {"sent", "dropped"})


def test_withheld_packet_must_not_reach_control(tmp_path):
    tx = [packet(100, 1.0), packet(120, 1.02)]
    rx = [packet(101, 1.0, "received"), packet(121, 1.02, "withheld")]
    write_trace(tmp_path / "lio-sent.csv", tx)
    write_trace(tmp_path / "lio-received.csv", rx)
    (tmp_path / "simulation.log").write_text("")
    (tmp_path / "ground.jsonl").write_text(
        json.dumps(
            dict(
                t=1.03,
                phase="scan",
                lio=dict(t=1.02, age=0.01, correction=1.02 - 0.1, source="point_lio"),
                armed=True,
                landed=False,
            )
        )
        + "\n"
    )
    with pytest.raises(ValueError, match="does not match"):
        audit(tmp_path)


def test_protection_check_requires_landing_and_correct_cause():
    from audit_timing import check_interruption

    result = dict(landed=True, consecutive_reuses=0, recovery=[])
    log = "SITL navigation hold 1500 ms 41.00\nPoint-LIO brake\nDisarmed by landing\n"
    times = [packet(10, 41.02, "withheld"), packet(1490, 42.5, "withheld")]
    args = ["long", result, times, [dict(t=41.0)], log, "incomplete"]
    assert not check_interruption(*args)["protection_passed"]
    args[4] += "Point-LIO did not provide a fresh pair before the brake deadline"
    assert check_interruption(*args)["protection_passed"]
    args[-1] = "succeeded"
    assert not check_interruption(*args)["protection_passed"]
    args[-1] = "incomplete"
    result["landed"] = False
    assert not check_interruption(*args)["protection_passed"]


def test_recovery_requires_new_frames_after_hold():
    from audit_timing import check_interruption

    result = dict(
        landed=True,
        consecutive_reuses=0,
        recovery=[dict(rejected_t=41.0, first_t=41.39)],
    )
    log = "SITL navigation hold 360 ms 41.00\nPoint-LIO brake\nDisarmed by landing\n"
    times = [packet(10, 41.02, "withheld"), packet(350, 41.36, "withheld")]
    args = ["short", result, times, [dict(t=41.0), dict(t=41.44)], log, "succeeded"]
    assert check_interruption(*args)["protection_passed"]
    result["recovery"][0]["first_t"] = 41.25
    assert not check_interruption(*args)["protection_passed"]
    with pytest.raises(ValueError):
        check_interruption("off", *args[1:])


def test_recovery_requires_matching_agx_receipt_and_exposure_times(tmp_path):
    tx = [packet(100, 1.0), packet(120, 1.02), packet(400, 1.3), packet(440, 1.34)]
    rx = [
        packet(101, 1.0, "received"),
        packet(121, 1.02, "withheld"),
        packet(401, 1.3, "received"),
        packet(441, 1.34, "received"),
    ]
    write_trace(tmp_path / "lio-sent.csv", tx)
    write_trace(tmp_path / "lio-received.csv", rx)
    (tmp_path / "simulation.log").write_text("")
    ack = dict(seq=5, reacquired="A2B6", phase="scan", gap=0.34)
    receipt = dict(
        first_t=1.3,
        first_correction=1.3 - 0.1,
        second_t=1.34,
        correction=1.34 - 0.1,
        brake_s=0.28,
        gap=0.34,
        ages_ms=[2, 4],
        rejected_t=1.0,
    )

    def update():
        (tmp_path / "ground.jsonl").write_text(
            json.dumps(
                dict(
                    seq=5,
                    t=1.344,
                    phase="scan",
                    pose_gap=0.34,
                    lio_recovery=receipt,
                    lio=dict(
                        t=1.34, age=0.004, correction=1.34 - 0.1, source="point_lio"
                    ),
                    armed=True,
                    landed=False,
                )
            )
            + "\n"
        )

    update()
    with pytest.raises(ValueError, match="evidence"):
        audit(tmp_path)
    (tmp_path / "edge-events.jsonl").write_text(json.dumps(ack) + "\n")
    assert audit(tmp_path)["recovery"][0]["target"] == "A2B6"
    receipt.update(first_t=1.02, first_correction=1.02 - 0.1)
    update()
    with pytest.raises(ValueError, match="evidence"):
        audit(tmp_path)


def test_long_interval_compares_identical_endpoints_even_with_missing_packet():
    tx = [packet(100, 1), packet(220, 1.02), packet(240, 1.04), packet(260, 1.06)]
    rx = [
        packet(102, 1, "received"),
        packet(221, 1.02, "received"),
        packet(350, 1.06, "received"),
    ]
    result = align(tx, rx)
    first, second = result["intervals_over_80ms"]
    assert first["sim_ms"] == 20 and first["receive_interval_ms"] == 119
    assert first["send_interval_ms"] == 120 and first["delivery_change_ms"] == -1
    assert result["missing_in_window"] == 1
    assert second["stamps"] == [1.02, 1.06]
    assert second["send_interval_ms"] == 40 and second["delivery_change_ms"] == 89


def test_descent_wait_limits_are_rechecked_offline(tmp_path):
    write_trace(tmp_path / "lio-sent.csv", [packet(100, 1.0), packet(120, 1.02)])
    write_trace(
        tmp_path / "lio-received.csv",
        [packet(101, 1.0, "received"), packet(121, 1.02, "received")],
    )
    (tmp_path / "simulation.log").write_text("")
    row = dict(
        seq=1,
        t=1.03,
        lio=dict(t=1.02, age=0.01, correction=1.02 - 0.1, source="point_lio"),
        phase="descent",
        armed=True,
        landed=False,
        control_interval_ms=139.3,
        lio_wait_ms=99.3,
    )

    def check(**extra):
        (tmp_path / "ground.jsonl").write_text(json.dumps(dict(row, **extra)) + "\n")
        return audit(tmp_path)

    assert check()["extended_waits"][0]["wait_ms"] == 99.3
    for bad in [
        dict(control_interval_ms=201),
        dict(lio_wait_ms=121),
        dict(phase="scan"),
        dict(pose_gap=0.11),
    ]:
        with pytest.raises(ValueError):
            check(**bad)


def test_post_recovery_distinguishes_different_lio_from_new_physics_sample():
    from audit_timing import post_recovery

    first = dict(seq=842, t=47.248, lio_recovery={}, control_interval_ms=419.43)
    nxt = dict(seq=843, t=47.248, control_interval_ms=2.158)
    assert post_recovery([first])[0]["passed"] is None
    assert post_recovery([first, dict(seq=843, t=47.292)])[0]["passed"] is None
    for dt, advance in [(2.158, 0), (2.158, 0.01), (40.0, 0), (201, 0.04)]:
        n = dict(nxt, t=47.248 + advance, control_interval_ms=dt)
        assert post_recovery([first, n])[0]["passed"] is False
    n = dict(nxt, t=47.288, control_interval_ms=40.12)
    assert post_recovery([first, n])[0]["passed"] is True
    assert post_recovery([first, dict(n, seq=844)])[0]["passed"] is False

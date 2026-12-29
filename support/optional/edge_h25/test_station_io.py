"""No simulator, FC or board is accessed in these tests."""

import json
import threading

import pytest
from station_io import StationWriter, apply_velocity


def sample(seq):
    return dict(
        t=seq * 0.04,
        seq=seq,
        phase="scan",
        cell=f"A{seq}B2",
        objects=[dict(x=seq)],
        lio=dict(xyz=[seq, 2, 1]),
    )


def records(folder, name="ground"):
    return [
        json.loads(line) for line in (folder / f"{name}.jsonl").read_text().splitlines()
    ]


def test_slow_paint_retains_every_sample_and_latest_private_snapshot(tmp_path):
    started, release = threading.Event(), threading.Event()
    images = []

    def paint(folder, plan, blocked, cells, path):
        started.set()
        assert release.wait(2)
        images.append(
            (
                plan["points"][0],
                list(blocked),
                list(cells),
                cells["A1B2"][0]["x"],
                list(path),
            )
        )

    writer = StationWriter(tmp_path, paint)
    plan = {"points": [1, 2]}
    blocked = ["A0B0"]
    writer.start(plan, blocked)
    plan["points"][0] = 20
    blocked.clear()
    original = sample(1)
    writer.record(original, refresh=True)
    assert started.wait(2)
    original["objects"][0]["x"] = 99
    for i in range(2, 8):
        row = sample(i)
        writer.record(row, refresh=True)
        row["lio"]["xyz"][0] = 33
    writer.check()
    release.set()
    writer.close()
    writer.close()
    assert records(tmp_path) == [sample(i) for i in range(1, 8)]
    assert len(images) == 2
    assert images[-1] == (
        1,
        ["A0B0"],
        [f"A{i}B2" for i in range(1, 8)],
        1,
        [[i, 2] for i in range(1, 8)],
    )
    assert [r["requests"] for r in records(tmp_path, "station")] == [1, 6]
    with pytest.raises(RuntimeError):
        writer.record(sample(8))


def test_render_failure_does_not_discard_landing(tmp_path):
    def fail(*args):
        raise OSError("slow disk failed")

    writer = StationWriter(tmp_path, fail)
    writer.start({}, [])
    writer.record(sample(1), refresh=True)
    final = dict(phase="auto_land", landed=True, armed=False)
    writer.record(final, refresh=True)
    with pytest.raises(RuntimeError, match="output failed") as err:
        writer.close()
    assert isinstance(err.value.__cause__, OSError)
    assert records(tmp_path) == [sample(1), final]
    assert any("error" in s for s in records(tmp_path, "station"))


def test_avoid_overwriting_old_telemetry_before_takeoff(tmp_path):
    (tmp_path / "ground.jsonl").write_text("existing")
    writer = StationWriter(tmp_path, lambda *a: None)
    with pytest.raises(RuntimeError, match="output failed"):
        writer.start({}, [])
    with pytest.raises(RuntimeError):
        writer.close()
    assert (tmp_path / "ground.jsonl").read_text() == "existing"


def test_overload_rejects_control_but_leaves_space_for_landing(tmp_path):
    started, release = threading.Event(), threading.Event()

    def slow(*args):
        started.set()
        assert release.wait(2)

    writer = StationWriter(tmp_path, slow, limit=2)
    writer.start({}, [])
    writer.record(sample(1), refresh=True)
    assert started.wait(2)
    writer.record(sample(2))
    writer.record(sample(3))
    with pytest.raises(BufferError, match="backlog"):
        writer.check()
    writer.record(dict(phase="auto_land", armed=False, landed=True), refresh=True)
    release.set()
    writer.close()
    assert len(records(tmp_path)) == 4 and records(tmp_path)[-1]["landed"]


def test_join_is_bounded_on_stuck_output(tmp_path):
    started, release = threading.Event(), threading.Event()

    def slow(*args):
        started.set()
        release.wait(3)

    writer = StationWriter(tmp_path, slow)
    writer.start({}, [])
    writer.record(sample(1), refresh=True)
    assert started.wait(2)
    try:
        with pytest.raises(TimeoutError, match="did not finish"):
            writer.close(0.01)
    finally:
        release.set()
        writer.thread.join(1)
    assert not writer.thread.is_alive()


class Stub:
    def __init__(self):
        self.calls = []
        self.braked = False

    def velocity(self, *vel):
        self.calls.append(vel)

    def brake(self):
        self.braked = True


def test_setpoint_is_timed_after_reply_and_even_a_late_writer_is_rejected():
    vehicle = Stub()
    v = (0, 0, 0, 0)
    with pytest.raises(TimeoutError):
        apply_velocity(vehicle, v, 1.0, 1.01, clock=lambda: 2.1068)
    with pytest.raises(ValueError):
        apply_velocity(vehicle, v, 1.0, 0.99, clock=lambda: 1.02)
    assert not vehicle.calls
    stamps = apply_velocity(vehicle, v, 1.0, 1.01, clock=lambda: 1.02)
    assert stamps == dict(
        sample_ns=1000000000, reply_ns=1010000000, setpoint_ns=1020000000
    )
    assert vehicle.calls == [v]
    with pytest.raises(TimeoutError):
        apply_velocity(vehicle, v, 1.0, 1.01, clock=iter([1.02, 1.021, 1.215]).__next__)
    assert vehicle.braked


def test_atomic_station_files_and_png_failure(tmp_path, monkeypatch):
    import station

    plan = dict(points=[[1, 1], [1, 2]], axis="rows")
    station.draw(tmp_path, plan, [], {}, [])
    original = (tmp_path / "grid.png").read_bytes()
    assert original.startswith(b"\x89PNG")
    monkeypatch.setattr(station.c, "imwrite", lambda *a: False)
    with pytest.raises(OSError, match="PNG"):
        station.draw(tmp_path, plan, [], {"A1B1": []}, [])
    assert (tmp_path / "grid.png").read_bytes() == original
    assert json.loads((tmp_path / "counts.json").read_text())["cells"] == {}


def test_stall_analysis_includes_boundary_gaps_and_rejects_missing_ticks():
    from audit_station import window

    def sample_at(i, t):
        return dict(seq=i, sample_ns=(t - 1) * 1_000_000, setpoint_ns=t * 1_000_000)

    commands = [sample_at(i, i * 40) for i in range(30)]

    def inspect(rows):
        return window(rows, 15_000_000, 1_115_000_000)

    result = inspect(commands)
    assert (
        result["inside"] == 27 and result["within_two_ticks"] and result["continuous"]
    )
    assert not inspect([sample_at(0, -230)] + commands[1:])["continuous"]
    assert not inspect(commands[:28] + [sample_at(28, 1250)])["within_two_ticks"]
    assert not inspect([commands[0], dict(commands[1], pose_gap=0.02), *commands[2:]])[
        "continuous"
    ]
    with pytest.raises(ValueError, match="bracketing"):
        inspect(commands[1:])
    with pytest.raises(ValueError, match="sequence"):
        inspect(commands[:10] + commands[11:])


def test_station_audit_never_confuses_a_reply_with_assignment_or_a_paint_with_landing(
    tmp_path,
):
    from audit_station import audit

    def write(f, data):
        (tmp_path / f).write_text(json.dumps(data))

    write("experiment.json", dict(slow_station=False))
    write("edge-result.json", dict(status="incomplete"))
    write("counts.json", dict(cells={}, totals={}))
    row = dict(
        seq=0,
        phase="transit",
        command="velocity",
        prepare_ms=0.1,
        exchange_ms=0.9,
        sample_ns=1_000_000,
        reply_ns=2_000_000,
        setpoint_ns=2_500_000,
    )
    batch = dict(
        rows=1,
        batch=1,
        queued_ns=3_000_000,
        start_ns=4_000_000,
        journal_ns=4_500_000,
        finish_ns=5_000_000,
        requests=1,
        cells=0,
        seq=0,
        final=False,
    )

    def run(record=row, entry=batch):
        write("ground.jsonl", record)
        write("station.jsonl", entry)
        return audit(tmp_path)

    info = run()
    assert not info["disarmed"] and info["after_reply_ms"]["maximum"] == 0.5
    for key, value in [
        ("setpoint_ns", 210_000_000),
        ("setpoint_ns", 1_850_000),
        ("seq", 9),
        ("exchange_ms", 1.1),
    ]:
        with pytest.raises(ValueError):
            run(record=dict(row, **{key: value}))
    for key, value in [
        ("rows", 2),
        ("queued_ns", 2_250_000),
        ("cells", 1),
        ("requests", 0),
        ("error", "failed"),
    ]:
        with pytest.raises(ValueError):
            run(entry=dict(batch, **{key: value}))
    write("edge-result.json", dict(status="succeeded"))
    with pytest.raises(ValueError, match="terminal"):
        run()
    write("edge-result.json", dict(status="incomplete"))
    write("counts.json", dict(cells={"A1B3": []}, totals={}))
    with pytest.raises(ValueError, match="counts"):
        run()


def test_ulog_relative_displacement_direction_time_and_mode_evidence():
    from station_ulog import examine

    points = [
        dict(seq=1, t=3.0, xyz=[4.0, 1.0, 1.2]),
        dict(seq=2, t=3.04, xyz=[4.01, 1.02, 1.2]),
    ]
    t = [3_020_000]
    truth = dict(timestamp=[3_000_000, 3_040_000], x=[10, 10.02], y=[20, 20.01])
    topics = dict(
        vehicle_local_position_groundtruth=truth,
        vehicle_control_mode=dict(
            timestamp=t,
            flag_armed=[1],
            flag_control_offboard_enabled=[1],
            flag_control_velocity_enabled=[1],
        ),
        vehicle_status=dict(timestamp=t, failsafe=[0]),
        trajectory_setpoint=dict(timestamp=t, vx=[0.01], vy=[0.02], vz=[0.0]),
        offboard_control_mode=dict(timestamp=t, velocity=[1]),
    )
    result = examine(points, topics)
    assert result["relative_motion"]["max_relative_error_mm"] == 0
    assert result["logged_modes_ok"]
    topics["vehicle_status"]["failsafe"] = [1]
    assert not examine(points, topics)["logged_modes_ok"]
    with pytest.raises(ValueError, match="displacement"):
        examine(
            points,
            dict(topics, vehicle_local_position_groundtruth=dict(truth, y=[20, 20.5])),
        )
    with pytest.raises(ValueError, match="truth samples"):
        examine(
            points,
            dict(
                topics,
                vehicle_local_position_groundtruth=dict(
                    truth, timestamp=[3_000_000, 3_100_000]
                ),
            ),
        )
    with pytest.raises(ValueError, match="no ULog samples"):
        examine(
            points,
            dict(topics, vehicle_status=dict(timestamp=[2_900_000], failsafe=[0])),
        )
    with pytest.raises(ValueError, match="advancing"):
        examine([points[0], points[0]], topics)

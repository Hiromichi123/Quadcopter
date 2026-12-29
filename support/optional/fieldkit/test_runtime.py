"""In-flight policy tests. No vehicle, AGX, or network required."""

import json
import time
from types import SimpleNamespace as NS

import pytest
import supervisor
from disturbances import perturb
from rack_tools import classify
from supervisor import RecoveryExhausted, Supervisor, ask, prompt


def response(raw, reason="stop"):
    return {"choices": [{"finish_reason": reason, "message": {"content": raw}}]}


def test_observations():
    candidates = [{"id": 8, "offset": 0.04}, {"id": 3, "offset": 0.13}]
    assert classify(candidates, {}, None, None, True) == ("TARGET_AMBIGUOUS", [8, 3])
    assert classify(candidates, {"8": "C1"}, None, None, True) == (
        "TARGET_AMBIGUOUS",
        [3],
    )
    assert classify(candidates[:1], {"8": "B1"}, None, None, True) == (
        "DUPLICATE_OBSERVATION",
        [],
    )
    assert classify(candidates[:1], {}, 3, None, True) == ("TARGET_MISMATCH", [])
    assert classify(candidates[:1], {}, None, 3, True) == ("TARGET_MISMATCH", [])
    assert classify(candidates[:1], {}, None, 8, False) == ("TARGET_LOST", [])
    assert classify(candidates[:1], {}, None, 8, True) == ("", [8])


@pytest.mark.parametrize(
    "raw,reason",
    [
        ('{"action":"select_5"}', "stop"),
        ('{"action":"rescan","velocity":1}', "stop"),
        ('{"action":"select_6","action":"rescan"}', "stop"),
        ('{"action":"select_6"}', "length"),
        ("{}", "stop"),
        ("bad", "stop"),
    ],
)
def test_reject_bad_decisions(raw, reason):
    report = ask(
        prompt({}, ["select_6", "rescan"]),
        lambda: time.sleep(0.001),
        0.4,
        lambda *_: response(raw, reason),
    )
    assert report["error"] == "invalid_response" and "action" not in report


def test_timeout_does_not_wait_for_model():
    holds = []
    import threading

    release = threading.Event()

    def provider(*_):
        release.wait(0.4)
        return response('{"action":"select_6"}')

    def hold():
        holds.append(1)
        time.sleep(0.002)

    report = ask(prompt({}, ["select_6", "rescan"]), hold, 0.025, provider)
    release.set()
    assert report["error"] == "timeout" and "action" not in report and len(holds) > 1


def context(path):
    return NS(
        out=path,
        label="A1",
        tool="scan",
        v=NS(timestamp=1_000_000_000),
        fly=NS(deadline=50, nav=NS(maintain=lambda *_: None)),
        goods={},
        event=lambda *_a, **_k: None,
    )


def test_local_budget(tmp_path):
    ctx = context(tmp_path)
    manager = Supervisor(ctx, "teacher")
    for target in ["A1", "A2", "A3", "A4"]:
        ctx.label = target
        assert manager.decide("TARGET_LOST", ["rescan"], [], {}) == "rescan"
    ctx.label = "A5"
    with pytest.raises(RecoveryExhausted):
        manager.decide("TARGET_LOST", ["rescan"], [], {})
    assert manager.stats["calls"] == 0 and manager.stats["incidents"] == 4
    ctx.fly.deadline = 7
    with pytest.raises(RecoveryExhausted):
        Supervisor(ctx, "teacher").decide("TARGET_LOST", ["rescan"], [], {})


def test_invalid_decision_cannot_commit_or_requeue(tmp_path, monkeypatch):
    monkeypatch.setattr(supervisor, "hold_position", lambda *_: time.sleep(0.001))
    manager = Supervisor(
        context(tmp_path), "8b", provider=lambda *_: response('{"action":"select_7"}')
    )
    for _ in range(2):
        assert (
            manager.decide("TARGET_AMBIGUOUS", ["select_9", "rescan"], [], {})
            == "rescan"
        )
    with pytest.raises(RecoveryExhausted):
        manager.decide("TARGET_LOST", ["rescan"], [], {})
    assert (manager.stats["calls"], manager.stats["fallbacks"]) == (1, 1)
    assert (
        json.loads((tmp_path / "runtime-1.json").read_text())["applied"]["source"]
        == "local"
    )


def test_fixtures_never_mutate_sensor_values():
    image = [{"id": 8, "offset": 0.04}]
    assert perturb(None, {}, 0, image) == (image, "")
    assert perturb("mixed", {"4": "A1"}, 0, image)[1] == "distractor"
    assert perturb("misleading", {}, 0, image)[0][0]["offset"] == 0.72
    assert image[0]["offset"] == 0.04
    assert perturb("blackout", {}, 0, image) == ([], "blackout")


@pytest.fixture
def sim_modules(monkeypatch):
    """Load the simulation policies without a MAVLink socket or the PX4 extension."""
    import importlib.util
    import sys
    from pathlib import Path

    def load(path):
        spec = importlib.util.spec_from_file_location(path.stem, path)
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, path.stem, module)
        spec.loader.exec_module(module)
        return module

    base = Path(__file__).resolve().parent
    monkeypatch.setitem(sys.modules, "quad_flight", NS(FlightSystem=None))
    monkeypatch.setitem(sys.modules, "px4_mavlink", NS())
    g = load(base.parent / "airsim/gazebo_vehicle.py")
    v = load(base / "vehicle.py")
    return g, v, load(base / "circuit.py")


def test_deck_velocity_sampled_with_aircraft_after_pacing(
    sim_modules, monkeypatch, tmp_path
):
    import io
    import runpy
    import sys
    from pathlib import Path

    _, _, circuit = sim_modules
    base = Path(__file__).resolve().parent
    monkeypatch.setitem(sys.modules, "session", NS(ROOT=base, simulator=None))
    monkeypatch.setitem(sys.modules, "model_route", NS(check_route=None))
    context = runpy.run_path(str(base / "run.py"))["Context"]
    trace = io.StringIO()
    ctx = context(tmp_path, {}, {"deck_height": 0.23}, None, trace)
    ctx.v = NS(directory=tmp_path, xyz=[1.5, 1.7, 0.23], vel=[0, 0, 0], yaw=0)
    ctx.last = 46.55
    ctx.tool = "relaunch"
    deck = tmp_path / "deck"
    deck.write_text("46.564 35.04 7.7088 1.5 1.7 0 0.22 0 -0.29 0 0 0 0")
    ctx.deck = circuit.broadcast(ctx.v)
    assert not circuit.contact(ctx)

    def after_pacing(phase):
        deck.write_text("46.584 35.06 7.7124 1.5 1.7 0 0 0 0 0 0 0 0")
        ctx.record(dict(phase=phase, t=46.6))
        return 46.6

    ctx.fly = NS(sample=after_pacing)
    measured = circuit.sample(ctx, "wait_straight")
    assert measured == json.loads(trace.getvalue())["deck"]
    assert measured["vy"] == 0 and circuit.contact(ctx)
    ctx.v.vel = [0.17, 0, 0]
    assert not circuit.contact(ctx)
    ctx.fly = NS(sample=lambda _: 46.95)
    with pytest.raises(TimeoutError, match="stale deck"):
        circuit.sample(ctx, "wait_straight")


@pytest.mark.parametrize(
    "case", ["braking", "slip", "drift", "unseated", "armed", "gap"]
)
def test_relaunch_needs_fresh_stable_contact(sim_modules, monkeypatch, case):
    _, _, circuit = sim_modules
    events = []
    v = NS(xyz=[1.5, 1.7, 0.23], vel=[0, 0, 0], yaw=0, armed=False, on_ground=True)
    ctx = NS(
        deck=dict(t=0, x=1.5, y=1.7, vx=0, vy=0, yaw=0, w=0),
        v=v,
        field=dict(deck_height=0.23),
        extra={},
        event=lambda kind, **kw: events.append(kind),
    )
    times = iter(i / 25 for i in range(1, 45) if case != "gap" or not 15 <= i < 19)

    def sample(c, phase):
        assert phase == "wait_straight"
        t = c.deck["t"] = next(times)
        if t >= 0.60:
            v.armed = case == "armed"
            v.on_ground = case != "unseated"
            v.xyz[0] = 1.62 if case == "drift" else 1.5
            v.vel[0] = 0.14 if t == 0.60 or case == "slip" else 0
        return c.deck

    monkeypatch.setattr(circuit, "sample", sample)
    if case in ("braking", "gap"):
        circuit.wait_relaunch(ctx)
        assert (
            ctx.extra["wait_straight_s"] >= (0.64 if case == "braking" else 0.76) + 0.65
        )
        assert events == (["settling"] if case == "braking" else [])
    else:
        with pytest.raises(RuntimeError, match="slip|unstable"):
            circuit.wait_relaunch(ctx)
        assert not ctx.extra


def test_stale_pose_no_offboard_retry(sim_modules, tmp_path):
    g, v, _ = sim_modules
    (tmp_path / "pose").write_text("0 2 1 1 1 0 0 0 0 0 0")
    with pytest.raises(g.StaleGazeboPose):
        g.GazeboVehicle.read(NS(directory=tmp_path))
    order = []

    def sample(phase):
        order.append(phase)
        if len(order) == 2:
            raise g.StaleGazeboPose()

    pilot = NS(
        sample=sample,
        v=NS(
            land=lambda seconds: order.append("auto"),
            landed=True,
            xyz=[0, 0, 0],
            release=lambda: order.append("confirmed"),
        ),
    )
    v.Pilot.land(pilot)
    assert order == ["auto", "land", "land", "confirmed"]


def test_stale_pose_cleanup_is_bounded(sim_modules, monkeypatch):
    g, v, _ = sim_modules

    def sample(phase):
        raise g.StaleGazeboPose()

    clock = iter([0, 1, 2])
    monkeypatch.setattr(v, "time", NS(monotonic=lambda: next(clock)))
    with pytest.raises(g.StaleGazeboPose):
        v.Pilot.land(NS(sample=sample, v=NS(land=lambda *_: None)))


def test_follow_requires_valid_deck(sim_modules, tmp_path):
    _, _, c = sim_modules
    ctx = NS(
        v=NS(directory=tmp_path),
        mute_until=0,
        field=dict(size=[4, 5], course={"end": 7.7124}),
    )
    f = tmp_path / "deck"
    assert c.tracking_pose(ctx, 4, "follow") is None
    f.write_text("4 2 1 1.5 2 0 0.14 0.3 0 0 0 0 0")
    assert c.tracking_pose(ctx, 4.05, "follow")["d"] == 1
    assert c.tracking_pose(ctx, 4.35, "follow") is None
    assert c.tracking_pose(ctx, 4.05, "decision_hold") is None
    ctx.mute_until = 5.0
    assert c.tracking_pose(ctx, 4.05, "follow") is None
    ctx.mute_until = 0.0
    f.write_text("4 2 1 1.5 2 0 nan 0.3 0 0 0 0 0")
    assert c.tracking_pose(ctx, 4.05, "follow") is None


def test_audit_fails_on_missing_hold_or_reused_receipt(tmp_path):
    from audit import runtime_audit

    result = dict(
        runtime=dict(incidents=1, calls=1),
        status="succeeded",
        results={"goods": {"8": "A1"}},
    )
    events = [
        dict(
            seq=1,
            kind="incident",
            number=1,
            target="A1",
            t=1.0,
            context={"code": "TARGET_LOST"},
            actions=["rescan"],
            point=[0, 0, 0],
        ),
        dict(
            seq=2,
            kind="decision",
            number=1,
            target="A1",
            t=1.5,
            code="TARGET_LOST",
            action="rescan",
            source="model",
        ),
        dict(
            seq=3,
            kind="frame",
            target="A1",
            aligned=True,
            raw=[{"id": 8}],
            observed=[{"id": 8}],
            fault="",
            code="",
            stamp=6,
            t=2.0,
            selected=None,
        ),
        dict(seq=4, kind="commit", frame=3, item=8, target="A1", t=2.6),
        dict(seq=5, kind="commit", frame=3, item=8, target="A1", t=2.7),
    ]
    (tmp_path / "runtime.jsonl").write_text("\n".join(map(json.dumps, events)))
    (tmp_path / "runtime-1.json").write_text(
        json.dumps(
            dict(
                applied={"action": "rescan"},
                reply={"answer": '{"action":"rescan"}', "error": ""},
            )
        )
    )
    _, checks = runtime_audit(tmp_path, [], result)
    assert not any(checks.values())


@pytest.mark.parametrize("parked", [True, False])
def test_only_parked_vehicle_can_wait_for_fresh_lap_sample(
    sim_modules, monkeypatch, parked
):
    g, _, circuit = sim_modules
    polls = []

    def sample(*_):
        polls.append(None)
        if len(polls) == 1:
            raise g.StaleGazeboPose()
        return dict(d=7.72, vx=0, vy=0, elapsed=55.0)

    monkeypatch.setattr(circuit, "sample", sample)
    ctx = NS(
        v=NS(armed=not parked, landed=parked, on_ground=parked),
        field=dict(cruise=1.5, course=dict(end=7.71)),
        task=dict(goal="escort"),
        extra={},
        event=lambda *_a, **_k: None,
    )
    if parked:
        circuit.perform(ctx, "await_lap")
        assert len(polls) == 2 and ctx.extra["lap_s"] == 55.0
    else:
        with pytest.raises(g.StaleGazeboPose):
            circuit.perform(ctx, "await_lap")
        assert len(polls) == 1

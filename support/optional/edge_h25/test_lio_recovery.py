"""Synthetic-clock tests. Never instantiate a simulator or communicate with a vehicle."""

import pytest

from lio_recovery import LateEstimate, check_age, recover


class Clock:
    def __init__(self):
        self.now = 20.25

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Vehicle:
    def __init__(self, clock):
        self.clock = clock
        self.armed = True
        self.mode = 6
        self.braked = False
        self.reads = 0
        self.age = 0.004
        self.xyz = [4.5, 0.5, 1.2]

    def brake(self):
        self.braked = True

    def read(self):
        assert self.braked
        self.reads += 1
        self.received_ns = round((self.clock() - self.age) * 1e9)
        self.timestamp = round(self.clock() * 1e9)


def sample(v):
    t = v.clock() - 0.01
    return dict(
        t=t, correction=t - 0.10, age=0.01, xyz=[4.5, 0.5, 1.2], vel=[0.05, 0.01, 0.01]
    )


def run(v, reader=sample, bounds=lambda p: None):
    return recover(
        v,
        reader,
        LateEstimate("delayed", 20.0),
        20.18,
        bounds,
        clock=v.clock,
        sleep=v.clock.sleep,
    )


def test_late_transport_is_distinct_from_stale_slam_or_future_timestamp():
    with pytest.raises(LateEstimate):
        check_age(20.205, 20.0, 19.90)
    assert check_age(20.199, 20.0, 19.9) == pytest.approx(0.199)
    for t, c in [(20.0, 19.6), (20.0, 20.1), (20.4, 20.3)]:
        with pytest.raises(RuntimeError) as err:
            check_age(20.205, t, c)
        assert not isinstance(err.value, LateEstimate)
    with pytest.raises(ValueError):
        check_age(20.205, float("nan"), 19.9)


def test_resume_needs_a_new_correction_and_two_fresh_samples():
    v = Vehicle(Clock())

    def read(v):
        if v.reads < 3:
            raise LateEstimate("late", 20.0)
        if v.reads == 3:
            return dict(sample(v), correction=20.0)
        return sample(v)

    nav, d = run(v, read)
    assert v.braked and v.reads == 5
    assert d["first_t"] < d["second_t"] == nav["t"]
    assert d["first_correction"] > d["rejected_t"]
    assert 0 < d["brake_s"] < d["gap"] < 1


@pytest.mark.parametrize(
    "kind",
    [
        "stale",
        "frozen",
        "no_correction",
        "bad_velocity",
        "old_pose",
        "jump",
        "old_transport",
        "newer_than_clock",
    ],
)
def test_no_resume_on_incoherent_stream(kind):
    v = Vehicle(Clock())

    def read(v):
        now = sample(v)
        if kind == "stale":
            raise LateEstimate("late", 20.0)
        if kind == "frozen":
            now.update(t=20.25, correction=20.2)
        if kind == "no_correction":
            now.update(correction=19.99)
        if kind == "bad_velocity":
            now.update(vel=[0.8, 0.0, 0.0])
        if kind == "old_pose":
            v.received_ns -= 100_000_000
        if kind == "jump":
            now["xyz"][0] += 0.09 * (v.reads % 2)
        if kind == "old_transport":
            now.update(age=0.09)
        if kind == "newer_than_clock":
            now.update(age=-0.06)
        return now

    with pytest.raises(TimeoutError):
        run(v, read)
    assert v.braked and v.clock() < 21.23


def test_new_failures_propagate_immediately():
    v = Vehicle(Clock())

    def broken(v):
        raise ValueError("bad data")

    with pytest.raises(ValueError):
        run(v, broken)
    assert v.reads == 1 and v.braked
    v.mode = 4
    with pytest.raises(RuntimeError, match="Offboard"):
        run(v)
    assert v.reads == 2


def test_final_observation_must_arrive_before_deadline():
    v = Vehicle(Clock())

    def delayed(v):
        if v.reads == 2:
            v.clock.sleep(1)
        return sample(v)

    with pytest.raises(TimeoutError):
        run(v, delayed)
    assert v.reads == 2


def test_boundaries_apply_even_during_brake():
    v = Vehicle(Clock())

    def check(p):
        raise RuntimeError("outside")

    with pytest.raises(RuntimeError, match="outside"):
        run(v, bounds=check)
    assert v.reads == 1 and v.braked


def test_duplicate_in_descent_can_wait_for_a_unique_packet():
    from lio_recovery import next_sample

    v = Vehicle(Clock())
    v.braked = True

    def delayed(v):
        return dict(sample(v), t=20.0) if v.reads < 3 else sample(v)

    nav, waited = next_sample(
        v,
        dict(t=20.0),
        20.0,
        delayed,
        lambda p: None,
        clock=v.clock,
        sleep=v.clock.sleep,
    )
    assert nav["t"] > 20 and 0 < waited < 0.020 and v.reads == 3
    with pytest.raises(LateEstimate):
        next_sample(
            v,
            nav,
            nav["t"],
            lambda v: nav,
            lambda p: None,
            clock=v.clock,
            sleep=v.clock.sleep,
        )
    with pytest.raises(RuntimeError, match="reversed"):
        next_sample(
            v,
            dict(t=19.95),
            20.0,
            delayed,
            lambda p: None,
            clock=v.clock,
            sleep=v.clock.sleep,
        )


def test_new_but_late_packet_never_ticks_control_during_pause():
    from lio_recovery import next_sample

    v = Vehicle(Clock())
    v.braked = True
    early = dict(t=47.575, age=0.033)
    with pytest.raises(LateEstimate, match="late"):
        next_sample(
            v,
            early,
            47.555,
            lambda v: early,
            lambda p: None,
            clock=v.clock,
            sleep=v.clock.sleep,
        )
    assert v.reads <= 11

    def receive(v):
        return dict(t=47.615, age=0.009)

    nav, waited = next_sample(
        v, early, 47.555, receive, lambda p: None, clock=v.clock, sleep=v.clock.sleep
    )
    assert nav["t"] == 47.615 and 0 < waited <= 0.020
    new = dict(t=47.655, age=0.030)
    assert next_sample(v, new, 47.615, receive, lambda p: None) == (new, 0.0)


def test_fresh_pose_does_not_authorize_a_late_control_reply():
    from lio_recovery import check_control_interval, reply_deadline

    check_control_interval(None, 20.0, 12.0)
    check_control_interval(20.0, 20.04, 12.0)
    with pytest.raises(LateEstimate, match="control interval"):
        check_control_interval(20.0, 20.575, 12.0)
    assert reply_deadline(20.0, 20.11) == pytest.approx(0.09)
    with pytest.raises(TimeoutError, match="velocity"):
        reply_deadline(20.0, 20.205)
    with pytest.raises(ValueError):
        check_control_interval(20.0, 19.88, 12.0)


@pytest.mark.parametrize(
    "case",
    [
        "observed",
        "late",
        "one",
        "frozen",
        "old_correction",
        "offboard",
        "step",
        "pause",
        "bad_clock",
    ],
)
def test_descent_stall_never_restarts_a_mission(case):
    from lio_recovery import next_sample

    v = Vehicle(Clock())
    start = v.clock()
    # SITL 1798536257105593587. The next two packets arrived 119.6 and
    # 139.3 ms after t=248.255, advancing simulation time by only 40 ms.
    previous = start - (0.17 if case == "late" else 0.04)
    old = dict(sample(v), t=248.255, correction=248.134995)

    def read():
        v.reads += 1
        v.received_ns = round((v.clock() - 0.001) * 1e9)
        v.timestamp = v.received_ns
        if v.clock() - start > 0.025:
            assert v.braked
        if case == "pause" and v.braked:
            v.clock.sleep(0.3)
        if case == "offboard" and v.braked:
            v.mode = 4

    v.read = read

    def poll(v):
        elapsed = v.clock() - start + 0.04
        if elapsed < 0.1196 or case == "frozen":
            return old
        second = elapsed >= 0.1393 and case != "one"
        out = dict(sample(v), t=248.295 if second else 248.275, correction=248.23498)
        if case == "old_correction":
            out["correction"] = old["correction"]
        if case == "step" and second:
            out["xyz"][0] += 0.21
        if case == "bad_clock" and second:
            out["correction"] -= 0.01
        return out

    def tick():
        return next_sample(
            v,
            old,
            old["t"],
            poll,
            lambda p: None,
            descent_control=previous,
            clock=v.clock,
            sleep=v.clock.sleep,
        )

    if case == "observed":
        nav, delay = tick()
        assert 0.099 <= delay <= 0.12 and nav["t"] == 248.295
        assert v.clock() - previous < 0.20
    else:
        with pytest.raises(
            RuntimeError if case in ("offboard", "step", "bad_clock") else TimeoutError
        ):
            tick()
    assert v.braked


def test_brake_does_not_spend_the_next_control_period():
    from lio_recovery import tick_delay

    # Trial 3471747, seq 842-843. Waiting began before the 419 ms gap.
    assert tick_delay(10.040, 10.41943, 10.421588) == pytest.approx(0.037842)
    assert tick_delay(10.040, None, 10.421588) == 0
    assert tick_delay(10.04, 10.041, 10.089) == 0
    assert tick_delay(10.04, None, 10.043) == pytest.approx(0.037)
    with pytest.raises(ValueError):
        tick_delay(10.04, 10.047, 10.046)

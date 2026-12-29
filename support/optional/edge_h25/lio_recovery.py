"""Bounded recovery for an isolated H25 SITL replay; no physical-vehicle entry point."""

import math
import time


class LateEstimate(RuntimeError):
    """Only an otherwise valid, old transport observation is eligible to wait."""

    def __init__(self, message, stamp):
        super().__init__(message)
        self.stamp = stamp


def check_age(sim_time, stamp, correction, for_ekf=False):
    age = sim_time - stamp
    dt = stamp - correction
    if not all(math.isfinite(t) for t in (sim_time, stamp, correction)):
        raise ValueError("non-finite Point-LIO timestamps")
    if not 0 <= dt <= 0.30 or (not for_ekf and not -0.12 <= age <= 0.20):
        message = (
            f"stale Point-LIO {age:.3f}, propagation {dt:.3f}, "
            f"sim_t={sim_time:.6f}, latest={stamp:.6f}, monotonic_ns={time.monotonic_ns()}"
        )
        if age > 0.20 and 0 <= dt <= 0.30 and not for_ekf:
            raise LateEstimate(message, stamp)
        raise RuntimeError(message)
    return age


def next_sample(
    vehicle,
    nav,
    previous,
    estimate,
    bounds,
    *,
    descent_control=None,
    clock=time.monotonic,
    sleep=time.sleep,
):
    """Wait one publication period. On descent only, a duplicate may trigger a braked wait."""
    if previous is not None and nav["t"] < previous:
        raise RuntimeError("Point-LIO clock reversed")
    # One and a half 50 Hz periods. This is a stricter request for another
    # observation, not a change to the absolute transport expiry threshold.
    if nav["t"] != previous and -0.040 <= nav["age"] <= 0.030:
        return nav, 0.0
    start = clock()
    latest = nav["t"]
    while clock() - start < 0.020:
        sleep(0.002)
        vehicle.read()
        bounds(vehicle.xyz)
        nav = estimate(vehicle)
        elapsed = clock() - start
        if nav["t"] < latest:
            raise RuntimeError("Point-LIO clock reversed")
        if nav["t"] > latest and -0.040 <= nav["age"] <= 0.030 and elapsed <= 0.020:
            return nav, elapsed
        latest = nav["t"]
    if previous == latest and descent_control is not None:
        return _descent_sample(
            vehicle, nav, estimate, bounds, start, descent_control, clock, sleep
        )
    reason = "repeated" if previous == latest else "late"
    raise LateEstimate(f"{reason} Point-LIO sample {latest:.6f}", latest)


def _descent_sample(vehicle, duplicate, estimate, bounds, start, control, clock, sleep):
    """Stay within one normal 200 ms tick. Do not restart a descent on a pose gap."""
    vehicle.brake()
    # At most one scan after braking. Never grant an additional control period.
    deadline = min(control + 0.20, start + 0.120)
    if not 0 <= start - control < 0.20:
        raise TimeoutError("invalid descent control interval")
    first = None
    latest = duplicate
    while clock() < deadline:
        sleep(0.002)
        vehicle.read()
        bounds(vehicle.xyz)
        if not vehicle.armed or vehicle.mode != 6:
            raise RuntimeError("SITL Offboard lost during descent")
        nav = estimate(vehicle)
        now = clock()
        if now >= deadline:
            break
        if nav["t"] < latest["t"] or nav["correction"] < latest["correction"]:
            raise RuntimeError("Point-LIO clock reversed during descent")
        if nav["t"] == latest["t"]:
            continue
        latest = nav
        if not (
            0 <= now - vehicle.received_ns * 1e-9 <= 0.080
            and -0.040 <= nav["age"] <= 0.030
            and nav["correction"] > duplicate["correction"]
            and math.hypot(*nav["vel"]) <= 0.70
        ):
            first = None
            continue
        if first is not None:
            stamp, xyz, prev = first
            if not (
                0 < vehicle.timestamp - stamp <= 100_000_000
                and 0 < nav["t"] - prev["t"] <= 0.10
                and math.dist(xyz, vehicle.xyz) <= 0.060
                and math.dist(prev["xyz"], nav["xyz"]) <= 0.060
            ):
                raise RuntimeError("incoherent descent observations")
            return nav, now - start
        first = vehicle.timestamp, tuple(vehicle.xyz), nav
    raise TimeoutError("no fresh pair within descent tick")


def recover(
    vehicle,
    estimate,
    rejected,
    last_control,
    bounds,
    *,
    clock=time.monotonic,
    sleep=time.sleep,
):
    """Keep zero output until two new observations agree, or let AUTO.LAND take over.

    The one-second limit starts at the last accepted control sample, never
    at the first good packet. Reject unrelated failures without retry.
    """
    vehicle.brake()
    start = clock()
    if not isinstance(rejected, LateEstimate) or not 0 <= start - last_control < 1:
        raise TimeoutError("no valid recovery window")
    previous = None
    samples = 0
    stale = 0
    while clock() - last_control < 1:
        sleep(0.015 if previous is None else 0.035)
        vehicle.read()
        bounds(vehicle.xyz)
        if not vehicle.armed or vehicle.mode != 6:
            raise RuntimeError("SITL Offboard lost while braking")
        try:
            nav = estimate(vehicle)
        except LateEstimate as late:
            if late.stamp < rejected.stamp:
                raise RuntimeError("Point-LIO clock reversed") from late
            stale += 1
            previous = None
            continue
        now = clock()
        samples += 1
        if nav["t"] < rejected.stamp:
            raise RuntimeError("Point-LIO clock reversed")
        if now - last_control >= 1 or nav["t"] - rejected.stamp >= 1:
            break
        if not (
            0 <= now - vehicle.received_ns * 1e-9 <= 0.080
            and -0.040 <= nav["age"] <= 0.030
            and nav["correction"] > rejected.stamp
            and math.hypot(*nav["vel"]) <= 0.70
        ):
            previous = None
            continue
        if previous is not None:
            pose_time, xyz, first = previous
            if (
                0 < vehicle.timestamp - pose_time <= 100_000_000
                and 0 < nav["t"] - first["t"] <= 0.10
                and nav["correction"] >= first["correction"]
                and math.dist(xyz, vehicle.xyz) <= 0.060
                and math.dist(first["xyz"], nav["xyz"]) <= 0.060
            ):
                return nav, dict(
                    gap=round(now - last_control, 5),
                    brake_s=round(now - start, 5),
                    valid_checks=samples,
                    stale_checks=stale,
                    rejected_t=rejected.stamp,
                    first_t=first["t"],
                    second_t=nav["t"],
                    correction=nav["correction"],
                    first_correction=first["correction"],
                    ages_ms=[round(1000 * v["age"], 3) for v in (first, nav)],
                )
        previous = vehicle.timestamp, tuple(vehicle.xyz), nav
    raise TimeoutError(
        "Point-LIO did not provide a fresh pair before the brake deadline"
    )


def check_control_interval(previous, now, packet):
    """New odometry cannot make an old PID integration interval valid."""
    if previous is None:
        return
    elapsed = now - previous
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError("invalid SITL control clock")
    if elapsed > 0.20:
        raise LateEstimate(f"host control interval {elapsed:.5f} seconds", packet)


def reply_deadline(stamp, now):
    elapsed = now - stamp
    if not 0 <= elapsed <= 0.20:
        raise TimeoutError(f"expired SITL velocity reply after {elapsed:.5f} seconds")
    return 0.20 - elapsed


def tick_delay(previous_start, previous_sample, now):
    """Pace the control samples, including the first one after a braked wait."""
    anchor = previous_start if previous_sample is None else previous_sample
    if not (math.isfinite(anchor) and math.isfinite(now) and 0 <= anchor <= now):
        raise ValueError("invalid pacing clock")
    return max(0.0, anchor + 0.040 - now)

"""Isolated Gazebo track: task decisions use the published deck state, not future poses."""

import math
import time

from gazebo_vehicle import StaleGazeboPose
from vehicle import angle


def clip(x, cap):
    return max(-cap, min(x, cap))


def broadcast(v):
    row = list(map(float, (v.directory / "deck").read_text().split()))
    stamp, elapsed, d, x, y, vx, vy, yaw, w, shown, sx, sy, sz = row
    if not all(map(math.isfinite, row)) or math.hypot(vx, vy) > 0.26:
        raise ValueError("invalid broadcast")
    return dict(
        t=stamp,
        elapsed=elapsed,
        d=d,
        x=x,
        y=y,
        vx=vx,
        vy=vy,
        yaw=yaw,
        w=w,
        parcel=[sx, sy, sz] if shown else None,
    )


def sample(c, phase):
    # Context.record samples the deck alongside the aircraft, after the pilot's
    # pacing delay. A pre-delay velocity can still describe a moving platform
    # when the skids and aircraft have already stopped.
    now = c.fly.sample(phase)
    if not c.deck or abs(now - c.deck["t"]) > 0.25:
        raise TimeoutError("stale deck pose")
    return c.deck


def relative(c):
    v, p = c.v, c.deck
    dx, dy = p["x"] - v.xyz[0], p["y"] - v.xyz[1]
    return (
        math.hypot(dx, dy),
        math.hypot(v.vel[0] - p["vx"], v.vel[1] - p["vy"]),
        abs(angle(p["yaw"] - v.yaw)),
    )


def follow(c, height, limit=0.68, descend=0.0):
    v, p = c.v, c.deck
    dt = max(0.0, min(0.1, v.timestamp * 1e-9 - p["t"]))
    cmd = []
    for i, key in enumerate(("x", "y")):
        speed = p["v" + key]
        delta = p[key] + speed * dt - v.xyz[i]
        cmd.append(clip(speed + 1.75 * delta + 0.58 * (speed - v.vel[i]), limit))
    vz = clip(1.4 * (height - v.xyz[2]) - 0.3 * v.vel[2] + descend, 0.48)
    yaw = clip(2.6 * angle(p["yaw"] - v.yaw) + p["w"], 1.7)
    v.velocity(*cmd, vz, yaw)


def before(c, marker):
    if c.deck["d"] >= c.field["course"][marker]:
        raise TimeoutError("missed " + marker)


def seated(c, err):
    return (
        err < 0.115
        and abs(c.v.xyz[2] - c.field["deck_height"]) < 0.013
        and abs(c.v.vel[2]) < 0.07
    )


def contact(c):
    err, speed, _ = relative(c)
    return seated(c, err) and speed < 0.065


def wait_relaunch(c):
    """Remain disarmed through braking and require a new stable interval."""
    start = last = c.deck["t"]
    straight = settling = None
    while True:
        p = sample(c, "wait_straight")
        now = p["t"]
        err, speed, _ = relative(c)
        if c.v.armed or not c.v.on_ground or not seated(c, err) or not speed < 0.26:
            raise RuntimeError("unstable relaunch surface")
        if now < last or now - start > 20:
            raise TimeoutError("no stable relaunch window")
        if settling is not None and now - settling > 0.16:
            raise RuntimeError("persistent deck slip")
        if speed >= 0.065:
            # A sudden stop may leave a short horizontal velocity residual.
            # No such grace period is applied to docking or the timed ride.
            if settling is None:
                settling = now
                c.event("settling", speed=speed)
            straight = None
        else:
            settling = None
            if abs(p["w"]) >= 0.015:
                straight = None
            elif straight is None or now - last > 0.12:
                straight = now
            elif now - straight >= 0.65:
                c.extra["wait_straight_s"] = round(now - start, 3)
                return
        last = now


def tracking_pose(c, now, phase):
    """Only the escort controller uses this path. Never recycle a stale deck pose."""
    if phase in ("decision_hold", "land") or now < c.mute_until:
        return None
    try:
        p = broadcast(c.v)
    except (OSError, ValueError):
        return None
    if not -0.05 <= now - p["t"] <= 0.18:
        return None
    w, h = c.field["size"]
    if not (
        0.3 < p["x"] < w - 0.3
        and 0.3 < p["y"] < h - 0.3
        and 0 <= p["d"] <= c.field["course"]["end"] + 0.01
    ):
        return None
    return p


def reacquire(c, h):
    from supervisor import RecoveryExhausted, hold_position

    v, agent = c.v, c.supervisor
    point = [*v.xyz[:2], h, v.yaw]
    lost = v.timestamp * 1e-9
    c.fly.nav.maintain(point, 4.0, time.monotonic_ns())
    agent.retry("BROADCAST_LOST")
    while v.timestamp * 1e-9 - lost < 0.48:
        hold_position(c, point, "link_hold")
        if c.deck:
            break
    if not c.deck:
        agent.decide(
            "BROADCAST_LOST",
            ["reacquire"],
            point,
            dict(
                required_seconds=c.task["binding"]["follow_s"],
                height=h,
                continuous=True,
            ),
        )
    c.fly.nav.maintain(point, 4.0, time.monotonic_ns())
    begin = v.timestamp * 1e-9
    last = None
    while v.timestamp * 1e-9 - begin < 1.5:
        hold_position(c, point, "link_hold")
        p = c.deck
        if not p:
            last = None
            continue
        if (
            last
            and 0 < p["t"] - last["t"] < 0.18
            and math.hypot(p["x"] - last["x"], p["y"] - last["y"]) < 0.06
        ):
            break
        last = p
    else:
        raise RecoveryExhausted("no consistent platform updates")
    agent.log("reacquire", stamp=p["t"], previous=last["t"], distance=relative(c)[0])
    begin = v.timestamp * 1e-9
    stable = None
    while v.timestamp * 1e-9 - begin < 5:
        c.fly.sample("reacquire")
        if not c.deck or relative(c)[0] > 1.5:
            raise RecoveryExhausted("lost or out-of-range platform")
        before(c, "D")
        follow(c, h, 0.82)
        e, speed, heading = relative(c)
        if (
            e < c.field["lead_radius"]
            and speed < 0.11
            and heading < 0.20
            and abs(v.xyz[2] - h) < 0.1
        ):
            stable = stable if stable is not None else c.deck["t"]
            if c.deck["t"] - stable >= 0.24:
                agent.log("rejoined", error=e)
                c.event("rejoined", error_m=e)
                return
        else:
            stable = None
    raise RecoveryExhausted("could not rejoin")


def perform(c, key):
    v = c.v
    h = c.field["cruise"]
    if key == "start_platform":
        if not 0.09 <= c.task["speed"] <= 0.22:
            raise ValueError("unsupported race speed")
        if (v.directory / "lap").exists():
            raise ValueError("reset the world before another lap")
        sample(c, key)
        v.stream = True
        time.sleep(1.35)
        initial = c.task.get("initial_speed", c.task["speed"])
        (v.directory / "lap").write_text(f"{c.task['speed']} {initial}")
        for _ in range(18):
            if sample(c, key)["elapsed"] > 0:
                break
        else:
            raise RuntimeError("no start broadcast")
        c.t0 = c.deck["t"] - c.deck["elapsed"]
        c.event("started", speed=c.task["speed"])
    elif key == "hover":
        start = None
        while True:
            p = sample(c, key)
            before(c, "B" if c.task["goal"] == "delivery" else "D")
            ok = (
                math.dist(v.xyz[:2], c.field["home"]) < 0.085
                and abs(v.xyz[2] - h) < 0.1
                and math.hypot(*v.vel) < 0.12
            )
            start = (start if start is not None else p["t"]) if ok else None
            v.velocity(
                *[
                    clip(1.6 * (a - b) - 0.45 * s, 0.3)
                    for a, b, s in zip([*c.field["home"], h], v.xyz, v.vel)
                ],
                0,
            )
            if (
                start is not None
                and p["t"] - start
                >= c.task.get("binding", {}).get("start_s", c.field["hover_seconds"])
                + 0.2
            ):
                c.extra["hover_s"] = round(p["t"] - start, 3)
                return
    elif key == "intercept":
        begin = None
        while True:
            p = sample(c, key)
            before(c, "B" if c.task["goal"] == "delivery" else "D")
            follow(c, h, 0.91)
            err, speed, heading = relative(c)
            good = (
                err < c.field["lead_radius"]
                and speed < 0.11
                and heading < 0.20
                and abs(v.xyz[2] - h) < 0.1
            )
            begin = (begin if begin != None else p["t"]) if good else None
            if begin != None and p["t"] - begin >= 0.24:
                c.extra["formation_s"] = round(p["elapsed"], 3)
                c.extra["formation_d"] = round(p["d"], 3)
                c.event("formation", error_m=err, progress=p["d"])
                return
    elif key == "follow":
        stable = None
        duration = c.task["binding"]["follow_s"]
        interruptions = 0
        while True:
            now = v.timestamp * 1e-9
            if (
                c.supervisor.scenario == "deck-loss"
                and not c.mute_until
                and stable is not None
                and now - stable >= 1.0
            ):
                c.mute_until = now + 1.0
                c.supervisor.log("mute", until=c.mute_until)
            c.fly.sample(key)
            p = c.deck
            if not p:
                interruptions += 1
                if interruptions > 2:
                    raise RuntimeError("repeated broadcast interruption")
                stable = None
                reacquire(c, h)
                continue
            before(c, "D")
            follow(c, h)
            error, speed, heading = relative(c)
            if not v.armed or v.xyz[2] < h - 0.25 or error > 0.45:
                raise RuntimeError("伴飞偏差超限")
            good = (
                error < c.field["lead_radius"]
                and speed < 0.11
                and heading < 0.20
                and abs(v.xyz[2] - h) < 0.10
            )
            stable = (stable if stable is not None else p["t"]) if good else None
            if stable is not None and p["t"] - stable >= duration + 0.25:
                c.extra["follow_s"] = round(p["t"] - stable, 3)
                c.event("followed", seconds=c.extra["follow_s"], error=error)
                break
    elif key == "deliver":
        released = None
        stable = None
        while True:
            p = sample(c, key)
            before(c, "D")
            follow(c, h)
            err, speed, heading = relative(c)
            if (
                released is None
                and err < 0.055
                and speed < 0.055
                and heading < 0.1
                and abs(v.xyz[2] - h) < 0.08
            ):
                (v.directory / "parcel").touch(exist_ok=False)
                released = p["t"]
                c.event("release", error_m=err)
            if p["parcel"]:
                x, y, z = p["parcel"]
                radius = math.hypot(x - p["x"], y - p["y"])
                if z < 0.19:
                    raise RuntimeError("parcel missed deck")
                if z < 0.265 and radius < 0.15:
                    stable = stable if stable != None else p["t"]
                    if p["t"] - stable >= 0.65:
                        c.extra.update(delivery_d=p["d"], parcel_error=radius)
                        c.event("delivered", radius=radius)
                        return
                else:
                    stable = None
                if p["t"] - released > 3:
                    raise RuntimeError("parcel did not settle")
    elif key == "dock":
        target = h
        since = None
        last = c.deck["t"]
        while True:
            p = sample(c, key)
            before(c, "D")
            dt = min(0.08, p["t"] - last)
            last = p["t"]
            err, speed, _ = relative(c)
            if err < 0.09 and speed < 0.13:
                target = max(c.field["deck_height"] - 0.055, target - dt * 0.31)
            elif v.xyz[2] < 0.45:
                raise RuntimeError("lost deck")
            follow(c, target, descend=-0.09 if target < 0.33 else 0)
            since = (since if since != None else p["t"]) if contact(c) else None
            if since is not None and p["t"] - since > 0.16:
                c.extra.update(touch_s=p["elapsed"], touch_d=p["d"], touch_error=err)
                c.event("touch", elapsed=p["elapsed"], error=err)
                break
        v.land(6)
        # Keep sampling until PX4 independently confirms disarm.
        while True:
            p = sample(c, key)
            before(c, "D")
            if relative(c)[0] > 0.125 or abs(v.xyz[2] - c.field["deck_height"]) > 0.045:
                raise RuntimeError("deck slip")
            if v.on_ground and not v.armed:
                break
            if p["elapsed"] - c.extra["touch_s"] > 8:
                raise RuntimeError("PX4 deck landing timeout")
        c.event("on_deck", elapsed=p["elapsed"])
    elif key == "ride":
        start = c.deck["t"]
        while True:
            p = sample(c, key)
            if not contact(c) or v.armed:
                raise RuntimeError("unstable ride")
            if p["t"] - start >= c.field["ride_seconds"] + 0.25:
                c.extra["ride_s"] = p["t"] - start
                c.event("ride_complete", seconds=p["t"] - start)
                return
    elif key == "relaunch":
        wait_relaunch(c)
        v.deck_relaunch = True
        try:
            v.takeoff()
        finally:
            v.deck_relaunch = False
        while True:
            p = sample(c, key)
            follow(c, h)
            if abs(v.xyz[2] - h) < 0.08 and abs(v.vel[2]) < 0.10:
                break
            if v.xyz[2] < 0.16:
                raise RuntimeError("left deck before lift")
        c.event("restored", height=v.xyz[2])
    elif key == "await_lap":
        # The vehicle has disarmed. A delayed simulator frame cannot certify the lap.
        stale_since = None
        while True:
            try:
                p = sample(c, key)
                stale_since = None
            except StaleGazeboPose:
                now = time.monotonic()
                if v.armed or not v.landed or not v.on_ground:
                    raise
                if stale_since is None:
                    stale_since = now
                    c.event("waiting_fresh_pose")
                if now - stale_since >= 2.0:
                    raise
                time.sleep(0.04)
                continue
            if (
                p["d"] >= c.field["course"]["end"]
                and math.hypot(p["vx"], p["vy"]) < 0.001
            ):
                break
        if c.task["goal"] == "delivery":
            x, y, z = p["parcel"]
            radius = math.hypot(x - p["x"], y - p["y"])
            if abs(z - 0.248) > 0.015 or radius > 0.15:
                raise RuntimeError("parcel left ring")
            c.extra["final_parcel_m"] = radius
        c.extra["lap_s"] = p["elapsed"]
        c.event("lap", elapsed=p["elapsed"])
    else:
        raise ValueError(key)

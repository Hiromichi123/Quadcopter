"""Position primitives backed exclusively by an isolated Gazebo / PX4 instance."""

import math
import threading
import time

import px4_mavlink as mav
from gazebo_vehicle import GazeboVehicle, StaleGazeboPose
from quad_flight import FlightSystem


def angle(a):
    return math.remainder(a, 2 * math.pi)


class Iris(GazeboVehicle):
    def takeoff(self):
        # The contact solver may briefly report nonzero velocity on the ground.
        def ready():
            self.read()
            return self.landed

        self._wait(ready, 2, "stable launch surface")
        super().takeoff()

    deck_relaunch = False

    def read(self):
        super().read()
        if (
            self.deck_relaunch
            and self.on_ground
            and not self.armed
            and abs(self.xyz[2] - 0.23) < 0.015
            and math.hypot(*self.vel) < 0.25
        ):
            self.landed = True

    def _stick(self):
        stick = mav.MAVLink(self, srcSystem=245, srcComponent=191)
        enabled = False
        origin = None
        last = 0
        while not self.stop.wait(0.025):
            # Virtual lab tracking system. Never forwarded to a physical flight controller.
            try:
                stamp, t, x, y, z, yaw, _, _, _, r, p = map(
                    float, (self.directory / "pose").read_text().split()
                )
                if origin is None:
                    origin = (x, y, z)
                if t > last and time.monotonic() - stamp < 0.2:
                    stick.vision_position_estimate_send(
                        round(t * 1e6),
                        y - origin[1],
                        x - origin[0],
                        origin[2] - z,
                        r,
                        -p,
                        math.pi / 2 - yaw,
                    )
                    last = t
            except (ValueError, OSError):
                continue
            enabled = enabled or self.stream
            if enabled:
                stick.manual_control_send(self.target, 0, 0, 500, 0, 0)

    def _pump(self):
        pad = threading.Thread(target=self._stick, daemon=True)
        pad.start()
        try:
            super()._pump()
        finally:
            self.stop.set()
            pad.join(1)


class Pilot:
    def __init__(self, vehicle, field, record):
        self.v = vehicle
        self.field = field
        self.record = record
        self.next = 0.0
        self.deadline = math.inf
        self.latest = None
        self.nav = FlightSystem(
            kp=2.0, kd=0.52, horizontal=0.8, vertical=0.68, yaw_gain=2.7, angular=1.8
        )

    def sample(self, phase):
        time.sleep(max(0, self.next - time.monotonic()))
        self.next = time.monotonic() + 0.04
        v = self.v
        v.read()
        t = v.timestamp * 1e-9
        x, y, z = v.xyz
        w, h = self.field["size"]
        if not (0.26 < x < w - 0.26 and 0.26 < y < h - 0.26 and -0.10 < z < 2.22):
            raise RuntimeError("outside field")
        for a, b, c in self.field.get("racks", []):
            if abs(x - a) < 0.31 and b - 0.31 < y < c + 0.31:
                raise RuntimeError("rack clearance")
        self.latest = dict(
            t=t,
            xyz=v.xyz,
            rpy=[v.roll, v.pitch, v.yaw],
            vel=v.vel,
            phase=phase,
            armed=v.armed,
            landed=v.landed,
        )
        self.record(self.latest)
        if t > self.deadline:
            raise TimeoutError(phase)
        return t

    def goto(self, point, phase="transit", tol=0.075, hold=0.0, timeout=12):
        v = self.v
        begin = self.sample(phase)
        stable = None
        launch = phase == "takeoff"
        if launch:
            timeout = 24
        now = time.monotonic_ns()
        (self.nav.takeoff if launch else self.nav.maintain)(point, timeout, now)
        while True:
            t = self.sample(phase)
            now = time.monotonic_ns()
            done, _, cmd = self.nav.tick((*v.xyz, v.yaw), v.vel, v.received_ns, now)
            v.velocity(*cmd)
            if launch:
                if done:
                    return
            else:
                good = (
                    math.dist(point[:3], v.xyz) < tol
                    and abs(angle(v.yaw - point[3])) < 0.045
                    and math.hypot(*v.vel) < 0.12
                )
                stable = (stable if stable != None else t) if good else None
                if stable != None and t - stable >= hold:
                    return
            if t - begin > timeout:
                raise TimeoutError(phase + str(v.xyz))

    def land(self):
        v = self.v
        v.land(9)
        # PX4 already acknowledged AUTO.LAND. Only observe, never resume offboard.
        expired_since = None
        for _ in range(650):
            try:
                self.sample("land")
                if v.landed and abs(v.xyz[2]) < 0.07:
                    v.release()
                    return
                expired_since = None
            except StaleGazeboPose:
                now = time.monotonic()
                if expired_since is None:
                    expired_since = now
                if now - expired_since >= 2.0:
                    raise
        raise RuntimeError("no confirmation of landing")

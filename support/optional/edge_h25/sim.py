"""Host process. Only a fresh, private NUEDC 2025 PX4 SITL instance is accepted."""

import base64
import contextlib
import json
import math
import os
import select
import shutil
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path("/workspace/Quadcopter")
sys.path[:0] = [
    str(ROOT / "support/optional" / name)
    for name in ("jxg_web_server/simulation", "airsim")
] + ["/artifacts/px4"]
import px4_mavlink as mav
from gazebo_vehicle import GazeboVehicle, StaleGazeboPose
from routes import plan as reference_plan
from server import HERE, Service, Session
from station import draw
from station_io import StationWriter, apply_velocity
from lio_recovery import (
    check_age,
    LateEstimate,
    recover,
    next_sample,
    check_control_interval,
    tick_delay,
    reply_deadline,
)

out = Path("/artifacts/edge-h25") / sys.argv[1]
out.mkdir(exist_ok=False, parents=True)
# Some Docker / xvfb wrappers merge stderr into stdout. Reserve a separate
# descriptor for the wire and keep all Python and native diagnostics on disk.
wire = os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1)
diag = (out / "simulation.log").open("w", buffering=1)
os.dup2(diag.fileno(), 1)
os.dup2(diag.fileno(), 2)
timed = os.getenv("H25_LIO_TEST", "off") != "off"
stream = None if timed else (out / "ground.jsonl").open("w", buffering=1)
cfg = json.loads(Path(__file__).with_name("field.json").read_text())


class IrisSITL(GazeboVehicle):
    """Supply the neutral, virtual gamepad expected by this SITL image (COM_RC_IN_MODE=1)."""

    def _gamepad(self):
        # The virtual joystick has its own component/encoder. Keep it neutral even
        # after velocity streaming ends during the AUTO.LAND handover.
        stick = mav.MAVLink(self, srcSystem=245, srcComponent=191)
        last_t = -1
        active = False
        while not self.stop.wait(0.018):
            try:
                active = active or self.stream
                if active:
                    stick.manual_control_send(self.target, 0, 0, 500, 0, 0)
                try:
                    nav = estimate(self, for_ekf=True)
                except (FileNotFoundError, RuntimeError, AttributeError):
                    continue
                if nav["t"] <= last_t:
                    continue
                last_t = nav["t"]
                x, y, z = nav["xyz"]
                roll, pitch, yaw = nav["rpy"]
                # ENU / FLU -> local NED / FRD, with the launch mark as origin.
                stick.vision_position_estimate_send(
                    round(last_t * 1e6),
                    y - 0.5,
                    x - 4.5,
                    -z,
                    roll,
                    -pitch,
                    math.pi / 2 - yaw,
                )
            except OSError as exc:
                self.error = str(exc)
                return

    def _pump(self):
        pad = threading.Thread(target=self._gamepad, daemon=True)
        pad.start()
        try:
            super()._pump()
        finally:
            self.stop.set()
            pad.join(1)


def send(**obj):
    print(
        json.dumps(obj, allow_nan=False, separators=(",", ":")), file=wire, flush=True
    )


def receive(timeout=3):
    if not select.select([sys.stdin], [], [], timeout)[0]:
        raise TimeoutError("edge timeout")
    line = sys.stdin.readline(65536)
    if not line:
        raise EOFError("edge disconnected")
    return json.loads(line)


def state(v):
    return dict(
        t=v.timestamp * 1e-9,
        wall=time.time(),
        xyz=v.xyz,
        vel=v.vel,
        rpy=[v.roll, v.pitch, v.yaw],
        z=v.xyz[2] + v.ground,
        armed=v.armed,
        mode=v.mode,
        landed=v.landed,
    )


nav_source = out.with_suffix(".estimate")


def estimate(v, for_ekf=False):
    """Field registration is a measured launch mark, never Gazebo ground truth."""
    line = nav_source.read_text().split()
    if len(line) != 12 or line[0] != "LIO":
        raise ValueError("invalid AGX state")
    values = list(map(float, line[1:]))
    if not all(map(math.isfinite, values)):
        raise ValueError("nonfinite LIO state")
    t, correction, x, y, z, vx, vy, vz, r, p, a = values
    # Same simulation time on both channels. Reject stale transport or stale SLAM.
    age = check_age(v.timestamp * 1e-9, t, correction, for_ekf)
    return dict(
        t=t,
        correction=correction,
        age=age,
        xyz=[x + 4.5, y + 0.5, z],
        rpy=[r, p, a],
        vel=[vx, vy, vz],
        z=z + 0.053,
        source="point_lio",
    )


def measured(v, nav):
    return dict(nav, armed=v.armed, mode=v.mode, landed=v.landed)


def wait_for_lio(v):
    end = time.monotonic() + 28
    samples = 0
    while time.monotonic() < end:
        time.sleep(0.04)
        v.read()
        try:
            nav = estimate(v)
        except (FileNotFoundError, RuntimeError):
            samples = 0
            continue
        if (
            math.dist(nav["xyz"], (4.5, 0.5, 0)) > 0.08
            or abs(nav["rpy"][2]) > 0.05
            or math.hypot(*nav["vel"]) > 0.20
        ):
            raise RuntimeError("Unstable Point-LIO origin")
        samples += 1
        if samples >= 65:
            return
    raise TimeoutError("Point-LIO did not stabilize, refusing to arm")


def stationary_check(v):
    start = time.monotonic()
    while time.monotonic() - start < 8:
        v.read()
        if v.armed:
            raise RuntimeError("expected disarmed")
        print(
            json.dumps(dict(state(v), phase="stationary", lio=estimate(v))), file=stream
        )
        time.sleep(0.04)
    print("Static LIO check finished", flush=True)


def landing(v, station=None):
    v.land(8)
    until = time.monotonic() + 35
    rejected = 0
    while time.monotonic() < until:
        try:
            v.read()
        except StaleGazeboPose as exc:
            # AUTO.LAND has taken over. Remain a passive observer and never
            # use a stale frame as proof of landing or automatic disarm.
            if not rejected:
                print("landing awaiting fresh telemetry", exc, flush=True)
            rejected += 1
            time.sleep(0.04)
            continue
        try:
            nav = estimate(v)
        except (OSError, RuntimeError, ValueError):
            nav = None
        final = v.landed and abs(v.xyz[2]) < 0.06
        observation = dict(state(v), phase="auto_land", lio=nav)
        if station is not None:
            station.record(observation, refresh=final)
        else:
            print(json.dumps(observation), file=stream)
        if final:
            v.release()
            return
        time.sleep(0.04)
    raise RuntimeError("landing not confirmed")


def fresh_pose(v, inject=False):
    """Never use rejected poses. Brake while waiting; persistent fault triggers the landing path."""
    start = time.monotonic()
    if inject:
        # Synthetic gap at the simulation reader only. No changes to physics or PX4.
        time.sleep(0.32)
    rejected = 0
    previous = v.timestamp
    while True:
        try:
            if inject and time.monotonic() - start < 0.52:
                raise StaleGazeboPose("injected pose gap")
            v.read()
            if rejected:
                if time.monotonic() - start >= 1:
                    raise TimeoutError("SITL pose did not recover")
                if (
                    v.timestamp <= previous
                    or time.monotonic() - v.received_ns * 1e-9 > 0.08
                ):
                    time.sleep(0.015)
                    continue
                # Two distinct recent observations must agree before passing control back.
                previous = v.timestamp
                previous_xyz = v.xyz
                time.sleep(0.035)
                v.read()
                if (
                    v.timestamp <= previous
                    or time.monotonic() - v.received_ns * 1e-9 > 0.08
                    or math.dist(v.xyz, previous_xyz) > 0.06
                ):
                    continue
                duration = time.monotonic() - start
                if duration >= 1:
                    raise TimeoutError("SITL pose pair arrived after recovery deadline")
                print(
                    "pose resumed",
                    round(duration, 3),
                    "seconds",
                    rejected,
                    "rejections",
                    flush=True,
                )
                return round(duration, 4)
            return None
        except StaleGazeboPose as exc:
            v.brake()
            if not rejected:
                print(
                    "pose rejected, braking",
                    "injected" if inject else "observed",
                    str(exc),
                    flush=True,
                )
            rejected += 1
            if time.monotonic() - start >= 1.0:
                raise
            time.sleep(0.015)


def encode_frame(raw, seq, stamp, nav):
    image = cv2.rotate(
        cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR), cv2.ROTATE_180
    )
    ok, png = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not ok:
        raise RuntimeError("cannot encode down image")
    data = png.tobytes()
    (out / f"{seq}.png").write_bytes(data)
    x, y, _ = nav["xyz"]
    roll, pitch, yaw = nav["rpy"]
    return dict(
        png=base64.b64encode(data).decode(),
        capture=seq,
        image_stamp=stamp,
        exposure=[x, y, nav["z"], yaw, roll, pitch],
    )


def drive(v, station):
    with ThreadPoolExecutor(max_workers=1) as worker:
        try:
            run_survey(v, worker, station)
        except BaseException:
            v.brake()
            raise


def guard_bounds(xyz):
    x, y, h = xyz
    if not (0.25 < x < 4.75 and 0.25 < y < 3.75 and -0.06 < h < 1.55) or (
        1.25 <= x <= 2.75 and 1.25 <= y <= 1.75
    ):
        raise RuntimeError("SITL limit")


def run_survey(v, worker, station):
    timing = os.getenv("H25_LIO_TEST", "off")
    if timing != "off" and (
        timing not in {"guard", "short", "long"}
        or os.getenv("H25_SITL_RAM") != "1"
        or Path(__file__).parent.name != out.name + "-host"
        or not hasattr(nav_source, "hold_once")
        or os.getenv("EDGE_TEST_POSE_GAP") == "1"
    ):
        raise ValueError("navigation experiment outside private SITL fixture")
    disturb = timing in {"short", "long"}
    control_time = previous_nav = None
    phase = "takeoff"
    send(ready=True, kind="Gazebo-Iris-SITL", start=measured(v, estimate(v)))
    cmd = receive(150)
    if cmd.get("op") != "start" or cmd["plan"]["axis"] not in ("rows", "cols"):
        raise ValueError("bad plan")
    if cmd["blocked"] != cfg["blocked"]:
        raise ValueError("wrong map")
    if cmd["plan"] != reference_plan(cfg, cmd["plan"]["axis"]):
        raise ValueError("inconsistent simulation route")
    (out / "route.json").write_text(json.dumps(cmd["plan"]))
    print("Plan", cmd["plan"]["axis"], cmd["plan"]["length"], flush=True)
    plan = cmd["plan"]
    cells, track = {}, []
    draw(out, plan, cfg["blocked"], cells, track)
    if station is not None:
        station.start(plan, cfg["blocked"])
    v.takeoff()
    start = time.monotonic()
    picture = False
    pending = None
    last = 0
    injection_pending = os.getenv("EDGE_TEST_POSE_GAP") == "1"
    for i in range(20000):
        # A recovery can consume hundreds of milliseconds. Start the next
        # 25 Hz period at the accepted observation, never before the brake.
        anchor = control_time if timing != "off" else None
        time.sleep(tick_delay(last, anchor, time.monotonic()))
        last = time.monotonic()
        if station is not None:
            station.check()
        inject = injection_pending and len(cells) >= 5
        resumed = fresh_pose(v, inject)
        if inject:
            injection_pending = False
        guard_bounds(v.xyz)
        previous_control = control_time
        recovery = None
        wait_s = 0.0
        try:
            nav = estimate(v)
            if timing != "off":
                nav, wait_s = next_sample(
                    v,
                    nav,
                    previous_nav,
                    estimate,
                    guard_bounds,
                    descent_control=previous_control
                    if (
                        phase == "descent"
                        and resumed is None
                        and not picture
                        and pending is None
                    )
                    else None,
                )
                if resumed is None:
                    check_control_interval(previous_control, time.monotonic(), nav["t"])
        except LateEstimate as exc:
            v.brake()
            print("Point-LIO brake", str(exc), flush=True)
            if (
                timing == "off"
                or resumed is not None
                or control_time is None
                or phase not in {"scan", "aim", "transit", "approach"}
                or picture
                or pending is not None
                or (previous_nav is not None and exc.stamp < previous_nav)
            ):
                raise
            nav, recovery = recover(v, estimate, exc, control_time, guard_bounds)
            resumed = recovery["gap"]
            print("Point-LIO fresh pair", json.dumps(recovery), flush=True)
        control_time = time.monotonic()
        previous_nav = nav["t"]
        truth = state(v)
        msg = measured(v, nav)
        if resumed is not None:
            msg["pose_gap"] = resumed
        if control_time - start > 560:
            raise RuntimeError("SITL time limit")
        if picture:
            if pending is not None:
                raise RuntimeError("only one frame in flight")
            # Gazebo publishes by atomic rename. Read the timestamp and pixels from one inode.
            with (v.directory / "down.ppm").open("rb") as file:
                stamp = os.fstat(file.fileno()).st_mtime_ns
                if time.time_ns() - stamp > 1_000_000_000:
                    raise RuntimeError("stale Gazebo image")
                raw = file.read()
            pending = worker.submit(encode_frame, raw, i, stamp, nav)
        if pending is not None and pending.done():
            msg.update(pending.result())
            msg["frame_ms"] = round((time.time_ns() - msg["image_stamp"]) / 1e6, 2)
            pending = None
        if timing != "off":
            msg["probe_dt"] = True
            reply_deadline(control_time, time.monotonic())
        sending = time.monotonic()
        send(seq=i, **msg)
        msg.pop("png", None)
        try:
            cmd = receive(
                reply_deadline(control_time, time.monotonic()) if timing != "off" else 3
            )
        except (TimeoutError, EOFError) as exc:
            v.brake()
            print(
                "SITL command missing",
                dict(
                    seq=i,
                    sim_t=nav["t"],
                    elapsed=time.monotonic() - sending,
                    reason=str(exc),
                ),
                flush=True,
            )
            raise
        reply = time.monotonic()
        if timing != "off" and cmd.get("op") == "velocity":
            reply_deadline(control_time, reply)
        if cmd["seq"] != i:
            raise RuntimeError("desync")
        # Only the local evaluator receives physics truth.
        msg = dict(
            truth,
            lio=nav,
            **{
                k: msg[k]
                for k in ("frame_ms", "capture", "image_stamp", "pose_gap")
                if k in msg
            },
        )
        msg.update(
            seq=i,
            ms=round((time.monotonic() - last) * 1000, 2),
            camera=picture,
            image_sent="capture" in msg,
            **cmd["meta"],
        )
        if timing != "off":
            msg["exchange_ms"] = round((reply - sending) * 1000, 3)
            msg["prepare_ms"] = round((sending - control_time) * 1000, 3)
            if previous_control is not None:
                msg["control_interval_ms"] = round(
                    (control_time - previous_control) * 1000, 3
                )
        if wait_s:
            msg["lio_wait_ms"] = round(1000 * wait_s, 3)
        if recovery is not None:
            msg["lio_recovery"] = recovery
        phase = msg["phase"]
        if "cell" in msg:
            cells[msg["cell"]] = msg["objects"]
        refresh = "cell" in msg or i % 50 == 0 or cmd["op"] == "land"
        if station is None:
            print(json.dumps(msg, ensure_ascii=False), file=stream)
            track.append(nav["xyz"][:2])
            if refresh:
                draw(out, plan, cfg["blocked"], cells, track)
            if "cell" in msg:
                print(
                    "observation",
                    msg["cell"],
                    msg.get("objects"),
                    round(msg["t"], 2),
                    flush=True,
                )
        if cmd["op"] == "land":
            if station is not None:
                station.record(
                    dict(
                        msg,
                        command="land",
                        sample_ns=round(control_time * 1e9),
                        reply_ns=round(reply * 1e9),
                    ),
                    refresh=True,
                )
            landing(v, station)
            if station is not None:
                station.close()
            else:
                track.append(estimate(v)["xyz"][:2])
                draw(out, plan, cfg["blocked"], cells, track)
            send(done=True, final=measured(v, estimate(v)))
            return
        if cmd["op"] != "velocity":
            raise ValueError("command")
        vx, vy, vz, rate = cmd["v"]
        if not (
            abs(vx) <= 0.85 and abs(vy) <= 0.85 and abs(vz) <= 0.61 and abs(rate) <= 1.0
        ):
            raise ValueError("invalid simulation speed")
        if station is not None:
            station.check()
            stamps = apply_velocity(v, cmd["v"], control_time, reply)
            station.record(dict(msg, command="velocity", **stamps), refresh=refresh)
        else:
            v.velocity(vx, vy, vz, rate)
        picture = cmd.get("camera", False)
        if (
            disturb
            and len(cells) >= 5
            and "cell" in msg
            and not msg["objects"]
            and phase == "scan"
            and not picture
            and pending is None
        ):
            duration = nav_source.hold_once(timing)
            disturb = False
            print("SITL navigation hold", duration, "ms", nav["t"], flush=True)
    raise TimeoutError("step budget")


def main():
    args = SimpleNamespace(
        bridge=str(ROOT / "build/gazebo-web/bridge"), world_dir=[], model_dir=[]
    )
    service = Service(args)
    fixture = Path(__file__).parent.name == out.name + "-host"
    slow = os.getenv("H25_SLOW_STATION", "0")
    if (
        slow not in {"0", "1"}
        or (slow == "1" and (not fixture or os.getenv("H25_LIO_TEST") != "guard"))
        or (timed and os.getenv("QUAD_STATIONARY") == "1")
    ):
        raise ValueError("invalid private SITL output test")
    slow = slow == "1"
    if fixture:
        service.env["QUAD_SURVEY_RUN"] = out.name
        # Only the disposable simulator working tree and live sensor files
        # use shared memory. Persist the log, snapshots and ULog on the host.
        if os.getenv("H25_SITL_RAM") == "1":
            if shutil.disk_usage("/dev/shm").free < 512 * 1024**2:
                raise RuntimeError("insufficient space for private SITL session")
            tempfile.tempdir = "/dev/shm"
    with contextlib.closing(Session(service, HERE / "worlds/nuedc_2025.world")) as s:
        try:
            if fixture:
                print("SITL transient directory", s.directory, flush=True)
                shutil.copytree(s.directory / "survey", out / "survey")
                shutil.copy(s.directory / "scene.world", out)
            for _ in range(100):
                if s.flight.status()["ready"]:
                    break
                time.sleep(0.25)
            else:
                raise RuntimeError(s.flight.status())
            os.environ["QUAD_SITL_INSTANCE"] = str(s.flight.instance)
            time.sleep(5)
            with (
                contextlib.closing(IrisSITL(s.directory)) as v,
                contextlib.ExitStack() as cleanup,
            ):
                station = None
                if timed:
                    station = StationWriter(out, draw, slow=slow)
                    cleanup.callback(station.close)
                try:
                    wait_for_lio(v)
                    if os.getenv("QUAD_STATIONARY") == "1":
                        stationary_check(v)
                    else:
                        drive(v, station)
                finally:
                    if v.armed:
                        landing(
                            v,
                            station if station and station.thread is not None else None,
                        )
        finally:
            for f in ("px4.log", "server.log"):
                if (s.directory / f).is_file():
                    shutil.copy(s.directory / f, out / f)
            for f in s.directory.glob("log/*/*.ulg"):
                shutil.copy(f, out)


if __name__ == "__main__":
    if (
        os.getenv("H25_SITL_RAM") == "1"
        and Path(__file__).parent.name == out.name + "-host"
    ):
        from lio_channel import Latest

        with contextlib.closing(
            Latest(out.with_suffix(".nav"), out / "lio-received.csv")
        ) as nav_source:
            main()
    else:
        main()

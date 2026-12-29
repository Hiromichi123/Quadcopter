"""Stationary acquisition in an isolated graph. No FCU or vehicle control nodes."""

import csv
import json
import math
import os
import signal
import subprocess
import time
from contextlib import ExitStack

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu


def launch(stack, out, name, args):
    log = stack.enter_context((out / (name + ".log")).open("wb"))
    proc = subprocess.Popen(
        [str(a) for a in args],
        cwd=out,
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )

    def finish():
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            if proc.poll() is not None:
                break
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                continue

    stack.callback(finish)
    return proc


def stamp(m):
    t = m.header.stamp
    return t.sec * 1_000_000_000 + t.nanosec


def vector(v):
    return v.x, v.y, v.z


def pose(p):
    q = p.orientation
    values = (*vector(p.position), q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, values)) or abs(math.hypot(*values[3:]) - 1) > 0.01:
        raise ValueError("invalid pose")
    return values


def compare(a, b, arm):
    # Independently check the compiled transform with a rotation matrix.
    x, y, z, w = a[3:]
    v = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    rot = np.eye(3) + 2 * (w * v + v @ v) / np.dot(a[3:], a[3:])
    return np.linalg.norm(a[:3] - rot @ arm - b[:3]) < 1e-5 and abs(abs(np.dot(a[3:], b[3:])) - 1.0) < 0.01


def inspect_stream(data, nsec, duration):
    if len(data) < 2:
        return {"frames": len(data), "ok": False}
    t = np.asarray(data, dtype=np.int64)
    delta = np.diff(t) / 1e9
    hz = len(t) / duration
    lo, hi = (160, 240) if nsec == "imu" else (40, 60)
    gap = 0.1 if nsec == "imu" else 0.2
    return {
        "frames": len(t),
        "hz": round(hz, 2),
        "max_receive_gap_ms": round(float(delta.max()) * 1000, 2),
        "ok": bool(lo <= hz <= hi and delta.max() <= gap),
    }


class Monitor:
    def __init__(self, stack, node, topics, out):
        self.node, self.topics = node, topics
        self.start = None
        self.times = {k: [] for k in topics}
        self.last_stamp = {}
        self.samples = {"odom": {}, "preview": {}}
        self.gravity, self.spin, self.imu_times = [], [], []
        self.point_counts = []
        self.raw = []
        self.logs = {}
        for key, typ, names in [
            ("cloud", CustomMsg, "points"),
            ("imu", Imu, "ax_g ay_g az_g wx wy wz"),
            ("odom", Odometry, "x y z qx qy qz qw"),
            ("preview", PoseStamped, "x y z qx qy qz qw"),
        ]:
            f = stack.enter_context((out / (key + ".csv")).open("w"))
            self.logs[key] = csv.writer(f)
            self.logs[key].writerow(["receive_monotonic_ns", "sensor_ns", *names.split()])
            node.create_subscription(
                typ,
                topics[key],
                self.callback(key),
                QoSProfile(depth=64 if key == "imu" else 16, reliability=ReliabilityPolicy.BEST_EFFORT),
                raw=(key == "cloud"),
            )

    def callback(self, key):
        def receive(msg):
            now = time.monotonic_ns()
            if self.start is None:
                return
            self.times[key].append(now)
            if key == "cloud":
                # Count raw DDS messages at frame rate, decode only one per second.
                if len(self.times[key]) % 50 != 1:
                    return
                self.raw.append((now, msg))
                return
            elif key == "imu":
                a, w = vector(msg.linear_acceleration), vector(msg.angular_velocity)
                if not all(map(math.isfinite, a + w)):
                    raise ValueError("invalid IMU")
                self.gravity.append(math.hypot(*a))
                self.spin.append(math.hypot(*w))
                self.imu_times.append(stamp(msg))
                values = a + w
            else:
                if key == "odom" and (msg.header.frame_id, msg.child_frame_id) != ("camera_init", "body"):
                    raise ValueError("unexpected Point-LIO frames")
                if key == "preview" and msg.header.frame_id != "map":
                    raise ValueError("unexpected pose frame")
                values = pose(msg.pose.pose if key == "odom" else msg.pose)
                self.samples[key][stamp(msg)] = values
            ns = stamp(msg)
            if ns <= self.last_stamp.get(key, 0):
                raise ValueError(key + " non-increasing sensor clock")
            self.last_stamp[key] = ns
            self.logs[key].writerow([now, ns, *values])

        return receive

    def check(self, seconds, arm):
        streams = {k: inspect_stream(v, k, seconds) for k, v in self.times.items()}
        issues = [k + " missing, interrupted or off-rate" for k, v in streams.items() if not v["ok"]]
        end = time.monotonic_ns()
        for k, t in self.times.items():
            if t and max(t[0] - self.start, end - t[-1]) > 200_000_000:
                issues.append(k + " start or end gap")
        for k in ("imu", "odom", "preview"):
            stamps = self.imu_times if k == "imu" else list(self.samples[k])
            if len(stamps) > 1:
                elapsed = (stamps[-1] - stamps[0]) / 1e9
                streams[k]["sensor_elapsed_s"] = round(elapsed, 4)
                intervals = np.diff(stamps)
                nominal = 5_000_000 if k == "imu" else 20_000_000
                streams[k]["max_sensor_gap_ms"] = round(float(intervals.max()) / 1e6, 3)
                streams[k]["gaps_over_1_5_periods"] = int(np.count_nonzero(intervals > 1.5 * nominal))
                if abs(elapsed - seconds) > max(0.2, seconds * 0.03) or intervals.max() > 200_000_000:
                    issues.append(k + " sensor time gap or scale")
        # Python conversion of thousands of CustomPoints can starve the 200 Hz IMU.
        # Deserialize the sparse samples only after the timed window has closed.
        last = 0
        for now, packet in self.raw:
            scan = deserialize_message(packet, CustomMsg)
            if (
                scan.point_num != len(scan.points)
                or scan.point_num < 100
                or stamp(scan) != scan.timebase
                or stamp(scan) <= last
            ):
                issues.append("invalid Livox sample or clock")
                break
            last = stamp(scan)
            self.point_counts.append(scan.point_num)
            self.logs["cloud"].writerow([now, last, scan.point_num])
        stats = {"streams": streams, "issues": issues, "sampled_points": self.point_counts}
        odom, out = self.samples["odom"], self.samples["preview"]
        common = sorted(odom.keys() & out.keys())
        if not common or not self.gravity or not self.point_counts:
            issues.append("incomplete observation")
            return stats
        if len(common) < 0.98 * max(len(out), len(odom)) or not all(
            compare(odom[t], out[t], arm) for t in common
        ):
            issues.append("bridge timestamp or pose mismatch")
        if abs(self.last_stamp["imu"] - self.last_stamp["odom"]) > 200_000_000:
            issues.append("IMU and odometry out of sync")
        xyzq = np.asarray([out[t] for t in common])
        drift = np.linalg.norm(xyzq[:, :3] - xyzq[:25, :3].mean(axis=0), axis=1)
        x, y, z, w = xyzq[:, 3:].T
        yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        yaw_range = math.degrees(float(np.ptp(yaw)))
        stats.update(
            matched=len(common),
            drift_peak_m=round(float(max(drift)), 6),
            yaw_span_deg=round(yaw_range, 4),
            gravity_g=round(float(np.mean(self.gravity)), 4),
            gyro_p95_rad_s=round(float(np.percentile(self.spin, 95)), 5),
        )
        if max(drift) > 0.05 or yaw_range > 3:
            issues.append("excess stationary drift")
        if not 0.9 <= stats["gravity_g"] <= 1.1 or stats["gyro_p95_rad_s"] > 0.1:
            issues.append("IMU units or motion")
        return stats


def run(out, cfg, paths, synthetic, seconds, bag):
    ns = "/fixture" if synthetic else "/drone"
    topics = {
        "cloud": ns + "/livox/lidar",
        "imu": ns + "/livox/imu",
        "odom": ns + "/aft_mapped_to_init",
        "preview": "/bench/vision_pose",
    }
    arm = [0.011, 0.02329, 0.063] if synthetic else cfg["base_to_imu_m"]
    offset = arm or [0.0, 0.0, 0.0]
    if (
        os.environ["ROS_DOMAIN_ID"] != ("65" if synthetic else "64")
        or os.environ["ROS_LOCALHOST_ONLY"] != "1"
    ):
        raise ValueError("unexpected DDS isolation settings")
    with ExitStack() as stack:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node("quad_stationary_check")
        stack.callback(node.destroy_node)
        monitor = Monitor(stack, node, topics, out)
        time.sleep(1.0)
        if any(node.count_publishers(t) for t in topics.values()):
            raise RuntimeError("topic already in use")
        remaps = ["-r", "/livox/lidar:=" + topics["cloud"], "-r", "/livox/imu:=" + topics["imu"]]
        jobs = {
            "bridge": [
                paths["preview_bridge"],
                "--ros-args",
                "-p",
                "real_robot_odom_topic:=" + topics["odom"],
                "-p",
                "vision_pose_topic:=" + topics["preview"],
                "-p",
                "use_odom_stamp:=true",
                "-p",
                "base_to_imu_m:=" + json.dumps(offset),
            ],
            "mapping": [
                paths["mapping"],
                "--ros-args",
                "--params-file",
                paths["mapping_yaml"],
                *remaps,
                "-r",
                "/aft_mapped_to_init:=" + topics["odom"],
                "-p",
                "mapping.lidar_time_inte:=0.02",
                "-p",
                "publish.path_en:=false",
                "-p",
                "publish.scan_publish_en:=false",
                "-p",
                "publish.tf_send_en:=false",
            ],
        }
        if bag:
            jobs["recorder"] = ["ros2", "bag", "record", "-o", "bag", *topics.values()]
        jobs["sensor"] = (
            [paths["fixture"]]
            if synthetic
            else [
                paths["livox"],
                "--ros-args",
                *remaps,
                "-p",
                "xfer_format:=1",
                "-p",
                "multi_topic:=0",
                "-p",
                "data_src:=0",
                "-p",
                "publish_freq:=50.0",
                "-p",
                "output_data_type:=0",
                "-p",
                "frame_id:=livox_frame",
                "-p",
                "user_config_path:=" + str(paths["livox_json"]),
            ]
        )
        (out / "processes.json").write_text(json.dumps(jobs, default=str, indent=2))
        processes = {name: launch(stack, out, name, args) for name, args in jobs.items()}
        warmup = time.monotonic() + (4 if synthetic else 10)
        finish = warmup + seconds
        while time.monotonic() < finish:
            if monitor.start is None and time.monotonic() >= warmup:
                monitor.start = time.monotonic_ns()
            rclpy.spin_once(node, timeout_sec=0.04)
            for name, proc in processes.items():
                if proc.poll() is not None:
                    raise RuntimeError(name + " exited; check its log")
        result = monitor.check(seconds, offset)
        for k, t in topics.items():
            if node.count_publishers(t) != 1:
                result["issues"].append(k + " publisher count != 1")
        if any(t.startswith("/mavros/") for t, _ in node.get_topic_names_and_types()):
            result["issues"].append("unexpected MAVROS in isolated domain")
        result.update(
            topics=topics,
            sensor="fixture" if synthetic else "MID360",
            reference="base" if arm is not None else "IMU (mount unmeasured)",
        )
    if bag:
        import yaml

        metadata = yaml.safe_load((out / "bag/metadata.yaml").read_text())["rosbag2_bagfile_information"]
        recorded = {
            t["topic_metadata"]["name"]: t["message_count"] for t in metadata["topics_with_message_count"]
        }
        if not all(recorded.get(t, 0) > 0 for t in topics.values()):
            result["issues"].append("incomplete bag")
        result["bag_messages"] = recorded
    return result

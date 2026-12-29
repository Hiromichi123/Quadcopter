"""Offline diagnostics in ROS domain 66, using a PTY and generated odometry."""

import csv
import fcntl
import math
import os
import select
import tempfile
import termios
import threading
import time
import unittest
from contextlib import ExitStack
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

import equipment
import lidar
from main import paths

# Test-only MAVLink 2 heartbeat captures from the ROS Humble common.xml headers.
# PX4 disarmed (3 seq values), another system, and armed.
PACKETS = [
    bytes.fromhex(f)
    for f in (
        "fd09000000010100000000000000020c000303b331",
        "fd09000001010100000000000000020c000303a3bf",
        "fd09000002010100000000000000020c0003038225",
        "fd09000003090100000000000000020c000303e0fa",
        "fd09000004010100000000000000020c800303bf34",
    )
]


class BenchChecks(unittest.TestCase):
    def decode(self, packets):
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        fd = os.open(os.ttyname(slave), os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        self.addCleanup(os.close, fd)
        self.assertEqual(fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE, os.O_RDONLY)
        before = termios.tcgetattr(slave)

        def feed():
            for packet in packets:
                time.sleep(0.43)
                os.write(master, packet)

        writer = threading.Thread(target=feed)
        writer.start()
        result = equipment.inspect_fd(fd, 57600, paths()["heartbeat"], 1)
        writer.join()
        self.assertFalse(select.select([master], [], [], 0.05)[0], "unexpected serial output")
        self.assertEqual(before, termios.tcgetattr(slave))
        return result

    def test_passive_heartbeat(self):
        report = self.decode(PACKETS[:3])
        self.assertEqual(report["issues"], [])
        self.assertEqual(len(report["lines"]), 3)

    def test_different_system(self):
        self.assertTrue(self.decode([PACKETS[3]])["issues"])

    def test_armed(self):
        self.assertTrue(self.decode([PACKETS[4]])["issues"])

    def test_no_autoselect(self):
        for key, serial in (("fcu_by_id", True), ("camera_by_id", False)):
            for name in [None, "/dev/ttyACM0", "/dev/video0"]:
                with self.assertRaises(ValueError):
                    equipment.device({key: name}, serial)

    def test_rate_rejects_gap(self):
        samples = [i * 20000000 for i in range(250) if i < 100 or i > 115]
        self.assertFalse(lidar.inspect_stream(samples, "odom", 5)["ok"])

    def test_camera_fit(self):
        import cv2
        import numpy as np

        from intrinsics import calibrate

        cols, rows = 9, 6
        K = np.array([[570.0, 0.0, 319.5], [0.0, 574.0, 239.5], [0.0, 0.0, 1.0]])
        pad = 48
        y, x = np.indices((pad * (rows + 1), pad * (cols + 1)))
        board = np.uint8((x // pad + y // pad) % 2 * 255)
        squares = np.float32([[0, 0], [10, 0], [10, 7], [0, 7]])
        corners = np.c_[squares - [5.0, 3.5], np.zeros(4)] * 0.02
        cv2.setNumThreads(2)
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            cfg = {"camera_size": [640, 480]}
            with self.assertRaises(ValueError):
                calibrate(cfg, d, d, [cols, rows], 20.0)
            for i in range(16):
                r = np.array([0.24 * math.sin(i), 0.3 * math.cos(i * 2), 0.1 * math.cos(i)])
                t = np.array([0.08 * (i % 4 - 1.5), 0.065 * (i // 4 - 1.5), 0.57 + 0.05 * math.sin(i * 1.5)])
                dst = np.float32(cv2.projectPoints(corners, r, t, K, None)[0].reshape(4, 2))
                H = cv2.getPerspectiveTransform(squares * pad, dst)
                img = cv2.warpPerspective(board, H, (640, 480), borderValue=150)
                cv2.imwrite(str(d / f"camera-{i:02d}.png"), img)
            fit = calibrate(cfg, d, d, [cols, rows], 20.0)
            self.assertEqual(fit["issues"], [])
            self.assertLess(abs(fit["camera_matrix"][0][0] - 570), 20)
            self.assertTrue((d / "intrinsics.json").is_file())

    def test_bridge(self):
        with ExitStack() as stack:
            folder = Path(stack.enter_context(tempfile.TemporaryDirectory()))
            rclpy.init(args=[])
            stack.callback(rclpy.shutdown)
            node = rclpy.create_node("bench_test")
            stack.callback(node.destroy_node)
            pub = node.create_publisher(Odometry, "/check/raw", 32)
            received = {}

            def callback(m):
                received[lidar.stamp(m)] = lidar.pose(m.pose)

            node.create_subscription(PoseStamped, "/check/result", callback, 32)
            arm = [0.011, 0.02329, 0.063]
            proc = lidar.launch(
                stack,
                folder,
                "test",
                [
                    paths()["preview_bridge"],
                    "--ros-args",
                    "-p",
                    "real_robot_odom_topic:=/check/raw",
                    "-p",
                    "vision_pose_topic:=/check/result",
                    "-p",
                    "use_odom_stamp:=true",
                    "-p",
                    f"base_to_imu_m:={arm}",
                ],
            )

            def until(ready):
                limit = time.monotonic() + 5
                while not ready():
                    self.assertIsNone(proc.poll())
                    self.assertLess(time.monotonic(), limit)
                    rclpy.spin_once(node, timeout_sec=0.01)

            until(lambda: pub.get_subscription_count() == 1 and node.count_publishers("/check/result") == 1)

            def emit(t, sample):
                m = Odometry()
                m.header.stamp.sec, m.header.stamp.nanosec = divmod(t, 10**9)
                p = m.pose.pose.position
                q = m.pose.pose.orientation
                p.x, p.y, p.z, q.x, q.y, q.z, q.w = sample
                pub.publish(m)

            odom = (0.0, 0.0, 0.0, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
            emit(10, odom)
            until(lambda: 10 in received)
            emit(10, (1.0, 1.0, 1.0, *odom[3:]))
            emit(9, odom)
            emit(11, (float("nan"), *odom[1:]))
            emit(12, (0.0,) * 7)
            emit(13, odom)
            until(lambda: 13 in received)
            self.assertEqual(set(received), {10, 13})
            self.assertLess(math.dist(received[10][:3], [arm[1], -arm[0], -arm[2]]), 1e-7)
            self.assertFalse(any(t.startswith("/mavros/") for t, _ in node.get_topic_names_and_types()))

            raw = Path.home() / "quad-edge/pointlio/lio-flight1/raw-odom.csv"
            if raw.is_file():
                with raw.open() as f:
                    samples = [list(map(float, row)) for row in list(csv.reader(f))[1:]]
                for row in samples:
                    t = round(row[0] * 1e9)
                    emit(t, row[1:])
                    until(lambda: t in received)
                    self.assertTrue(lidar.compare(row[1:], received[t], arm))
                print(f"Simulated flight replay: {len(samples)} poses matched")


if __name__ == "__main__":
    if os.environ.get("ROS_DOMAIN_ID") != "66" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Use ./bench test")
    unittest.main(verbosity=2)

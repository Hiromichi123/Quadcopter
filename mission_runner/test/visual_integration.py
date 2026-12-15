"""Exercise the installed C++ runner against the Python scene node and mock controls."""

from pathlib import Path
import subprocess
from uuid import uuid4

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from messages.action import GoToTarget, Land, TrackVelocity
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from threading import Thread
from yolip.scripts.scene_node import SceneNode

NS = "/visual_test_" + uuid4().hex
ROOT = Path(__file__).resolve().parents[2]
BIN = Path(get_package_prefix("mission_runner")) / "lib/mission_runner/mission_runner"


def main():
    rclpy.init(args=["--ros-args", "-r", "__ns:=" + NS, "-p", "image_topic:=image"])
    driver = Node("visual_fixture")
    vision = SceneNode()
    frames = driver.create_publisher(Image, "image", qos_profile_sensor_data)
    poses = driver.create_publisher(PoseStamped, "navigation_pose", qos_profile_sensor_data)
    bridge = CvBridge()
    events = []
    mode = "inspect"

    def publish():
        if mode == "missing":
            return
        bgr = np.zeros((240, 320, 3), np.uint8)
        if mode == "bypass":
            cv2.circle(bgr, (160, 40), 14, (0, 255, 255), -1)
        elif mode != "empty":
            cv2.circle(bgr, (35, 120), 14, (0, 255, 255), -1)
            x = 160 if events else 200
            if mode != "lost" or not events:
                cv2.circle(bgr, (x, 120), 14, (0, 255, 255), -1)
            cv2.rectangle(bgr, (260, 10), (310, 55), (0, 255, 255), -1)
        frame = bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        frame.header.stamp = driver.get_clock().now().to_msg()
        frame.header.frame_id = "down"
        pose = PoseStamped()
        pose.header.stamp = frame.header.stamp
        pose.header.frame_id = "startup_navigation"
        pose.pose.position.z = 2.0
        pose.pose.orientation.w = 1.0
        poses.publish(pose)
        frames.publish(frame)

    def mock(action):
        def execute(handle):
            events.append(handle.request)
            handle.succeed()
            return action.Result(success=True)
        return execute

    servers = [ActionServer(driver, cls, name, execute_callback=mock(cls))
               for name, cls in (("track_velocity", TrackVelocity), ("go_to_target", GoToTarget), ("land", Land))]
    driver.create_timer(0.04, publish)
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(driver)
    executor.add_node(vision)
    worker = Thread(target=executor.spin)
    worker.start()

    def run(task, scene, success=True):
        nonlocal mode
        mode = scene
        events.clear()
        config = ["vision.frame:=down", "vision.width:=320", "vision.height:=240",
                  "vision.cx:=160.0", "vision.cy:=120.0", "vision.fx:=200.0",
                  "vision.fy:=200.0", "vision.ground_z:=0.0"]
        args = [str(BIN), str(ROOT / "tasks" / f"vision_{task}.json"), "--ros-args", "-r", "__ns:=" + NS]
        for parameter in config:
            args.extend(["-p", parameter])
        result = subprocess.run(args, capture_output=True, text=True, timeout=14)
        log = result.stdout + result.stderr
        assert (result.returncode == 0) == success, log
        print(task, scene, [event.task_id for event in events], flush=True)
        return log

    try:
        log = run("inspect", "inspect")
        assert "2 matches" in log and "left=1 center=1 right=0" in log, log
        run("branch", "empty")
        assert not events
        run("branch", "seen")
        assert len(events) == 1 and "/then/" in events[0].task_id
        run("align", "align")
        assert len(events) == 3 and events[0].vy < 0 and events[1].vy == 0
        run("land", "land")
        assert len(events) == 4 and events[0].vy < 0 and isinstance(events[-1], Land.Goal)
        assert "lost" in run("land", "lost", False)
        assert len(events) == 1
        run("bypass", "bypass")
        assert len(events) == 3 and events[0].y < -0.4 and events[1].x > 1 and events[2].y == 0
        assert "No newer" in run("branch", "missing", False)
        assert not events
    finally:
        executor.shutdown()
        worker.join()
        for server in servers:
            server.destroy()
        vision.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

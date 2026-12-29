"""ROS adapter for one fresh, timestamped segmentation request at a time."""

from dataclasses import asdict
from pathlib import Path
from threading import Condition
from time import monotonic

import rclpy
from cv_bridge import CvBridge
from messages.action import AnalyzeScene
from messages.msg import Segment
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

from .scene import analyze, ClipHead, YoloMasks


class SceneNode(Node):
    def __init__(self):
        super().__init__("scene_analyzer")
        topic = self.declare_parameter("image_topic", "/camera/camera/color/image_raw").value
        weights = self.declare_parameter("segmentation_weights", "").value
        self.segmenter = YoloMasks(weights) if weights else None
        self.head = None
        head = self.declare_parameter("semantic_head", "none").value
        if head == "clip":
            cache = self.declare_parameter("clip_cache_directory", str(Path.home() / ".cache/yolip")).value
            self.head = ClipHead(cache, self.declare_parameter("clip_backbone", "RN50").value)
        elif head == "qwen":
            from .vlm import QwenHead
            self.head = QwenHead(self.declare_parameter("vlm_url", "").value,
                                 self.declare_parameter("vlm_model", "").value)
        elif head != "none":
            raise ValueError("semantic_head must be none, clip or qwen")

        self.bridge = CvBridge()
        self.frames = Condition()
        self.latest = None
        self.busy = False
        reliable = self.declare_parameter("reliable_image", False).value
        self.create_subscription(Image, topic, self.receive, 2 if reliable else qos_profile_sensor_data)
        self.server = ActionServer(
            self, AnalyzeScene, "analyze_scene", self.execute, goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup(),
        )

    def receive(self, message):
        with self.frames:
            self.latest = message
            self.frames.notify_all()

    def accept(self, request):
        with self.frames:
            if self.busy or not (request.color or request.label or request.shape):
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def next_frame(self, handle):
        after = Time.from_msg(handle.request.after_stamp).nanoseconds
        deadline = monotonic() + 2.0
        with self.frames:
            while rclpy.ok() and not handle.is_cancel_requested:
                if self.latest and Time.from_msg(self.latest.header.stamp).nanoseconds > after:
                    return self.latest
                if monotonic() >= deadline:
                    break
                self.frames.wait(0.05)
        return None

    def execute(self, handle):
        result = AnalyzeScene.Result()
        try:
            frame = self.next_frame(handle)
            if frame is None:
                result.error_code = AnalyzeScene.Result.NO_FRAME
                result.message = "No newer stamped image within 2 seconds"
            else:
                query = handle.request
                image = self.bridge.imgmsg_to_cv2(frame, desired_encoding="bgr8")
                result.image_stamp = frame.header.stamp
                result.frame_id = frame.header.frame_id
                result.height, result.width = image.shape[:2]
                items = analyze(image, color=query.color, shape=query.shape, label=query.label,
                                segmenter=self.segmenter, head=self.head)
                handle.publish_feedback(AnalyzeScene.Feedback(candidates=len(items)))
                result.segments = [Segment(**asdict(item)) for item in items]
        except Exception as error:
            result.error_code = AnalyzeScene.Result.INFERENCE_FAILED
            result.message = str(error)
            self.get_logger().error(result.message)
        finally:
            with self.frames:
                self.busy = False
        if handle.is_cancel_requested:
            handle.canceled()
        elif result.error_code:
            handle.abort()
        else:
            handle.succeed()
        return result

    def destroy_node(self):
        self.server.destroy()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=3)
    node = None
    try:
        node = SceneNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

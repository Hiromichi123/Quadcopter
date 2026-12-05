from functools import partial
from pathlib import Path
from threading import Lock

from cv_bridge import CvBridge, CvBridgeError
from messages.action import DetectRegion
from messages.msg import RegionDetection
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import rclpy

from .data.camera_frame_context import CameraFrameContext
from .data.region_detection_context import RegionDetectionContext


class RegionDetector(Node):
    CLASS_IDS = {"大象": 1, "老虎": 2, "狼": 3, "猴子": 4, "孔雀": 5}

    def __init__(self, model_factory, *, namespace=None):
        super().__init__("yolip_node", namespace=namespace)
        camera_topic = self.declare_parameter("image_topic", "/camera/camera/color/image_raw").value
        self._infer_boxes, self._infer_labels = model_factory(self)
        self._bridge = CvBridge()
        self._latest_frame: CameraFrameContext | None = None
        self._busy = False
        self._lock = Lock()
        self._camera = self.create_subscription(
            Image, camera_topic, self._receive_image, qos_profile_sensor_data
        )
        self._server = ActionServer(
            self, DetectRegion, "detect_region", self._execute,
            goal_callback=self._accept,
            callback_group=ReentrantCallbackGroup(),
        )

    def _receive_image(self, message):
        try:
            image = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().warning(f"Camera frame conversion failed: {error}")
            return
        with self._lock:
            self._latest_frame = CameraFrameContext(stamp=message.header.stamp, image=image)

    def _accept(self, request):
        with self._lock:
            if request.region_id == 0 or self._busy:
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def _execute(self, handle):
        result = DetectRegion.Result(region_id=handle.request.region_id)
        try:
            with self._lock:
                frame = self._latest_frame
            if frame is None:
                result.error_code = DetectRegion.Result.NO_IMAGE
                result.message = "No camera image is available"
                handle.abort()
                return result

            context = RegionDetectionContext(region_id=result.region_id, frame=frame)
            result.image_stamp = context.frame.stamp
            result.detections = self._classify(context, handle.publish_feedback)
            result.message = "Detection completed"
            handle.succeed()
        except Exception as error:
            self.get_logger().error(f"Region {result.region_id} inference failed: {error}")
            result.error_code = DetectRegion.Result.INFERENCE_FAILED
            result.message = "Image inference failed"
            handle.abort()
        finally:
            with self._lock:
                self._busy = False
        return result

    def _classify(self, context: RegionDetectionContext, publish_feedback):
        candidates = self._infer_boxes(context.frame.image)
        detections = []
        feedback = DetectRegion.Feedback(total_candidates=len(candidates))
        publish_feedback(feedback)
        for index, candidate in enumerate(candidates, 1):
            predictions = self._infer_labels(candidate.square_cut_img)
            best = max(predictions, key=lambda prediction: prediction.confidence, default=None)
            if best is not None and best.confidence > 0.3:
                center_x, center_y = candidate.get_center_point()
                detections.append(RegionDetection(
                    class_id=self.CLASS_IDS.get(best.name, 0),
                    label=best.name,
                    confidence=best.confidence,
                    center_x=center_x,
                    center_y=center_y,
                ))
            feedback.processed_candidates = index
            publish_feedback(feedback)
        return detections

    def destroy_node(self):
        self._server.destroy()
        return super().destroy_node()


def _load_models(node):
    from . import clip, yolo

    default_weights = str(Path(__file__).resolve().parent.parent / "yolo_cut.pt")
    weights = node.declare_parameter("yolo_weights", default_weights).value
    cache = node.declare_parameter("clip_cache_directory", str(Path.home() / ".cache/yolip")).value
    model = yolo.load_model(str(Path(weights).expanduser()))
    model_and_preprocess = clip.load_model(str(Path(cache).expanduser()))
    return (
        partial(yolo.infer_cut, model=model),
        partial(clip.infer, model_and_preprocess=model_and_preprocess),
    )


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = RegionDetector(_load_models)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

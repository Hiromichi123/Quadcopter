"""Publish two yellow disks on a dedicated topic. No device command publishers."""
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = Node("planner_camera_fixture")
    images = node.create_publisher(Image, "/planner_test/image", qos_profile_sensor_data)
    pixels = np.zeros((240, 320, 3), dtype=np.uint8)
    for x in (80, 240):
        cv2.circle(pixels, (x, 120), 26, (0, 255, 255), -1)
    msg = CvBridge().cv2_to_imgmsg(pixels, encoding="bgr8")
    msg.header.frame_id = "down"

    def publish():
        msg.header.stamp = node.get_clock().now().to_msg()
        images.publish(msg)

    node.create_timer(.1, publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

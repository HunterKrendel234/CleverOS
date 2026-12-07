#!/usr/bin/env python3
"""Subscribe to /main_camera/image_raw and inspect frame brightness with OpenCV."""

from __future__ import annotations

from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CameraDemo(Node):
    def __init__(self) -> None:
        super().__init__("example_camera_cv")
        self._bridge = CvBridge()
        self._count = 0
        self.create_subscription(Image, "/main_camera/image_raw", self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg: Image) -> None:
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        self._count += 1
        if self._count % 15 == 1:
            mean_val = float(np.mean(frame))
            self.get_logger().info(f"Frame #{self._count}: {frame.shape[1]}x{frame.shape[0]}, mean={mean_val:.1f}")


def main() -> None:
    rclpy.init()
    node = CameraDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

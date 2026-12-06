"""Exercise the actual Jazzy component publishers without camera or FCU hardware."""

from contextlib import ExitStack
import os
import signal
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_check_compatible
from sensor_msgs.msg import Image


def stop_component(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()


def main():
    map_path = Path(get_package_share_directory("clover_bringup")) / "maps/map.txt"
    rclpy.init()
    node = rclpy.create_node("clover_graph_test")
    image = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    components = [
        ["aruco_pose", "aruco_pose::ArucoMapNode", "-p", f"map:={map_path}"],
        ["clover_core", "clover_core::OpticalFlowNode"],
        ["clover_core", "clover_core::VpePublisherNode", "-p", "output_topic:=/mavros/vision_pose/pose"],
    ]
    try:
        with ExitStack() as cleanup:
            for args in components:
                child = subprocess.Popen(["ros2", "component", "standalone", *args], start_new_session=True)
                cleanup.callback(stop_component, child)
            # Subscribe after discovery to test delivery to a late joiner.
            deadline = time.monotonic() + 30
            topics = ("/aruco_map/image", "/mavros/vision_pose/pose", "/mavros/px4flow/raw/send")
            while not all(node.count_publishers(topic) for topic in topics):
                assert time.monotonic() < deadline, node.get_topic_names_and_types()
                rclpy.spin_once(node, timeout_sec=0.1)
            for topic, requested in zip(topics, (latched, reliable, reliable)):
                for offer in node.get_publishers_info_by_topic(topic):
                    compatibility, reason = qos_check_compatible(offer.qos_profile, requested)
                    assert compatibility.name == "OK", (topic, reason)
            sub = node.create_subscription(Image, topics[0], image.append, latched)
            while not image:
                assert time.monotonic() < deadline, "No retained ArUco map image"
                rclpy.spin_once(node, timeout_sec=0.1)
            sample = image[0]
            assert sample.encoding == "mono8"
            pixels = np.frombuffer(sample.data, np.uint8).reshape(sample.height, sample.step)
            assert pixels[0, 0] == 255 and pixels.min() == 0
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
            _, ids, _ = cv2.aruco.detectMarkers(pixels[:, :sample.width], dictionary)
            assert ids is not None and {1, 2, 3, 4}.issubset(set(ids.flatten()))
            node.destroy_subscription(sub)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

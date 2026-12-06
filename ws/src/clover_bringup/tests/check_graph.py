"""Exercise the actual Jazzy component publishers without camera or FCU hardware."""

import argparse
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
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy, qos_check_compatible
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mavros", action="store_true", help="Check MAVROS with the image's GeographicLib datasets")
    args = parser.parse_args()
    share = Path(get_package_share_directory("clover_bringup"))
    map_path = share / "maps/map.txt"
    rclpy.init()
    node = rclpy.create_node("clover_graph_test")
    image = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE, liveliness=LivelinessPolicy.AUTOMATIC)
    reliable = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                          reliability=ReliabilityPolicy.RELIABLE, liveliness=LivelinessPolicy.AUTOMATIC)
    components = [
        ["aruco_pose", "aruco_pose::ArucoMapNode", "-p", f"map:={map_path}",
         "-e", "use_intra_process_comms:=true"],
        ["clover_core", "clover_core::OpticalFlowNode"],
        ["clover_core", "clover_core::VpePublisherNode", "-p", "output_topic:=/mavros/vision_pose/pose"],
    ]
    try:
        with ExitStack() as cleanup:
            commands = [["ros2", "component", "standalone", *component] for component in components]
            if args.mavros:
                commands.append([
                    "ros2", "launch", "mavros", "node.launch",
                    f"pluginlists_yaml:={share / 'config/mavros_plugins.yaml'}",
                    f"config_yaml:={share / 'config/mavros_px4.yaml'}",
                    "fcu_url:=udp://127.0.0.1:14550@127.0.0.1:14555", "gcs_url:=",
                    "tgt_system:=1", "tgt_component:=1",
                ])
            for command in commands:
                child = subprocess.Popen(command, start_new_session=True)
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
                    assert compatibility.name != "ERROR", (topic, reason)
                    assert offer.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                    if topic == topics[0]:
                        assert offer.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
            if args.mavros:
                mavros_inputs = (*topics[1:], "/rangefinder/valid",
                                 "/mavros/setpoint_attitude/attitude")
                while not all(node.count_subscribers(topic) for topic in mavros_inputs):
                    assert time.monotonic() < deadline, node.get_topic_names_and_types()
                    rclpy.spin_once(node, timeout_sec=0.1)
                for topic in topics[1:]:
                    publisher = node.get_publishers_info_by_topic(topic)[0]
                    for sub_info in node.get_subscriptions_info_by_topic(topic):
                        compatibility, reason = qos_check_compatible(publisher.qos_profile,
                                                                     sub_info.qos_profile)
                        assert compatibility.name != "ERROR", (topic, reason)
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

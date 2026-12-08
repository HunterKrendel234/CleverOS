"""Exercise the actual Jazzy component publishers without camera or FCU hardware."""

import argparse
from contextlib import ExitStack
import os
import signal
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
from urllib.request import urlopen

import yaml

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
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
    vision_pose = "/mavros/vision_pose/pose"
    vision_cov = "/mavros/vision_pose/pose_cov"
    components = [
        ["aruco_pose", "aruco_pose::ArucoMapNode", "-p", f"map:={map_path}",
         "-e", "use_intra_process_comms:=true"],
        ["clover_core", "clover_core::OpticalFlowNode"],
        ["clover_core", "clover_core::VpePublisherNode",
         "-p", f"output_topic:={vision_pose}", "-p", f"output_cov_topic:={vision_cov}"],
    ]
    try:
        with ExitStack() as cleanup:
            commands = [["ros2", "component", "standalone", *component] for component in components]
            if args.mavros:
                config = Path(cleanup.enter_context(TemporaryDirectory())) / "graph.yaml"
                config.write_text(yaml.safe_dump({
                    "features": {"camera": False, "mavros": True, "web": True, "aruco_vpe": False},
                    "mavros": {"fcu_url": "udp://127.0.0.1:14550@127.0.0.1:14555"},
                }), encoding="utf-8")
                commands.append(["ros2", "launch", "clover_bringup", "clover.launch.py",
                                 f"config_file:={config}"])
            children = []
            for command in commands:
                child = subprocess.Popen(command, start_new_session=True)
                children.append(child)
                cleanup.callback(stop_component, child)
            # Subscribe after discovery to test delivery to a late joiner.
            deadline = time.monotonic() + 30
            topics = ("/aruco_map/image", vision_cov, "/mavros/px4flow/raw/send")
            while not all(node.count_publishers(topic) for topic in topics):
                assert time.monotonic() < deadline, node.get_topic_names_and_types()
                rclpy.spin_once(node, timeout_sec=0.1)
            assert node.count_publishers(vision_cov) == 1
            assert node.count_publishers(vision_pose) == 0
            for topic, requested in zip(topics, (latched, reliable, reliable)):
                for offer in node.get_publishers_info_by_topic(topic):
                    compatibility, reason = qos_check_compatible(offer.qos_profile, requested)
                    assert compatibility.name != "ERROR", (topic, reason)
                    assert offer.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                    if topic == topics[0]:
                        assert offer.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
            if args.mavros:
                mavros_inputs = (*topics[1:], vision_pose, "/rangefinder/valid",
                                 "/mavros/setpoint_attitude/attitude")
                while not all(node.count_subscribers(topic) for topic in mavros_inputs):
                    assert time.monotonic() < deadline, node.get_topic_names_and_types()
                    assert all(child.poll() is None for child in children), "ROS graph process exited"
                    rclpy.spin_once(node, timeout_sec=0.1)
                with urlopen("http://127.0.0.1:8080/", timeout=5) as response:
                    assert response.status == 200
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
            assert sample.encoding == "bgr8", sample.encoding
            rows = np.frombuffer(sample.data, np.uint8).reshape(sample.height, sample.step)
            pixels = rows[:, : sample.width * 3].reshape(sample.height, sample.width, 3)
            assert pixels[0, 0].tolist() == [255, 255, 255] and pixels.min() == 0
            assert np.any(pixels[:, :, 0] != pixels[:, :, 2])
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
            _, ids, _ = cv2.aruco.detectMarkers(pixels, dictionary)
            assert ids is not None and {1, 2, 3, 4}.issubset(set(ids.flatten()))
            node.destroy_subscription(sub)

            estimates = []
            estimate_sub = node.create_subscription(
                PoseWithCovarianceStamped, vision_cov, estimates.append, reliable)
            estimate_input = node.create_publisher(PoseStamped, "/vpe_publisher/pose", reliable)
            deadline = time.monotonic() + 10
            while not estimate_input.get_subscription_count() or not estimate_sub.get_publisher_count():
                assert time.monotonic() < deadline, "Vision pose endpoints did not match"
                rclpy.spin_once(node, timeout_sec=0.1)
            sample = PoseStamped()
            sample.header.stamp = node.get_clock().now().to_msg()
            sample.pose.position.x = 0.5
            sample.pose.orientation.w = 2.0
            estimate_input.publish(sample)
            while not estimates:
                assert time.monotonic() < deadline, "No vision pose with covariance received"
                rclpy.spin_once(node, timeout_sec=0.1)
            output = estimates[0]
            assert output.header.stamp == sample.header.stamp
            assert output.pose.pose.position.x == 0.5 and output.pose.pose.orientation.w == 1.0
            covariance = np.asarray(output.pose.covariance).reshape(6, 6)
            np.testing.assert_array_equal(covariance, np.diag([0.15, 0.15, 0.25, 0.1, 0.1, 0.08]))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

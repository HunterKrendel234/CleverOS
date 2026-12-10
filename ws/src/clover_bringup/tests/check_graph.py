"""Exercise the actual Jazzy component publishers without camera or FCU hardware."""

import argparse
from contextlib import ExitStack
import os
import signal
import socket
import struct
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
from urllib.request import urlopen

import yaml

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from mavros_msgs.msg import OpticalFlowRad
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import (DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy,
                       qos_check_compatible, qos_profile_sensor_data)
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import Image, Range


def stop_component(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()


def check_mavros_parameters(node):
    expected = {
        "/mavros_node": {"gcs_url": "tcp-l://0.0.0.0:5760"},
        "time": {"timesync_mode": "MAVLINK", "timesync_rate": 10.0, "system_time_rate": 1.0,
                 "convergence_window": 100, "max_rtt_sample": 10},
        "imu": {"frame_id": "base_link", "angular_velocity_stdev": 0.00034906585039886593},
        "local_position": {"frame_id": "map", "tf.send": True, "tf.child_frame_id": "base_link"},
        "px4flow": {"frame_id": "px4flow", "ranger_min_range": 0.3, "ranger_max_range": 5.0},
        "setpoint_raw": {"thrust_scaling": 1.0},
    }
    for plugin, params in expected.items():
        node_path = plugin if plugin.startswith("/") else f"/mavros/{plugin}"
        client = node.create_client(GetParameters, f"{node_path}/get_parameters")
        try:
            assert client.wait_for_service(timeout_sec=5.0), plugin
            future = client.call_async(GetParameters.Request(names=list(params)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            assert future.done(), plugin
            actual = {name: parameter_value_to_python(value)
                      for name, value in zip(params, future.result().values)}
            assert actual == params, (plugin, actual, params)
        finally:
            node.destroy_client(client)


def read_mavlink(peer, message_id, layout, deadline):
    while time.monotonic() < deadline:
        peer.settimeout(max(0.001, deadline - time.monotonic()))
        try:
            packet = peer.recv(4096)
        except TimeoutError:
            break
        if len(packet) >= 12 and packet[0] == 0xFD:
            received_id, start = int.from_bytes(packet[7:10], "little"), 10
        elif len(packet) >= 8 and packet[0] == 0xFE:
            received_id, start = packet[5], 6
        else:
            continue
        if received_id == message_id:
            # MAVLink 2 can truncate trailing zero bytes and append extension fields.
            size = struct.calcsize(layout)
            payload = packet[start:start + min(packet[1], size)]
            return struct.unpack(layout, payload.ljust(size, b"\0"))
    raise AssertionError(f"MAVLink message {message_id} did not arrive on loopback")


def check_mavros_flow(node, peer, reliable):
    publisher = node.create_publisher(OpticalFlowRad, "/mavros/px4flow/raw/send", reliable)
    try:
        deadline = time.monotonic() + 5.0
        while not publisher.get_subscription_count():
            assert time.monotonic() < deadline, "MAVROS flow subscriber did not match"
            rclpy.spin_once(node, timeout_sec=0.1)
        sample = OpticalFlowRad(
            integration_time_us=33333, integrated_x=0.125, integrated_y=0.25,
            integrated_xgyro=0.03125, integrated_ygyro=0.0625, integrated_zgyro=0.5,
            time_delta_distance_us=0, distance=-1.0, quality=123,
        )
        sample.header.stamp = node.get_clock().now().to_msg()
        sample.header.frame_id = "base_link"
        publisher.publish(sample)
        _, duration, x, y, gx, gy, gz, range_age, distance, temperature, _, quality = read_mavlink(
            peer, 106, "<QI5fIfhBB", time.monotonic() + 5.0)
        assert (duration, range_age, distance, temperature, quality) == (33333, 0, -1.0, 0, 123)
        np.testing.assert_allclose((x, y, gx, gy, gz), (0.125, -0.25, 0.03125, -0.0625, -0.5),
                                   atol=1e-6, rtol=0)
    finally:
        node.destroy_publisher(publisher)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mavros", action="store_true", help="Check MAVROS with the image's GeographicLib datasets")
    parser.add_argument("--pose-cov", action="store_true", help="Exercise optional covariance output")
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
    if args.pose_cov:
        components[-1].extend(["-p", "publish_pose_cov:=true"])
    active, inactive = (vision_cov, vision_pose) if args.pose_cov else (vision_pose, vision_cov)
    try:
        with ExitStack() as cleanup:
            commands = [["ros2", "component", "standalone", *component] for component in components]
            if args.mavros:
                peer = cleanup.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                peer.bind(("127.0.0.1", 0))
                peer_port = peer.getsockname()[1]
                config = Path(cleanup.enter_context(TemporaryDirectory())) / "graph.yaml"
                mavros = yaml.safe_load((share / "config/clover.yaml").read_text(encoding="utf-8"))["mavros"]
                mavros["fcu_url"] = f"udp://127.0.0.1:14550@127.0.0.1:{peer_port}"
                config.write_text(yaml.safe_dump({
                    "features": {"camera": False, "mavros": True, "web": True, "aruco_vpe": False},
                    "mavros": mavros,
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
            topics = ("/aruco_map/image", active, "/mavros/px4flow/raw/send")
            while not all(node.count_publishers(topic) for topic in topics):
                assert time.monotonic() < deadline, node.get_topic_names_and_types()
                rclpy.spin_once(node, timeout_sec=0.1)
            assert node.count_publishers(active) == 1
            assert node.count_publishers(inactive) == 0
            for topic, requested in zip(topics, (latched, reliable, reliable)):
                for offer in node.get_publishers_info_by_topic(topic):
                    compatibility, reason = qos_check_compatible(offer.qos_profile, requested)
                    assert compatibility.name != "ERROR", (topic, reason)
                    assert offer.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                    if topic == topics[0]:
                        assert offer.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
            if args.mavros:
                mavros_inputs = (*topics[1:], inactive, "/rangefinder/range",
                                 "/mavros/setpoint_attitude/attitude")
                while not all(node.count_subscribers(topic) for topic in mavros_inputs):
                    assert time.monotonic() < deadline, node.get_topic_names_and_types()
                    assert all(child.poll() is None for child in children), "ROS graph process exited"
                    rclpy.spin_once(node, timeout_sec=0.1)
                check_mavros_parameters(node)
                check_mavros_flow(node, peer, reliable)
                range_pub = node.create_publisher(Range, "/rangefinder/range", qos_profile_sensor_data)
                try:
                    while not range_pub.get_subscription_count():
                        assert time.monotonic() < deadline, "Rangefinder endpoint did not match MAVROS"
                        rclpy.spin_once(node, timeout_sec=0.1)
                    for sub_info in node.get_subscriptions_info_by_topic("/rangefinder/range"):
                        compatibility, reason = qos_check_compatible(qos_profile_sensor_data, sub_info.qos_profile)
                        assert compatibility.name != "ERROR", reason
                    sample = Range()
                    sample.header.stamp = node.get_clock().now().to_msg()
                    sample.radiation_type = Range.INFRARED
                    sample.field_of_view = 0.471239
                    sample.min_range = 0.0
                    sample.max_range = 4.0
                    sample.range = 1.25
                    range_pub.publish(sample)
                    _, *fields = read_mavlink(peer, 132, "<IHHHBBBB", time.monotonic() + 5.0)
                    # Metres to cm, LASER, Pi sensor ID, PITCH_270, covariance in cm².
                    assert fields == [0, 400, 125, 0, 1, 25, 1], fields
                finally:
                    node.destroy_publisher(range_pub)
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
                PoseWithCovarianceStamped if args.pose_cov else PoseStamped, active, estimates.append, reliable)
            estimate_input = node.create_publisher(PoseStamped, "/vpe_publisher/pose", reliable)
            deadline = time.monotonic() + 10
            while not estimate_input.get_subscription_count() or not estimate_sub.get_publisher_count():
                assert time.monotonic() < deadline, "Vision pose endpoints did not match"
                rclpy.spin_once(node, timeout_sec=0.1)
            sample = PoseStamped()
            sample.pose.position.x = 0.5
            sample.pose.orientation.w = 2.0
            for offset in (-1.0, 5.0):
                sample.header.stamp = (node.get_clock().now() + Duration(seconds=offset)).to_msg()
                estimate_input.publish(sample)
                quiet_until = time.monotonic() + 0.2
                while time.monotonic() < quiet_until:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    assert not estimates, f"VPE accepted a stamp offset by {offset} s"
            sample.header.stamp = node.get_clock().now().to_msg()
            estimate_input.publish(sample)
            while not estimates:
                assert time.monotonic() < deadline, "No vision pose received"
                rclpy.spin_once(node, timeout_sec=0.1)
            output = estimates[0]
            assert output.header.stamp == sample.header.stamp
            pose = output.pose.pose if args.pose_cov else output.pose
            assert pose.position.x == 0.5 and pose.orientation.w == 1.0
            if args.pose_cov:
                covariance = np.asarray(output.pose.covariance).reshape(6, 6)
                np.testing.assert_array_equal(covariance, np.diag([0.005, 0.005, 0.01, 0.01, 0.01, 0.01]))
            if args.mavros:
                _, x, y, z, roll, pitch, yaw = read_mavlink(
                    peer, 102, "<Q6f", time.monotonic() + 5.0)
                np.testing.assert_allclose((x, y, z, roll, pitch, yaw),
                                           (0.0, 0.5, 0.0, 0.0, 0.0, np.pi / 2), atol=1e-6, rtol=0)

            # A repeated short position jump and a pure 180-degree yaw outlier must
            # leave the last accepted pose unchanged.
            for x, z, w in [(5.0, 0.0, 1.0)] * 4 + [(0.5, 1.0, 0.0)] * 4:
                sample.pose.position.x = x
                sample.pose.orientation.z = z
                sample.pose.orientation.w = w
                sample.header.stamp = node.get_clock().now().to_msg()
                estimate_input.publish(sample)
                quiet_until = time.monotonic() + 0.04
                while time.monotonic() < quiet_until:
                    rclpy.spin_once(node, timeout_sec=0.01)
                    assert len(estimates) == 1, "VPE accepted a jump without local confirmation"
            sample.pose.orientation.z = 0.0
            sample.pose.orientation.w = 1.0
            sample.header.stamp = node.get_clock().now().to_msg()
            estimate_input.publish(sample)
            deadline = time.monotonic() + 2.0
            while len(estimates) < 2:
                assert time.monotonic() < deadline, "VPE did not recover after the outliers"
                rclpy.spin_once(node, timeout_sec=0.1)
            assert estimates[-1].header.stamp == sample.header.stamp
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

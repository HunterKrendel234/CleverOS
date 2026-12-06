#!/usr/bin/env python3
"""Check the essential Clover ROS 2 links after startup."""

from __future__ import annotations

import argparse
import math
import time

import rclpy
from clover_msgs.msg import LedState
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image, Range
from geometry_msgs.msg import PoseStamped


class Selfcheck(Node):
    def __init__(self) -> None:
        super().__init__("clover_selfcheck")
        self.received: set[str] = set()
        self.connected = False
        self.armed = False
        led_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(State, "/mavros/state", self._state, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._mark("pose"), qos_profile_sensor_data)
        self.create_subscription(Range, "/rangefinder/range", self._range, qos_profile_sensor_data)
        self.create_subscription(Image, "/main_camera/image_raw", self._mark("camera"), qos_profile_sensor_data)
        self.create_subscription(LedState, "/led/state", self._mark("led"), led_qos)

    def _state(self, message: State) -> None:
        self.received.add("mavros")
        self.connected = bool(message.connected)
        self.armed = bool(message.armed)

    def _range(self, message: Range) -> None:
        if math.isfinite(message.range) and message.min_range <= message.range <= message.max_range:
            self.received.add("range")

    def _mark(self, key: str):
        def callback(_message) -> None:
            self.received.add(key)

        return callback


def main(args: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=20.0, help="seconds to wait for required publishers")
    parser.add_argument("--skip-camera", action="store_true", help="do not require the camera image topic")
    parser.add_argument("--skip-rangefinder", action="store_true", help="do not require the rangefinder topic")
    parser.add_argument("--skip-led", action="store_true", help="do not require the LED state topic")
    parsed = parser.parse_args(args)
    if parsed.timeout <= 0:
        parser.error("--timeout must be positive")

    rclpy.init(args=[])
    node = Selfcheck()
    required = {"mavros", "pose"}
    if not parsed.skip_camera:
        required.add("camera")
    if not parsed.skip_rangefinder:
        required.add("range")
    if not parsed.skip_led:
        required.add("led")
    deadline = time.monotonic() + parsed.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if required.issubset(node.received) and node.connected:
                break
        missing = sorted(required - node.received)
        if missing:
            node.get_logger().error("Missing data from: " + ", ".join(missing))
            return 1
        if not node.connected:
            node.get_logger().error("MAVROS is publishing state but FCU is not connected")
            return 1
        node.get_logger().info(
            "Clover links are healthy: FCU connected, "
            f"vehicle {'armed' if node.armed else 'disarmed'}, received {', '.join(sorted(node.received))}"
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

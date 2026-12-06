#!/usr/bin/env python3
"""Check the essential Clover ROS 2 links and hardware status after startup."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import time

from clover_msgs.msg import LedState, MarkerArray
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import BatteryState, Image, Range


class Selfcheck(Node):
    def __init__(self) -> None:
        super().__init__("clover_selfcheck")
        self.received: set[str] = set()
        self.connected = False
        self.armed = False
        self.mode = ""
        self.battery_voltage: float | None = None
        self.range_value: float | None = None
        self.camera_size: tuple[int, int] | None = None
        self.aruco_markers_count: int | None = None
        self.led_effect: str = ""
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(State, "/mavros/state", self._state, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/mavros/battery", self._battery, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._mark("pose"), qos_profile_sensor_data)
        self.create_subscription(Range, "/rangefinder/range", self._range, qos_profile_sensor_data)
        self.create_subscription(Image, "/main_camera/image_raw", self._camera, qos_profile_sensor_data)
        self.create_subscription(LedState, "/led/state", self._led, latched_qos)
        self.create_subscription(MarkerArray, "/aruco_map/map", self._aruco_map, latched_qos)

    def _state(self, message: State) -> None:
        self.received.add("mavros")
        self.connected = bool(message.connected)
        self.armed = bool(message.armed)
        self.mode = str(message.mode or "")

    def _battery(self, message: BatteryState) -> None:
        if math.isfinite(message.voltage) and message.voltage > 0.0:
            self.battery_voltage = float(message.voltage)

    def _range(self, message: Range) -> None:
        if math.isfinite(message.range) and message.min_range <= message.range <= message.max_range:
            self.received.add("range")
            self.range_value = float(message.range)

    def _camera(self, message: Image) -> None:
        self.received.add("camera")
        self.camera_size = (int(message.width), int(message.height))

    def _led(self, message: LedState) -> None:
        self.received.add("led")
        self.led_effect = str(message.effect or "off")

    def _aruco_map(self, message: MarkerArray) -> None:
        self.aruco_markers_count = len(message.markers)

    def _mark(self, key: str):
        def callback(_message) -> None:
            self.received.add(key)

        return callback


def _read_cpu_temp() -> float | None:
    for p in (
        Path("/sys/class/thermal/thermal_zone0/temp"),
        Path("/sys/devices/virtual/thermal/thermal_zone0/temp"),
    ):
        try:
            raw = float(p.read_text(encoding="ascii").strip())
            return raw / 1000.0 if raw > 200.0 else raw
        except (OSError, ValueError):
            continue
    return None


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

        def report(ok: bool, name: str, detail: str, warn_only: bool = False) -> None:
            tag = "OK" if ok else ("WARN" if warn_only else "FAIL")
            print(f"[{tag:4s}] {name}: {detail}")

        fcu_ok = "mavros" in node.received and node.connected
        report(
            fcu_ok,
            "FCU",
            f"connected ({node.mode or 'unknown'}, {'armed' if node.armed else 'disarmed'})"
            if fcu_ok
            else ("MAVROS active, FCU disconnected" if "mavros" in node.received else "no /mavros/state"),
        )
        report("pose" in node.received, "Local pose", "receiving /mavros/local_position/pose" if "pose" in node.received else "no pose data")
        if node.battery_voltage is not None:
            report(node.battery_voltage >= 10.5, "Battery", f"{node.battery_voltage:.2f} V", warn_only=True)
        cam_ok = "camera" in node.received
        cam_detail = f"{node.camera_size[0]}x{node.camera_size[1]}" if node.camera_size else "no frames on /main_camera/image_raw"
        report(cam_ok, "Camera", cam_detail, warn_only=parsed.skip_camera)
        rng_ok = "range" in node.received
        rng_detail = f"{node.range_value:.2f} m" if node.range_value is not None else "no valid data on /rangefinder/range"
        report(rng_ok, "Rangefinder", rng_detail, warn_only=parsed.skip_rangefinder)
        led_ok = "led" in node.received
        report(led_ok, "LED", f"active ({node.led_effect})" if led_ok else "no /led/state", warn_only=parsed.skip_led)
        if node.aruco_markers_count is not None:
            report(node.aruco_markers_count > 0, "ArUco map", f"{node.aruco_markers_count} markers loaded", warn_only=True)
        temp = _read_cpu_temp()
        if temp is not None:
            report(temp < 80.0, "CPU temp", f"{temp:.1f} C", warn_only=True)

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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

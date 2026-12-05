#!/usr/bin/env python3
"""Publish VL53L1X time-of-flight readings as ROS 2 Range messages."""

from __future__ import annotations

import math
import time
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


class VL53L1XNode(Node):
    def __init__(self) -> None:
        super().__init__("vl53l1x_node")
        self._bus = int(self.declare_parameter("i2c_bus", 1).value)
        self._address = int(self.declare_parameter("i2c_address", 0x29).value)
        self._mode = int(self.declare_parameter("ranging_mode", 1).value)
        self._frame_id = str(self.declare_parameter("frame_id", "rangefinder").value)
        self._topic = str(
            self.declare_parameter("topic", "/rangefinder/range").value
        )
        self._rate_hz = float(self.declare_parameter("publish_rate", 15.0).value)
        self._min_range = float(self.declare_parameter("min_range", 0.03).value)
        self._max_range = float(self.declare_parameter("max_range", 4.0).value)
        self._fov = float(self.declare_parameter("field_of_view", 0.471239).value)
        self._resolution = float(self.declare_parameter("resolution", 0.001).value)
        if self._rate_hz <= 0.0 or not math.isfinite(self._rate_hz):
            raise ValueError("publish_rate must be finite and positive")
        if not (0.0 < self._min_range < self._max_range):
            raise ValueError("range limits must satisfy 0 < min_range < max_range")
        if not (0.0 < self._fov <= math.pi) or self._resolution <= 0.0:
            raise ValueError("field_of_view and resolution must be positive")

        self._sensor: Any | None = None
        self._next_open_attempt = 0.0
        self._last_error_log = 0.0
        self._publisher = self.create_publisher(
            Range, self._topic, qos_profile_sensor_data
        )
        self._timer = self.create_timer(1.0 / self._rate_hz, self._publish_range)
        self._open_sensor()

    def _open_sensor(self) -> None:
        if self._sensor is not None or time.monotonic() < self._next_open_attempt:
            return
        sensor: Any | None = None
        try:
            import VL53L1X

            sensor = VL53L1X.VL53L1X(
                i2c_bus=self._bus, i2c_address=self._address
            )
            sensor.open()
            sensor.start_ranging(self._mode)
            self._sensor = sensor
            self.get_logger().info(
                f"VL53L1X ready on I2C bus {self._bus}, address 0x{self._address:02x}"
            )
        except Exception as exc:  # hardware can appear after node startup
            if sensor is not None:
                try:
                    sensor.stop_ranging()
                except Exception:
                    pass
                try:
                    sensor.close()
                except Exception:
                    pass
            self._next_open_attempt = time.monotonic() + 3.0
            self._log_error(f"Unable to initialize VL53L1X: {exc}")

    def _log_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_error_log >= 5.0:
            self.get_logger().error(message)
            self._last_error_log = now

    def _publish_range(self) -> None:
        if self._sensor is None:
            self._open_sensor()
            return
        try:
            distance_mm = float(self._sensor.get_distance())
            message = Range()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self._frame_id
            message.radiation_type = Range.INFRARED
            message.field_of_view = self._fov
            message.min_range = self._min_range
            message.max_range = self._max_range
            message.resolution = self._resolution
            distance_m = distance_mm / 1000.0
            if distance_mm < 0 or not math.isfinite(distance_m):
                message.range = math.nan
            elif distance_m < self._min_range:
                message.range = -math.inf
            elif distance_m > self._max_range:
                message.range = math.inf
            else:
                message.range = distance_m
            self._publisher.publish(message)
        except Exception as exc:
            self._log_error(f"VL53L1X read failed; retrying initialization: {exc}")
            self._close_sensor()
            self._next_open_attempt = time.monotonic() + 1.0

    def _close_sensor(self) -> None:
        sensor, self._sensor = self._sensor, None
        if sensor is None:
            return
        try:
            sensor.stop_ranging()
        except Exception:
            pass
        try:
            sensor.close()
        except Exception:
            pass

    def destroy_node(self) -> bool:
        self._close_sensor()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VL53L1XNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

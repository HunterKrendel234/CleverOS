#!/usr/bin/env python3
"""Publish VL53L1X time-of-flight readings as ROS 2 Range messages."""

from __future__ import annotations

import math
import time
from collections import deque
from statistics import median
from threading import Event, Lock, Thread
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


# LPE excludes 1 cm at each limit after MAVROS truncates metres to centimetres.
PX4_RANGE_MARGIN_M = 0.02
MAX_HOLD_SEC = 0.2
VALID_RANGE_STATUSES = {0, 3, 6, 11}


class VL53L1XNode(Node):
    def __init__(self) -> None:
        super().__init__("vl53l1x_node")
        self._bus = int(self.declare_parameter("i2c_bus", 1).value)
        self._address = int(self.declare_parameter("i2c_address", 0x29).value)
        self._mode = int(self.declare_parameter("ranging_mode", 3).value)
        self._hardware_enabled = bool(
            self.declare_parameter("hardware_enabled", True).value
        )
        self._frame_id = str(self.declare_parameter("frame_id", "rangefinder").value)
        self._topic = str(
            self.declare_parameter("topic", "/rangefinder/range").value
        )
        self._rate_hz = float(self.declare_parameter("publish_rate", 15.0).value)
        self._min_range = float(self.declare_parameter("min_range", 0.03).value)
        self._max_range = float(self.declare_parameter("max_range", 4.0).value)
        self._fov = float(self.declare_parameter("field_of_view", 0.471239).value)
        if self._rate_hz <= 0.0 or not math.isfinite(self._rate_hz):
            raise ValueError("publish_rate must be finite and positive")
        self._usable_min = self._min_range + PX4_RANGE_MARGIN_M
        self._usable_max = self._max_range - PX4_RANGE_MARGIN_M
        if not (math.isfinite(self._max_range) and 0.0 < self._min_range and self._usable_min < self._usable_max):
            raise ValueError("range limits must leave at least 2 cm of margin at each end")
        if not (0.0 < self._fov <= math.pi):
            raise ValueError("field_of_view must be positive and no greater than pi")

        self._sensor: Any | None = None
        self._last_error_log = 0.0
        self._period = 1.0 / self._rate_hz
        self._stop = Event()
        self._sample_lock = Lock()
        self._pending_sample: tuple[float, float] | None = None
        self._last_sample_at: float | None = None
        self._window: deque[float] = deque(maxlen=3)
        self._last_good: Range | None = None
        self._worker: Thread | None = None
        self._publisher = self.create_publisher(
            Range, self._topic, qos_profile_sensor_data
        )
        self._valid_publisher = self.create_publisher(Range, "/rangefinder/valid", qos_profile_sensor_data)
        self._sample_ready = self.create_guard_condition(self._publish_sample)
        self._timer = self.create_timer(0.25, self._publish_if_stale)
        if self._hardware_enabled:
            try:
                import VL53L1X
            except (ImportError, OSError) as exc:
                self._hardware_enabled = False
                self.get_logger().warning(
                    f"VL53L1X library unavailable; publishing NaN ranges ({exc})"
                )
            else:
                self._worker = Thread(
                    target=self._read_loop, args=(VL53L1X.VL53L1X,), name="vl53l1x-i2c", daemon=True
                )
                self._worker.start()
        else:
            self.get_logger().warning(
                "VL53L1X hardware is disabled; publishing NaN ranges in software mode"
            )

    def _open_sensor(self, factory: Any) -> None:
        try:
            self._sensor = factory(
                i2c_bus=self._bus, i2c_address=self._address
            )
            sensor = self._sensor
            sensor.open()
            if self._mode:
                sensor.set_distance_mode(self._mode)
            # Configure the budget before starting, without resetting the mode.
            sensor.set_timing(50000, max(50, int(1000 * self._period)))
            sensor.start_ranging(0)
            if not self._stop.is_set() and rclpy.ok():
                self.get_logger().info(
                    f"VL53L1X ready on I2C bus {self._bus}, address 0x{self._address:02x}"
                )
        except Exception as exc:  # hardware can appear after node startup
            self._close_sensor()
            detail = str(exc).replace("adddress", "address")
            self._log_error(f"VL53L1X on bus {self._bus}, address 0x{self._address:02x}: {detail}")

    def _log_error(self, message: str) -> None:
        if self._stop.is_set() or not rclpy.ok():
            return
        now = time.monotonic()
        if self._last_error_log == 0.0:
            self.get_logger().error(message)
            self._last_error_log = now
        elif now - self._last_error_log >= 300.0:
            self.get_logger().warning(message)
            self._last_error_log = now

    @staticmethod
    def _read_distance(sensor: Any) -> float:
        millimetres = float(sensor.get_distance())
        if hasattr(sensor, "get_status") and sensor.get_status() != 0:
            raise OSError("VL53L1X measurement API failed")
        if hasattr(sensor, "get_range_status"):
            if sensor.get_range_status() not in VALID_RANGE_STATUSES:
                return math.nan
        elif millimetres == 0.0:
            # Older Pimoroni builds can return zero without checking ST status.
            return math.nan
        return millimetres / 1000.0

    def _read_loop(self, factory: Any) -> None:
        failures = 0
        try:
            while not self._stop.is_set() and rclpy.ok():
                if self._sensor is None:
                    self._open_sensor(factory)
                    if self._sensor is None:
                        self._stop.wait(3.0)
                        continue
                    failures = 0
                started = time.monotonic()
                try:
                    distance = self._read_distance(self._sensor)
                    if time.monotonic() - started > max(MAX_HOLD_SEC, self._period * 2.5):
                        raise TimeoutError("measurement arrived after the expected sensor cadence")
                    failures = 0
                except Exception as exc:
                    distance = math.nan
                    failures += 1
                    self._log_error(f"VL53L1X read failed: {exc}")
                with self._sample_lock:
                    if self._stop.is_set() or not rclpy.ok():
                        return
                    self._pending_sample = (time.monotonic(), distance)
                    try:
                        self._sample_ready.trigger()
                    except rclpy_implementation.RCLError:
                        if rclpy.ok():
                            raise
                        return
                if failures >= 2:
                    self._close_sensor()
                    self._stop.wait(1.0)
                else:
                    self._stop.wait(max(0.0, self._period - (time.monotonic() - started)))
        finally:
            self._close_sensor()

    def _publish_sample(self) -> None:
        with self._sample_lock:
            sample, self._pending_sample = self._pending_sample, None
        if sample is not None:
            self._publish_range(*sample)

    def _publish_if_stale(self) -> None:
        if self._last_sample_at is None or time.monotonic() - self._last_sample_at > self._period * 2.5:
            self._window.clear()
            self._last_good = None
            self._publish_messages(self._make_message(math.nan), None)

    def _publish_range(self, sampled_at: float, distance: float) -> None:
        if not rclpy.ok():
            return
        previous_at, self._last_sample_at = self._last_sample_at, sampled_at
        if previous_at is not None and sampled_at - previous_at > self._period * 2.5:
            self._window.clear()
            self._last_good = None
        if time.monotonic() - sampled_at > self._period * 2.5:
            self._publish_if_stale()
            return
        invalid = math.inf if distance > self._max_range else math.nan
        if math.isfinite(distance) and 0.0 <= distance <= self._max_range:
            self._window.append(distance)
            if len(self._window) == self._window.maxlen:
                filtered = min(self._usable_max, max(self._usable_min, median(self._window)))
                self._last_good = self._make_message(filtered)
                self._publish_messages(self._last_good, self._last_good)
                return
        else:
            hold = self._last_good
            self._last_good = None
            if hold is not None and previous_at is not None and sampled_at - previous_at <= MAX_HOLD_SEC:
                # One rejected sample can reuse the last output with its original stamp.
                self._publish_messages(self._make_message(invalid), hold)
                return
            self._window.clear()
        self._publish_messages(self._make_message(invalid), None)

    def _publish_messages(self, message: Range, valid: Range | None) -> None:
        if not rclpy.ok():
            return
        try:
            self._publisher.publish(message)
            if valid is not None:
                self._valid_publisher.publish(valid)
        except rclpy_implementation.RCLError:
            # SIGINT can invalidate the context between the check and publish.
            if rclpy.ok():
                raise

    def _make_message(self, range_m: float) -> Range:
        message = Range()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._frame_id
        message.radiation_type = Range.INFRARED
        message.field_of_view = self._fov
        message.min_range = self._min_range
        message.max_range = self._max_range
        message.range = range_m
        return message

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
        with self._sample_lock:
            self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=3.0)
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VL53L1XNode()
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

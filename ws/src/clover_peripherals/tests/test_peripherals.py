"""Tests for peripheral software fallbacks and message construction."""

from __future__ import annotations

import builtins
import math
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rclpy
from clover_msgs.srv import SetLEDEffect
from rclpy.impl.implementation_singleton import rclpy_implementation

from clover_peripherals.led_node import EFFECTS, LedNode
from clover_peripherals.vl53l1x_node import VL53L1XNode


class PeripheralTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def test_led_effects_and_rainbow_colors(self) -> None:
        self.assertEqual(
            EFFECTS,
            {
                "fill",
                "blink",
                "blink_fast",
                "fade",
                "wipe",
                "flash",
                "rainbow",
                "rainbow_fill",
            },
        )
        for position in range(255):
            color = LedNode._rainbow(position)
            self.assertEqual(len(color), 3)
            self.assertTrue(all(0 <= channel <= 255 for channel in color))

    def test_led_falls_back_when_ws281x_library_is_missing(self) -> None:
        original_import = builtins.__import__

        def import_without_ws281x(name, *args, **kwargs):
            if name == "rpi_ws281x":
                raise ImportError("hardware library unavailable in test")
            return original_import(name, *args, **kwargs)

        with patch("builtins.__import__", side_effect=import_without_ws281x):
            node = LedNode()
        try:
            self.assertFalse(node._hardware_enabled)
            self.assertIsNone(node._driver)
            self.assertEqual(node._effect, "fill")
        finally:
            node.destroy_node()

    def test_led_renders_startup_color_and_clears_strip_after_ros_shutdown(self) -> None:
        driver = Mock()
        ws281x = SimpleNamespace(
            PixelStrip=Mock(return_value=driver), Color=lambda *rgb: rgb, WS2811_STRIP_GRB=0,
        )
        declare_parameter = LedNode.declare_parameter

        def declare_startup_rgb(self, name, *args, **kwargs):
            if name == "startup_rgb":
                return SimpleNamespace(value=[12, 24, 36])
            return declare_parameter(self, name, *args, **kwargs)

        with patch.dict(sys.modules, {"rpi_ws281x": ws281x}), patch.object(
            LedNode, "declare_parameter", declare_startup_rgb
        ):
            node = LedNode()
        try:
            driver.begin.assert_called_once()
            driver.setPixelColor.assert_any_call(0, (12, 24, 36))
            driver.show.assert_called_once()
            self.assertEqual(node._last_state, ("fill", 12, 24, 36, True))

            request = SetLEDEffect.Request(effect="fill", r=1, g=2, b=3)
            self.assertTrue(node._set_effect(request, SetLEDEffect.Response()).success)
            self.assertEqual(node._last_state, ("fill", 1, 2, 3, True))
        finally:
            driver.reset_mock()
            with patch.object(rclpy, "ok", return_value=False), patch.object(node, "_state_publisher") as publisher:
                node.destroy_node()
                publisher.publish.assert_not_called()
        driver.setPixelColor.assert_any_call(0, (0, 0, 0))
        driver.show.assert_called_once()

    def test_rangefinder_falls_back_to_nan_without_hardware(self) -> None:
        original_import = builtins.__import__

        def import_without_vl53l1x(name, *args, **kwargs):
            if name == "VL53L1X":
                raise ImportError("hardware library unavailable in test")
            return original_import(name, *args, **kwargs)

        with patch("builtins.__import__", side_effect=import_without_vl53l1x):
            node = VL53L1XNode()
        try:
            self.assertFalse(node._hardware_enabled)
            message = node._make_message(math.nan)
            self.assertTrue(math.isnan(message.range))
            self.assertEqual(message.header.frame_id, "rangefinder")
            self.assertEqual(message.radiation_type, message.INFRARED)
            self.assertEqual(message.min_range, 0.03)
            self.assertEqual(message.max_range, 4.0)
        finally:
            node.destroy_node()

    def test_rangefinder_publishes_out_of_range_without_a_valid_measurement(self) -> None:
        node = SimpleNamespace(
            _sensor=Mock(),
            _min_range=0.03,
            _max_range=4.0,
            _make_message=lambda value: value,
            _publisher=Mock(),
            _valid_publisher=Mock(),
        )
        for millimetres, expected in [(20, -math.inf), (4100, math.inf), (1200, 1.2)]:
            with self.subTest(millimetres=millimetres):
                node._sensor.get_distance.return_value = millimetres
                VL53L1XNode._publish_range(node)
                node._publisher.publish.assert_called_with(expected)
        node._valid_publisher.publish.assert_called_once_with(1.2)
        node._sensor.get_distance.return_value = -1
        VL53L1XNode._publish_range(node)
        self.assertTrue(math.isnan(node._publisher.publish.call_args.args[0]))
        node._valid_publisher.publish.assert_called_once()

    def test_rangefinder_exits_during_shutdown_without_retrying_publish(self) -> None:
        node = SimpleNamespace(
            _sensor=Mock(),
            _min_range=0.03,
            _max_range=4.0,
            _make_message=lambda value: value,
            _publisher=Mock(),
            _valid_publisher=Mock(),
            _log_error=Mock(),
        )
        node._sensor.get_distance.return_value = 1200
        with patch.object(rclpy, "ok", return_value=False):
            VL53L1XNode._publish_range(node)
        node._sensor.get_distance.assert_not_called()
        node._publisher.publish.assert_not_called()

        node._sensor.get_distance.side_effect = OSError("read interrupted")
        with patch.object(rclpy, "ok", side_effect=[True, False]):
            VL53L1XNode._publish_range(node)
        node._log_error.assert_not_called()
        node._publisher.publish.assert_not_called()

        node._sensor.get_distance.side_effect = None
        node._publisher.publish.side_effect = rclpy_implementation.RCLError("context is invalid")
        with patch.object(rclpy, "ok", side_effect=[True, True, False]):
            VL53L1XNode._publish_range(node)
        node._publisher.publish.assert_called_once_with(1.2)
        node._valid_publisher.publish.assert_not_called()


if __name__ == "__main__":
    unittest.main()

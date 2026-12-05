"""Tests for peripheral software fallbacks and message construction."""

from __future__ import annotations

import builtins
import math
import unittest
from unittest.mock import patch

import rclpy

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


if __name__ == "__main__":
    unittest.main()

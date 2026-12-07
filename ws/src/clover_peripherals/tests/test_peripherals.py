"""Tests for peripheral software fallbacks and message construction."""

from __future__ import annotations

import builtins
from concurrent.futures import Future
import math
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rclpy
from clover_msgs.msg import LedState
from clover_msgs.srv import SetLEDEffect
from mavros_msgs.msg import RCIn, State, StatusText
from mavros_msgs.srv import CommandLong
from rcl_interfaces.msg import Log
from rclpy.impl.implementation_singleton import rclpy_implementation
from sensor_msgs.msg import BatteryState, Range
from std_srvs.srv import Trigger

from clover_peripherals.autocalib_node import AutoCalibNode
from clover_peripherals.led_node import EFFECTS, LedNode
from clover_peripherals.vl53l1x_node import VL53L1XNode


class PeripheralTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def _calibration_node(self):
        clock = Mock()
        clock.monotonic.return_value = 10.0
        clock.time.return_value = 100.0
        clock_patch = patch("clover_peripherals.autocalib_node.time", clock)
        clock_patch.start()
        self.addCleanup(clock_patch.stop)
        node = AutoCalibNode()
        self.addCleanup(node.destroy_node)

        node._led_client = Mock()
        led_response = Future()
        led_response.set_result(SetLEDEffect.Response(success=True))
        node._led_client.call_async.return_value = led_response
        node._command_client = Mock()
        node._command_client.call_async.side_effect = lambda _request: Future()
        node._on_state(State(connected=True, system_status=3))
        return node, clock

    def _start_calibration(self):
        node, clock = self._calibration_node()
        node._on_range(Range(range=0.1))
        self.assertTrue(node._on_trigger(Trigger.Request(), Trigger.Response()).success)
        node._tick()
        return node, clock

    def _advance_with_fcu_heartbeat(self, node, clock, when: float) -> None:
        while clock.monotonic.return_value < when:
            clock.monotonic.return_value = min(clock.monotonic.return_value + 1.0, when)
            node._on_state(State(connected=True, system_status=3))

    def _assert_calibration_command(self, request, params: tuple[float, ...]) -> None:
        self.assertEqual(request.command, 241)
        self.assertEqual(tuple(getattr(request, f"param{i}") for i in range(1, 8)), params)

    def test_autocalib_sends_gyro_then_level_and_confirms_via_statustext(self) -> None:
        node, clock = self._start_calibration()
        self._assert_calibration_command(
            node._command_client.call_async.call_args.args[0], (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        )
        node._on_status(StatusText(text="[cal] calibration done: gyro"))
        clock.monotonic.return_value = 11.1
        node._on_range(Range(range=0.1))
        node._tick()
        node._command_client.call_async.assert_called_once()

        node._future.set_result(CommandLong.Response(success=True, result=0))
        node._tick()
        node._tick()
        self.assertEqual(node._command_client.call_async.call_count, 2)
        self._assert_calibration_command(
            node._command_client.call_async.call_args.args[0], (0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0)
        )

        node._future.set_result(CommandLong.Response(success=True, result=0))
        node._tick()
        node._on_status(StatusText(text="calibration complete"))
        clock.monotonic.return_value = 12.2
        node._on_range(Range(range=0.1))
        node._tick()
        self.assertEqual(node._last_result, "gyro and level horizon calibration completed")

    def test_autocalib_requires_a_new_calibrating_to_standby_transition_per_stage(self) -> None:
        node, clock = self._start_calibration()
        for stage in range(2):
            node._future.set_result(CommandLong.Response(success=True, result=0))
            node._tick()
            node._on_state(State(connected=True, system_status=3))
            clock.monotonic.return_value += 1.1
            node._on_range(Range(range=0.1))
            node._tick()
            self.assertEqual(node._command_client.call_async.call_count, stage + 1)
            self.assertEqual(node._last_result, "")
            node._on_state(State(connected=True, system_status=2))
            node._on_state(State(connected=True, system_status=3))
            clock.monotonic.return_value += 1.1
            node._on_range(Range(range=0.1))
            node._tick()
        self.assertEqual(node._command_client.call_async.call_count, 2)
        self.assertEqual(node._last_result, "gyro and level horizon calibration completed")

    def test_autocalib_fails_immediately_on_motion_or_rejected_command(self) -> None:
        for failure in ("motion during calibration", "PX4 command was rejected"):
            with self.subTest(failure=failure):
                node, _ = self._start_calibration()
                node._on_state(State(connected=True, system_status=2))
                node._on_state(State(connected=True, system_status=3))
                if failure == "motion during calibration":
                    node._on_status(StatusText(text=failure))
                else:
                    node._future.set_result(CommandLong.Response(success=False, result=2))
                    node._tick()
                self.assertIn(failure, node._last_result)
                self.assertEqual(node._phase, "restore_indicator")
                node._command_client.call_async.assert_called_once()

    def test_autocalib_starts_for_finite_and_below_minimum_ground_range(self) -> None:
        for distance, expected_baseline in ((0.25, 0.25), (-math.inf, 0.0)):
            with self.subTest(distance=distance):
                node, clock = self._calibration_node()
                self._advance_with_fcu_heartbeat(node, clock, clock.monotonic.return_value + node._initial_delay)
                node._on_range(Range(range=distance))
                node._tick()
                self.assertEqual(node._phase, "starting_led")
                self.assertEqual(node._range_baseline, expected_baseline)
                node._tick()
                node._command_client.call_async.assert_called_once()

    def test_autocalib_skips_and_rejects_invalid_ground_range(self) -> None:
        for distance, age in ((0.26, 0.0), (math.inf, 0.0), (math.nan, 0.0), (0.1, 2.1), (None, 0.0)):
            with self.subTest(distance=distance, age=age):
                node, clock = self._calibration_node()
                due = clock.monotonic.return_value + node._initial_delay
                self._advance_with_fcu_heartbeat(node, clock, due - age)
                if distance is not None:
                    node._on_range(Range(range=distance))
                self._advance_with_fcu_heartbeat(node, clock, due)
                node._tick()
                response = node._on_trigger(Trigger.Request(), Trigger.Response())
                self.assertFalse(response.success)
                self.assertIn("дрон на земле", response.message)
                self.assertEqual(node._phase, "waiting")
                node._led_client.call_async.assert_not_called()
                node._command_client.call_async.assert_not_called()

    def test_autocalib_aborts_for_movement_or_lost_range_and_restores_led(self) -> None:
        cases = (
            ("starting_led", math.nan),
            ("command_pending", math.inf),
            ("waiting_status", 0.19),  # On ground, but more than 4 cm from baseline.
            ("settling", 0.26),  # Within 4 cm, but above the ground threshold.
            ("settling", None),  # Range becomes stale before stage two.
        )
        for phase, distance in cases:
            with self.subTest(phase=phase, distance=distance):
                node, clock = self._calibration_node()
                node._on_led_state(LedState(effect="fill", r=12, g=34, b=56, active=True))
                node._on_range(Range(range=0.24))
                self.assertTrue(node._on_trigger(Trigger.Request(), Trigger.Response()).success)
                if phase != "starting_led":
                    node._tick()
                if phase in {"waiting_status", "settling"}:
                    node._future.set_result(CommandLong.Response(success=True, result=0))
                    node._tick()
                if phase == "settling":
                    node._on_status(StatusText(text="calibration done"))

                if distance is None:
                    clock.monotonic.return_value += node._range_timeout + 0.1
                    node._tick()
                else:
                    node._on_range(Range(range=distance))
                self.assertEqual(node._phase, "restore_indicator")
                self.assertEqual(node._last_result, "rangefinder changed during calibration; calibration aborted")
                self.assertEqual(node._command_client.call_async.call_count, int(phase != "starting_led"))
                requests = [call.args[0] for call in node._led_client.call_async.call_args_list]
                self.assertEqual(
                    [(request.effect, request.r, request.g, request.b) for request in requests],
                    [("blink_fast", 255, 100, 0), ("flash", 255, 0, 0)],
                )
                clock.monotonic.return_value += node._failure_hold + 0.1
                node._tick()
                restored = node._led_client.call_async.call_args.args[0]
                self.assertEqual((restored.effect, restored.r, restored.g, restored.b), ("fill", 12, 34, 56))
                node._tick()
                self.assertEqual(node._phase, "waiting")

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
            self.assertEqual(ws281x.PixelStrip.call_args.kwargs["strip_type"], ws281x.WS2811_STRIP_GRB)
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

    def test_led_notifications_only_change_on_fcu_rc_and_mode_events(self) -> None:
        now = 10.0
        with patch("clover_peripherals.led_node.time", SimpleNamespace(monotonic=lambda: now)):
            with patch.object(LedNode, "_initialize_strip"):
                node = LedNode()
            self.addCleanup(node.destroy_node)

            self.assertEqual(node._last_state, ("fill", 255, 255, 255, True))
            state = State(connected=True, mode="STABILIZED")
            node._on_fcu_state(state)
            self.assertEqual(node._effect, "rainbow")

            manual = SetLEDEffect.Request(effect="fill", r=12, g=34, b=56)
            node._set_effect(manual, SetLEDEffect.Response())
            node._on_fcu_state(state)
            node._on_rc(RCIn(channels=[0, 1000, 1000, 1000]))
            node._check_rc()
            self.assertEqual(node._last_state, ("fill", 12, 34, 56, True))

            node._on_rc(RCIn(channels=[1000, 1500, 2000, 2200]))
            self.assertEqual((node._effect, node._color), ("fill", (30, 180, 50)))
            for mode, color in (
                ("ACRO", (245, 155, 0)),
                ("ALTCTL", (255, 255, 40)),
                ("POSCTL", (50, 100, 220)),
                ("OFFBOARD", (220, 20, 250)),
            ):
                with self.subTest(mode=mode):
                    state.mode = mode
                    node._on_fcu_state(state)
                    self.assertEqual((node._effect, node._color), ("fill", color))

            now += 2.1
            node._check_rc()
            self.assertEqual(node._color, (220, 20, 250))
            state.mode = "POSCTL"
            node._on_fcu_state(state)
            self.assertEqual(node._color, (50, 100, 220))
            for mode in ("AUTO.LAND", "AUTO.RTL", "AUTO.MISSION", "RATTITUDE"):
                state.mode = mode
                node._on_fcu_state(state)
                self.assertEqual(node._color, (50, 100, 220))
            node._on_rc(RCIn(channels=[1500] * 4))
            now += 2.1
            node._check_rc()
            self.assertEqual(node._effect, "rainbow")
            node._on_fcu_state(State(connected=False))
            self.assertEqual((node._effect, node._color), ("blink", (255, 50, 50)))

    def test_led_low_battery_uses_cell_voltage_or_pack_voltage_on_transitions(self) -> None:
        with patch.object(LedNode, "_initialize_strip"):
            node = LedNode()
        self.addCleanup(node.destroy_node)
        node._on_fcu_state(State(connected=True, mode="STABILIZED"))
        node._on_battery(BatteryState(voltage=11.4, cell_voltage=[1.9, 3.7, 3.8]))
        self.assertEqual(node._effect, "rainbow")
        low_cells = BatteryState(voltage=11.4, cell_voltage=[3.55, 4.0, 4.0])
        node._on_battery(low_cells)
        self.assertEqual((node._effect, node._color), ("blink_fast", (255, 0, 0)))

        node._set_effect(SetLEDEffect.Request(effect="fill", r=42), SetLEDEffect.Response())
        node._on_battery(low_cells)
        node._on_battery(BatteryState(voltage=math.nan))
        self.assertEqual(node._color, (42, 0, 0))
        node._on_battery(BatteryState(voltage=11.4))
        self.assertEqual(node._effect, "rainbow")
        node._on_battery(BatteryState(voltage=10.65))
        self.assertEqual((node._effect, node._color), ("blink_fast", (255, 0, 0)))

    def test_led_flashes_red_on_errors_except_reference_ignore_message(self) -> None:
        with patch.object(LedNode, "_initialize_strip"):
            node = LedNode()
        self.addCleanup(node.destroy_node)
        node._on_log(Log(level=Log.ERROR, msg="[lpe] vision position timeout"))
        node._on_log(Log(level=Log.WARN, msg="warning"))
        self.assertEqual((node._effect, node._color), ("fill", (255, 255, 255)))
        node._on_log(Log(level=Log.ERROR, msg="flight controller disconnected"))
        node._on_log(Log(level=Log.ERROR, msg="repeated error"))
        self.assertEqual((node._effect, node._color), ("flash", (255, 0, 0)))
        node._restore_flash_effect()
        self.assertEqual((node._effect, node._color), ("fill", (255, 255, 255)))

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

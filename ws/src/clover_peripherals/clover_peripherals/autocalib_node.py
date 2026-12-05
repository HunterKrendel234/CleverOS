#!/usr/bin/env python3
"""Periodically calibrate PX4 magnetometer and level horizon while disarmed."""

from __future__ import annotations

import time
from typing import Any

import rclpy
from clover_msgs.msg import LedState
from clover_msgs.srv import SetLEDEffect
from mavros_msgs.msg import State, StatusText
from mavros_msgs.srv import CommandLong
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)


class AutoCalibNode(Node):
    """Timer-driven state machine; no calibration wait blocks ROS callbacks."""

    def __init__(self) -> None:
        super().__init__("autocalib_node")
        self._initial_delay = float(self.declare_parameter("startup_delay_sec", 30.0).value)
        self._interval = float(self.declare_parameter("interval_sec", 120.0).value)
        self._state_timeout = float(self.declare_parameter("state_timeout_sec", 5.0).value)
        self._timeout = float(self.declare_parameter("timeout_sec", 45.0).value)
        self._command_id = int(self.declare_parameter("command_id", 241).value)
        self._param2 = float(self.declare_parameter("param2", 2.0).value)
        self._param5 = float(self.declare_parameter("param5", 2.0).value)
        self._sequential = bool(self.declare_parameter("sequential_commands", True).value)
        self._success_phrases = [
            str(v).lower()
            for v in self.declare_parameter(
                "success_phrases",
                ["calibration done", "calibration complete", "calibration completed", "calibration successful"],
            ).value
        ]
        self._failure_phrases = [
            str(v).lower()
            for v in self.declare_parameter(
                "failure_phrases",
                ["calibration failed", "calibration error", "calibration cancelled", "calibration aborted"],
            ).value
        ]
        self._idle_effect = str(self.declare_parameter("idle_effect", "fill").value)
        self._idle_rgb = tuple(
            int(self.declare_parameter(name, default).value)
            for name, default in (("idle_r", 0), ("idle_g", 64), ("idle_b", 0))
        )
        self._success_hold = float(self.declare_parameter("success_indicator_sec", 1.0).value)
        self._failure_hold = float(self.declare_parameter("failure_indicator_sec", 0.7).value)
        if self._initial_delay < 0 or self._interval <= 0 or self._timeout <= 0 or self._state_timeout <= 0:
            raise ValueError(
                "startup_delay_sec must be nonnegative; interval_sec, timeout_sec, and state_timeout_sec must be positive"
            )

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_sub = self.create_subscription(State, "/mavros/state", self._on_state, qos_profile_sensor_data)
        self._status_sub = self.create_subscription(
            StatusText, "/mavros/statustext/recv", self._on_status, qos_profile_sensor_data
        )
        self._led_state_sub = self.create_subscription(LedState, "/led/state", self._on_led_state, latched)
        self._led_client = self.create_client(SetLEDEffect, "/led/set_effect")
        self._command_client = self.create_client(CommandLong, "/mavros/cmd/command")

        self._connected = False
        self._armed = False
        self._state_received_at: float | None = None
        self._next_check: float | None = None
        self._phase = "waiting"
        self._future: Any | None = None
        self._deadline = 0.0
        self._status_result: bool | None = None
        self._stage = 0
        self._commands: list[tuple[float, float]] = []
        self._prior_led: tuple[str, int, int, int, bool] | None = None
        self._restore_led_snapshot: tuple[str, int, int, int, bool] | None = None
        self._restore_at = 0.0
        self._timer = self.create_timer(0.1, self._tick)
        self.get_logger().info("Periodic PX4 calibration ready; waiting for MAVROS FCU connection")

    def _on_state(self, message: State) -> None:
        now = time.monotonic()
        was_connected = self._connected
        self._connected = bool(message.connected)
        self._armed = bool(message.armed)
        self._state_received_at = now
        if self._connected and not was_connected:
            self._next_check = now + self._initial_delay
            self.get_logger().info(
                f"FCU connected; first disarmed calibration check in {self._initial_delay:g} seconds"
            )
        elif not self._connected and was_connected:
            self._next_check = None
            if self._phase not in {"waiting", "restore_indicator", "restoring_led"}:
                self.get_logger().warning("FCU disconnected during calibration; aborting safely")
                self._finish(False, "FCU disconnected")

    def _on_led_state(self, message: LedState) -> None:
        self._prior_led = (
            message.effect,
            int(message.r),
            int(message.g),
            int(message.b),
            bool(message.active),
        )

    def _on_status(self, message: StatusText) -> None:
        if self._phase not in {"command_pending", "waiting_status"}:
            return
        text = str(message.text).strip().lower()
        if any(phrase and phrase in text for phrase in self._failure_phrases):
            self._status_result = False
            self.get_logger().error(f"PX4 calibration failure: {message.text}")
        elif any(phrase and phrase in text for phrase in self._success_phrases):
            self._status_result = True
            self.get_logger().info(f"PX4 calibration status: {message.text}")

    def _set_led(self, effect: str, rgb: tuple[int, int, int]):
        if not self._led_client.service_is_ready():
            return None
        request = SetLEDEffect.Request()
        request.effect = effect
        request.r, request.g, request.b = rgb
        return self._led_client.call_async(request)

    def _tick(self) -> None:
        now = time.monotonic()
        if self._phase == "waiting":
            if not self._connected or self._next_check is None or now < self._next_check:
                return
            # Anchor the next cycle before checking armed state, so armed cycles
            # are skipped cleanly and never cause a rapid retry or LED activity.
            self._next_check = now + self._interval
            if not self._state_is_fresh(now):
                self.get_logger().warning("Calibration skipped: MAVROS vehicle state is stale")
                return
            if self._armed:
                self.get_logger().info(
                    f"Calibration skipped: vehicle is armed; next check in {self._interval:g} seconds"
                )
                return
            self._begin_calibration(now)
            return

        if self._phase not in {"restore_indicator", "restoring_led"} and not self._state_is_fresh(now):
            self._finish(False, "MAVROS vehicle state became stale during calibration")
            return
        if not self._connected and self._phase not in {"restore_indicator", "restoring_led"}:
            return
        if self._armed and self._phase not in {"restore_indicator", "restoring_led"}:
            self._finish(False, "vehicle became armed during calibration")
            return

        if self._phase in {"starting_led", "command_pending", "restoring_led"}:
            if self._future is None:
                if self._phase == "starting_led":
                    self._finish(False, "LED service is unavailable")
                elif self._phase == "restoring_led":
                    self._phase = "waiting"
                return
            if not self._future.done():
                if now >= self._deadline:
                    self._finish(False, "service call timed out")
                return
            try:
                response = self._future.result()
                if self._phase == "starting_led" and not response.success:
                    self._finish(False, f"LED service rejected request: {response.message}")
                    return
                if self._phase == "command_pending":
                    if not response.success:
                        self._finish(False, f"PX4 command was rejected (result={response.result})")
                        return
                    self._phase = "waiting_status"
                    self._deadline = now + self._timeout
                    if self._status_result is not None:
                        self._complete_stage(self._status_result, now)
                    return
                if self._phase == "restoring_led":
                    self._phase = "waiting"
                    self._future = None
                    return
            except Exception as exc:
                self._finish(False, f"service call failed: {exc}")
                return
            self._future = None
            if self._phase == "starting_led":
                self._send_stage(now)
            return

        if self._phase == "waiting_status":
            if self._status_result is not None:
                self._complete_stage(self._status_result, now)
            elif now >= self._deadline:
                self._finish(False, f"PX4 status text did not confirm calibration within {self._timeout:g} seconds")
            return

        if self._phase == "restore_indicator" and now >= self._restore_at:
            self._restore_previous_led()

    def _begin_calibration(self, now: float) -> None:
        if not self._command_client.service_is_ready():
            self.get_logger().warning("Calibration skipped: /mavros/cmd/command is unavailable")
            return
        if not self._led_client.service_is_ready():
            self.get_logger().warning("Calibration skipped: /led/set_effect is unavailable")
            return
        self._commands = [(self._param2, 0.0), (0.0, self._param5)] if self._sequential else [(self._param2, self._param5)]
        self._stage = 0
        self._status_result = None
        self._restore_led_snapshot = self._prior_led
        self._future = self._set_led("blink_fast", (255, 100, 0))
        self._phase = "starting_led"
        self._deadline = now + 5.0
        self.get_logger().warning("Starting PX4 compass and level horizon calibration")

    def _state_is_fresh(self, now: float) -> bool:
        return (
            self._connected
            and self._state_received_at is not None
            and now - self._state_received_at <= self._state_timeout
        )

    def _send_stage(self, now: float) -> None:
        if not self._connected or self._armed:
            self._finish(False, "FCU state changed before calibration command")
            return
        if not self._command_client.service_is_ready():
            self._finish(False, "/mavros/cmd/command became unavailable")
            return
        param2, param5 = self._commands[self._stage]
        request = CommandLong.Request()
        request.broadcast = False
        request.command = self._command_id
        request.confirmation = 0
        request.param1 = 0.0
        request.param2 = param2
        request.param3 = 0.0
        request.param4 = 0.0
        request.param5 = param5
        request.param6 = 0.0
        request.param7 = 0.0
        self._status_result = None
        self._deadline = now + self._timeout + 5.0
        self._future = self._command_client.call_async(request)
        self._phase = "command_pending"
        self.get_logger().info(
            f"Sent MAV_CMD_PREFLIGHT_CALIBRATION stage {self._stage + 1}/{len(self._commands)} "
            f"(param2={param2:g}, param5={param5:g})"
        )

    def _complete_stage(self, success: bool, now: float) -> None:
        self._status_result = None
        if not success:
            self._finish(False, "PX4 reported calibration failure")
            return
        if self._stage + 1 < len(self._commands):
            self._stage += 1
            self._send_stage(now)
            return
        self._finish(True, "compass and level horizon calibration completed")

    def _finish(self, success: bool, reason: str) -> None:
        if self._phase == "restore_indicator":
            return
        self._future = None
        self._status_result = None
        self.get_logger().info(reason) if success else self.get_logger().error(reason)
        if not self._led_client.service_is_ready():
            self._phase = "waiting"
            return
        indicator = (0, 64, 0) if success else (255, 0, 0)
        self._future = self._set_led("fill" if success else "flash", indicator)
        self._phase = "restore_indicator"
        self._restore_at = time.monotonic() + (
            self._success_hold if success else self._failure_hold
        )

    def _restore_previous_led(self) -> None:
        previous = self._restore_led_snapshot
        if previous is None:
            effect, rgb = self._idle_effect, self._idle_rgb
        elif previous[4]:
            effect, rgb = previous[0], (previous[1], previous[2], previous[3])
        else:
            effect, rgb = "fill", (0, 0, 0)
        self._future = self._set_led(effect, rgb)
        if self._future is None:
            self._phase = "waiting"
            return
        self._phase = "restoring_led"
        self._deadline = time.monotonic() + 5.0


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AutoCalibNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Periodically calibrate PX4 gyro and level horizon while disarmed."""

from __future__ import annotations

import json
import math
import time
from typing import Any

import rclpy
from clover_msgs.msg import LedState
from clover_msgs.srv import SetLEDEffect
from mavros_msgs.msg import State, StatusText
from mavros_msgs.srv import CommandLong
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from .calibration_schedule import CalibrationSchedule, calibration_state


MAV_STATE_CALIBRATING = 2
MAV_STATE_STANDBY = 3
# PX4 can emit success before its calibration worker exits (600 ms in PX4).
CALIBRATION_SETTLE_SEC = 1.0
STATIONARY_SEC = 2.0
IMU_PRECHECK_SEC = 4.0
GROUND_DATA_TIMEOUT_SEC = 0.35
GRAVITY_M_S2 = 9.80665
MAX_GRAVITY_ERROR_M_S2 = 0.35
MAX_ACCEL_CHANGE_M_S2 = 0.20
MAX_ANGULAR_SPEED_RAD_S = 0.05
MIN_LEVEL_COSINE = math.cos(math.radians(5.0))


class AutoCalibNode(Node):
    """Timer-driven state machine; no calibration wait blocks ROS callbacks."""

    def __init__(self) -> None:
        super().__init__("autocalib_node")
        self._initial_delay = float(self.declare_parameter("startup_delay_sec", 30.0).value)
        self._interval = float(self.declare_parameter("interval_sec", 120.0).value)
        self._state_timeout = float(self.declare_parameter("state_timeout_sec", 5.0).value)
        range_topic = str(self.declare_parameter("range_topic", "/rangefinder/range").value)
        start_paused = bool(self.declare_parameter("start_paused", True).value)
        self._require_ground_rangefinder = bool(self.declare_parameter("require_ground_rangefinder", True).value)
        self._range_timeout = float(self.declare_parameter("range_timeout_sec", 2.0).value)
        self._max_ground_range = float(self.declare_parameter("max_ground_range_m", 0.25).value)
        self._max_periodic_ground_range = float(
            self.declare_parameter("max_periodic_ground_range_m", 0.08).value
        )
        self._max_range_delta = float(self.declare_parameter("max_range_delta_m", 0.04).value)
        self._timeout = float(self.declare_parameter("timeout_sec", 45.0).value)
        self._command_id = int(self.declare_parameter("command_id", 241).value)
        gyro = float(self.declare_parameter("param1", 1.0).value)
        level = float(self.declare_parameter("param5", 2.0).value)
        if (self._command_id, gyro, level) != (241, 1.0, 2.0):
            raise ValueError("Autocalib requires command 241 with gyro param1=1 and level horizon param5=2")
        self._commands = ((gyro, 0.0), (0.0, level))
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
                [
                    "calibration failed", "calibration error", "calibration cancelled",
                    "calibration aborted", "motion during calibration",
                ],
            ).value
        ]
        self._idle_effect = str(self.declare_parameter("idle_effect", "fill").value)
        self._idle_rgb = tuple(
            int(self.declare_parameter(name, default).value)
            for name, default in (("idle_r", 0), ("idle_g", 64), ("idle_b", 0))
        )
        self._success_hold = float(self.declare_parameter("success_indicator_sec", 1.0).value)
        self._failure_hold = float(self.declare_parameter("failure_indicator_sec", 0.7).value)
        if not (
            math.isfinite(self._initial_delay) and self._initial_delay >= 0
            and all(math.isfinite(value) and value > 0 for value in (self._interval, self._timeout, self._state_timeout))
        ):
            raise ValueError(
                "startup_delay_sec must be nonnegative; interval_sec, timeout_sec, and state_timeout_sec must be positive"
            )
        if not (
            math.isfinite(self._range_timeout) and self._range_timeout > 0.0
            and math.isfinite(self._max_ground_range) and self._max_ground_range >= 0.0
            and math.isfinite(self._max_periodic_ground_range) and self._max_periodic_ground_range >= 0.0
            and math.isfinite(self._max_range_delta) and self._max_range_delta >= 0.0
        ):
            raise ValueError("range_timeout_sec must be finite and positive; range limits must be finite and nonnegative")

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_sub = self.create_subscription(State, "/mavros/state", self._on_state, qos_profile_sensor_data)
        self._range_sub = self.create_subscription(
            Range, range_topic, self._on_range, qos_profile_sensor_data
        )
        self._ground_range_sub = self.create_subscription(
            Range, range_topic.rstrip("/") + "/ground", self._on_ground_range, qos_profile_sensor_data
        )
        self._status_sub = None
        self._imu_sub = None
        self._led_state_sub = self.create_subscription(LedState, "/led/state", self._on_led_state, latched)
        self._led_client = self.create_client(SetLEDEffect, "/led/set_effect")
        self._command_client = self.create_client(CommandLong, "/mavros/cmd/command")
        self._status_pub = self.create_publisher(String, "/autocalib/status", latched)
        self._trigger_service = self.create_service(Trigger, "/autocalib/trigger", self._on_trigger)
        self._pause_service = self.create_service(SetBool, "/autocalib/set_paused", self._on_set_paused)

        self._connected = False
        self._armed = False
        self._ever_connected = False
        self._state_received_at: float | None = None
        self._range = math.nan
        self._range_received_at: float | None = None
        self._range_baseline: float | None = None
        self._system_status: int | None = None
        self._schedule = CalibrationSchedule(self._initial_delay, self._interval)
        if start_paused:
            self._schedule.pause(time.monotonic())
        self._stationary_since: float | None = None
        self._imu_received_at: float | None = None
        self._stationary_accel: tuple[float, float, float] | None = None
        self._stationary_range: float | None = None
        self._phase = "waiting"
        self._manual_calibration = False
        self._last_result = ""
        self._last_completed_ts: float | None = None
        self._future: Any | None = None
        self._deadline = 0.0
        self._stage_confirmed_at: float | None = None
        self._stage = 0
        self._prior_led: tuple[str, int, int, int, bool] | None = None
        self._restore_led_snapshot: tuple[str, int, int, int, bool] | None = None
        self._restore_at = 0.0
        self._timer = self.create_timer(0.1, self._tick, autostart=False)
        self._status_timer = self.create_timer(1.0, self._status_tick)
        self.get_logger().info("Periodic PX4 calibration ready; waiting for MAVROS FCU connection")
        self._publish_status()

    def _on_state(self, message: State) -> None:
        now = time.monotonic()
        was_connected = self._state_is_fresh(now)
        was_raw_connected = self._connected
        was_armed = self._armed
        previous_system_status = self._system_status
        self._connected = bool(message.connected)
        self._armed = bool(message.armed)
        self._system_status = message.system_status
        self._state_received_at = now
        if (
            self._phase in {"command_pending", "waiting_status"}
            and was_connected and self._connected and not self._armed
            and previous_system_status == MAV_STATE_CALIBRATING
            and self._system_status == MAV_STATE_STANDBY
            and self._stage_confirmed_at is None
        ):
            self._stage_confirmed_at = now
            self.get_logger().info("PX4 returned to standby after calibration")
        if self._connected and not was_connected:
            self._ever_connected = True
            self._schedule.connect(now)
            if self._schedule.paused:
                self.get_logger().info("FCU connected; automatic calibration is paused")
            else:
                self.get_logger().info(
                    f"FCU connected; first disarmed calibration check in {self._initial_delay:g} seconds"
                )
        elif not self._connected:
            self._schedule.disconnect()
            if self._phase not in {"waiting", "restore_indicator", "restoring_led"}:
                self.get_logger().warning("FCU disconnected during calibration; aborting safely")
                self._finish(False, "FCU disconnected")
        if was_raw_connected != self._connected or was_armed != self._armed:
            self._sync_imu_subscription(now)
            self._publish_status()

    def _on_trigger(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        now = time.monotonic()
        if not self._state_is_fresh(now):
            response.success = False
            response.message = "Нет связи с полётным контроллером"
        elif self._armed:
            response.success = False
            response.message = "Калибровка невозможна: дрон заармлен"
        elif self._phase != "waiting":
            response.success = False
            response.message = "Калибровка уже выполняется"
        else:
            error = self._begin_calibration(now, manual=True)
            response.success = error is None
            response.message = error or "Запрос принят. Проверяется неподвижность дрона"
        self._publish_status()
        return response

    def _on_set_paused(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        now = time.monotonic()
        if request.data:
            self._schedule.pause(now)
            if self._phase != "waiting":
                self._cancel_calibration_for_pause()
            response.success = True
            response.message = "Автокалибровка приостановлена"
        else:
            self._schedule.resume(now)
            response.success = True
            response.message = "Автокалибровка возобновлена; таймер сброшен"
        self._sync_imu_subscription(now)
        self._publish_status()
        return response

    def _cancel_calibration_for_pause(self) -> None:
        self._future = None
        self._stage_confirmed_at = None
        self._range_baseline = None
        self._manual_calibration = False
        self._last_result = "Калибровка прервана: автокалибровка приостановлена"
        self._stop_status_subscription()
        self._restore_previous_led()
        self._publish_status()

    def _on_range(self, message: Range) -> None:
        now = time.monotonic()
        if self._range_received_at is not None and now - self._range_received_at > self._range_timeout:
            self._abort_if_range_changed(now)
        self._range = message.range
        self._range_received_at = now
        ground = self._ground_range(now, manual=self._manual_calibration)
        if self._stationary_range is not None and (
            ground is None or abs(ground - self._stationary_range) > self._max_range_delta
        ):
            self._reset_stationary()
        self._abort_if_range_changed(now)

    def _on_ground_range(self, message: Range) -> None:
        if 0.0 < message.range <= 0.05 and message.min_range <= message.range <= message.max_range:
            self._on_range(message)

    def _ground_range(self, now: float, *, manual: bool = False) -> float | None:
        distance = 0.0 if manual and self._range == -math.inf else self._range
        maximum = self._max_ground_range if manual else min(self._max_ground_range, self._max_periodic_ground_range)
        timeout = self._range_timeout if manual else min(self._range_timeout, GROUND_DATA_TIMEOUT_SEC)
        if (
            self._range_received_at is not None
            and now - self._range_received_at <= timeout
            and 0.0 <= distance <= maximum
        ):
            return distance
        return None

    def _abort_if_range_changed(self, now: float) -> bool:
        if self._range_baseline is None:
            return False
        current = self._ground_range(now, manual=self._manual_calibration)
        if current is None or abs(current - self._range_baseline) > self._max_range_delta:
            self._finish(False, "rangefinder changed during calibration; calibration aborted")
            return True
        return False

    def _sync_imu_subscription(self, now: float) -> None:
        due = self._schedule.next_due
        needed = (
            self._state_is_fresh(now) and not self._armed
            and (
                self._phase in {"prechecking", "starting_led", "command_pending", "waiting_status"}
                or (self._phase == "waiting" and not self._schedule.paused
                    and due is not None and due - now <= IMU_PRECHECK_SEC)
            )
        )
        if needed and self._imu_sub is None:
            # Use paired raw acceleration and gyro measurements from the same MAVROS message.
            self._imu_sub = self.create_subscription(Imu, "/mavros/imu/data_raw", self._on_imu, qos_profile_sensor_data)
        elif not needed and self._imu_sub is not None:
            self.destroy_subscription(self._imu_sub)
            self._imu_sub = None
            self._reset_stationary()

    def _reset_stationary(self) -> None:
        self._stationary_since = None
        self._imu_received_at = None
        self._stationary_accel = None
        self._stationary_range = None

    def _on_imu(self, message: Imu) -> None:
        now = time.monotonic()
        ground = self._ground_range(now, manual=self._manual_calibration)
        requires_range = not self._manual_calibration or self._require_ground_rangefinder
        has_fresh_ground = (
            ground is not None and self._range_received_at is not None
            and now - self._range_received_at <= GROUND_DATA_TIMEOUT_SEC
        )
        accel = message.linear_acceleration
        gyro = message.angular_velocity
        vector = (accel.x, accel.y, accel.z)
        magnitude = math.hypot(*vector)
        if not (
            (has_fresh_ground or not requires_range)
            and abs(magnitude - GRAVITY_M_S2) <= MAX_GRAVITY_ERROR_M_S2
            and accel.z >= magnitude * MIN_LEVEL_COSINE
            and math.hypot(gyro.x, gyro.y, gyro.z) <= MAX_ANGULAR_SPEED_RAD_S
        ):
            self._reset_stationary()
            return
        if (
            self._stationary_accel is None or self._imu_received_at is None
            or now - self._imu_received_at > GROUND_DATA_TIMEOUT_SEC
            or math.dist(vector, self._stationary_accel) > MAX_ACCEL_CHANGE_M_S2
        ):
            self._stationary_since = now
            self._stationary_accel = vector
            self._stationary_range = ground
        self._imu_received_at = now

    def _is_stationary(self, now: float) -> bool:
        return (
            self._stationary_since is not None and self._imu_received_at is not None
            and now - self._stationary_since >= STATIONARY_SEC
            and now - self._imu_received_at <= GROUND_DATA_TIMEOUT_SEC
        )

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
            self._finish(False, f"PX4 reported calibration failure: {message.text}")
        elif self._stage_confirmed_at is None and any(phrase and phrase in text for phrase in self._success_phrases):
            self._stage_confirmed_at = time.monotonic()
            self.get_logger().info(f"PX4 calibration status: {message.text}")

    def _set_led(self, effect: str, rgb: tuple[int, int, int]):
        if not self._led_client.service_is_ready():
            return None
        request = SetLEDEffect.Request()
        request.effect = effect
        request.r, request.g, request.b = rgb
        return self._led_client.call_async(request)

    def _status_tick(self) -> None:
        now = time.monotonic()
        if self._phase == "waiting":
            self._tick()
        self._sync_imu_subscription(now)
        self._publish_status()

    def _tick(self) -> None:
        now = time.monotonic()
        if self._phase == "waiting":
            if not self._schedule.due(now):
                return
            # Anchor the next cycle before checking armed state, so armed cycles
            # are skipped cleanly and never cause a rapid retry or LED activity.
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

        if self._abort_if_range_changed(now):
            return
        if self._phase not in {"restore_indicator", "restoring_led"} and not self._state_is_fresh(now):
            self._finish(False, "MAVROS vehicle state became stale during calibration")
            return
        if not self._connected and self._phase not in {"restore_indicator", "restoring_led"}:
            return
        if self._armed and self._phase not in {"restore_indicator", "restoring_led"}:
            self._finish(False, "vehicle became armed during calibration")
            return
        if self._phase == "prechecking":
            if self._system_status != MAV_STATE_STANDBY or now >= self._deadline:
                self._finish(False, "PX4 is not in standby or the stationary precheck timed out")
            elif self._is_stationary(now):
                error = self._begin_calibration(now, manual=True)
                if error:
                    self._finish(False, error)
            return
        if self._phase in {"starting_led", "command_pending", "waiting_status"} and not self._is_stationary(now):
            self._finish(False, "IMU no longer confirms the vehicle is stationary and level")
            return

        if self._phase in {"starting_led", "command_pending", "restoring_led"}:
            if self._future is None:
                if self._phase == "starting_led":
                    self._finish(False, "LED service is unavailable")
                elif self._phase == "restoring_led":
                    self._enter_waiting()
                return
            if not self._future.done():
                if now >= self._deadline:
                    if self._phase == "restoring_led":
                        self._restoration_failed("LED restore service call timed out")
                    else:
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
                    return
                if self._phase == "restoring_led":
                    self._enter_waiting()
                    return
            except Exception as exc:
                if self._phase == "restoring_led":
                    self._restoration_failed(f"LED restore service call failed: {exc}")
                else:
                    self._finish(False, f"service call failed: {exc}")
                return
            self._future = None
            if self._phase == "starting_led":
                self._send_stage(now)
            return

        if self._phase == "waiting_status":
            if self._stage_confirmed_at is not None and self._system_status != MAV_STATE_CALIBRATING:
                if now - self._stage_confirmed_at >= CALIBRATION_SETTLE_SEC:
                    self._complete_stage(now)
            elif now >= self._deadline:
                self._finish(False, f"PX4 did not confirm calibration completion within {self._timeout:g} seconds")
            return

        if self._phase == "restore_indicator" and now >= self._restore_at:
            self._restore_previous_led()

    def _begin_calibration(self, now: float, *, manual: bool = False) -> str | None:
        requires_range = not manual or self._require_ground_rangefinder
        baseline = self._ground_range(now, manual=manual) if requires_range else None
        if requires_range and baseline is None:
            self.get_logger().warning("Calibration skipped: no fresh rangefinder reading confirms the vehicle is on the ground")
            return "Калибровка невозможна: дальномер не подтверждает, что дрон на земле"
        if self._system_status != MAV_STATE_STANDBY:
            self.get_logger().warning("Calibration skipped: PX4 is not in standby")
            return "Калибровка невозможна: полётный контроллер не в режиме ожидания"
        if not self._command_client.service_is_ready():
            self.get_logger().warning("Calibration skipped: /mavros/cmd/command is unavailable")
            return "Не удалось запустить калибровку: сервис PX4 недоступен"
        if not self._led_client.service_is_ready():
            self.get_logger().warning("Calibration skipped: /led/set_effect is unavailable")
            return "Не удалось запустить калибровку: сервис светодиодов недоступен"
        if manual and self._phase == "waiting":
            self._manual_calibration = True
            self._reset_stationary()
            self._phase = "prechecking"
            self._deadline = now + IMU_PRECHECK_SEC
            self._sync_imu_subscription(now)
            self._timer.reset()
            return None
        if not self._is_stationary(now):
            self.get_logger().warning("Calibration skipped: IMU does not confirm the vehicle is stationary and level")
            return "Калибровка невозможна: дрон должен стоять неподвижно и ровно"
        if manual:
            self._schedule.manual_trigger(now)
        self._stage = 0
        self._stage_confirmed_at = None
        self._range_baseline = baseline
        self._restore_led_snapshot = self._prior_led
        self._future = self._set_led("blink_fast", (255, 100, 0))
        self._phase = "starting_led"
        self._manual_calibration = manual
        self._deadline = now + 5.0
        self._status_sub = self.create_subscription(
            StatusText, "/mavros/statustext/recv", self._on_status, qos_profile_sensor_data
        )
        self._sync_imu_subscription(now)
        self._timer.reset()
        self.get_logger().warning("Starting PX4 gyro and level horizon calibration")
        return None

    def _state_is_fresh(self, now: float) -> bool:
        return (
            self._connected
            and self._state_received_at is not None
            and now - self._state_received_at <= self._state_timeout
        )

    def _send_stage(self, now: float) -> None:
        if not self._state_is_fresh(now) or self._armed:
            self._finish(False, "FCU state changed before calibration command")
            return
        if self._abort_if_range_changed(now):
            return
        if self._system_status == MAV_STATE_CALIBRATING:
            self._finish(False, "PX4 is already calibrating")
            return
        if self._system_status != MAV_STATE_STANDBY or not self._is_stationary(now):
            self._finish(False, "PX4 is not in standby or IMU no longer confirms the vehicle is stationary and level")
            return
        if not self._command_client.service_is_ready():
            self._finish(False, "/mavros/cmd/command became unavailable")
            return
        param1, param5 = self._commands[self._stage]
        request = CommandLong.Request()
        request.broadcast = False
        request.command = self._command_id
        request.confirmation = 0
        request.param1 = param1
        request.param2 = 0.0
        request.param3 = 0.0
        request.param4 = 0.0
        request.param5 = param5
        request.param6 = 0.0
        request.param7 = 0.0
        self._stage_confirmed_at = None
        self._deadline = now + self._timeout + 5.0
        self._future = self._command_client.call_async(request)
        self._phase = "command_pending"
        self.get_logger().info(
            f"Sent MAV_CMD_PREFLIGHT_CALIBRATION stage {self._stage + 1}/{len(self._commands)} "
            f"(param1={param1:g}, param5={param5:g})"
        )

    def _complete_stage(self, now: float) -> None:
        if self._stage + 1 < len(self._commands):
            self._stage += 1
            self._send_stage(now)
            return
        self._finish(True, "gyro and level horizon calibration completed")

    def _finish(self, success: bool, reason: str) -> None:
        if self._phase == "restore_indicator":
            return
        self._future = None
        self._stage_confirmed_at = None
        self._range_baseline = None
        self._manual_calibration = False
        self._last_result = reason
        self._last_completed_ts = time.time()
        self._stop_status_subscription()
        self.get_logger().info(reason) if success else self.get_logger().error(reason)
        if self._phase == "prechecking" or not self._led_client.service_is_ready():
            self._enter_waiting()
            return
        indicator = (0, 64, 0) if success else (255, 0, 0)
        self._future = self._set_led("fill" if success else "flash", indicator)
        self._phase = "restore_indicator"
        self._restore_at = time.monotonic() + (
            self._success_hold if success else self._failure_hold
        )
        self._publish_status()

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
            self._enter_waiting()
            return
        self._phase = "restoring_led"
        self._deadline = time.monotonic() + 5.0
        self._publish_status()

    def _restoration_failed(self, reason: str) -> None:
        self.get_logger().warning(reason)
        self._enter_waiting()

    def _stop_status_subscription(self) -> None:
        if self._status_sub is not None:
            self.destroy_subscription(self._status_sub)
            self._status_sub = None

    def _enter_waiting(self) -> None:
        self._manual_calibration = False
        self._phase = "waiting"
        self._future = None
        self._restore_led_snapshot = None
        self._timer.cancel()
        self._sync_imu_subscription(time.monotonic())
        self._publish_status()

    def _public_state(self, now: float) -> str:
        connected = self._state_is_fresh(now)
        return calibration_state(
            connected=connected,
            armed=self._armed,
            paused=self._schedule.paused,
            calibrating=self._phase != "waiting",
            waiting_boot=not self._ever_connected or self._schedule.startup_pending,
        )

    def _publish_status(self) -> None:
        now = time.monotonic()
        connected = self._state_is_fresh(now)
        payload = {
            "state": self._public_state(now),
            "paused": self._schedule.paused,
            "seconds_until_next": self._schedule.seconds_until_next(now) if connected else None,
            "interval_sec": self._interval,
            "armed": self._armed,
            "connected": connected,
            "last_result": self._last_result,
            "last_completed_ts": self._last_completed_ts,
        }
        encoded = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        message = String()
        message.data = encoded
        self._status_pub.publish(message)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AutoCalibNode()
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

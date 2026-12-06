"""ROS 2 port of the Clover Show vision-position watchdog."""

from __future__ import annotations

import math
import os
import time
from pathlib import Path

import rclpy
from clover_msgs.srv import SetAttitude
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .config import ShowConfig
from .failsafe_logic import distance3d, evaluate_watchdog


def _xyz(message: PoseStamped | PositionTarget | None):
    if message is None:
        return None
    point = message.pose.position if isinstance(message, PoseStamped) else message.position
    values = (float(point.x), float(point.y), float(point.z))
    return values if all(math.isfinite(value) for value in values) else None


def _stamp_seconds(message: PoseStamped | PositionTarget | None) -> float:
    if message is None:
        return 0.0
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9


class FailsafeNode(Node):
    """Nonblocking watchdog retaining the original 2 Hz thresholds and actions."""

    def __init__(self, config_path: str | None = None):
        super().__init__("clover_show_failsafe")
        path = config_path or os.environ.get("CLOVER_SHOW_CONFIG", "/home/clover/clever-show/client.ini")
        self.config = ShowConfig(path)
        self.armed = False
        self.mode = ""
        self.local_pose: PoseStamped | None = None
        self.visual_pose_stamp = 0.0
        self.setpoint_position: PoseStamped | None = None
        self.setpoint_raw: PositionTarget | None = None
        self.range_m = 10.0
        self.arm_started: float | None = None
        self.offboard_started: float | None = None
        self.action_started: float | None = None
        self.emergency_pending = False
        self.emergency_active = False
        self.emergency_thrust = float(self.config.get("EMERGENCY LAND", "thrust", 0.45))
        self._land_requested = False
        self._disarm_requested = False
        self.set_attitude_client = self.create_client(SetAttitude, "/set_attitude")
        self.mode_client = self.create_client(SetMode, "/mavros/set_mode")
        self.arming_client = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.emergency_service = self.create_service(Trigger, "/emergency_land", self._emergency_service)
        self.emergency_publisher = self.create_publisher(Bool, "/emergency", 10)
        self.create_subscription(PoseStamped, "/mavros/vision_pose/pose", self._visual_pose, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._local_pose, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/setpoint_position/local", self._setpoint_position,
                                 qos_profile_sensor_data)
        self.create_subscription(PositionTarget, "/mavros/setpoint_raw/local", self._setpoint_raw,
                                 qos_profile_sensor_data)
        self.create_subscription(State, "/mavros/state", self._state, qos_profile_sensor_data)
        self.create_subscription(Range, "/mavros/distance_sensor/rangefinder", self._range,
                                 qos_profile_sensor_data)
        self.create_subscription(Range, "/rangefinder/range", self._range, qos_profile_sensor_data)
        self.create_timer(0.5, self._watchdog)
        self.create_timer(0.1, self._emergency_tick)
        self.create_timer(0.1, self._publish_emergency)
        self.get_logger().info(
            f"Failsafe active={self.config.failsafe_enabled} "
            f"visual_timeout={self.config.failsafe_vision_pose_timeout:.2f} "
            f"position_delta_max={self.config.failsafe_position_delta_max:.2f} "
            f"action={self.config.failsafe_action}"
        )

    def _state(self, message: State) -> None:
        self.armed, self.mode = bool(message.armed), message.mode

    def _visual_pose(self, message: PoseStamped) -> None:
        self.visual_pose_stamp = _stamp_seconds(message)

    def _local_pose(self, message: PoseStamped) -> None:
        self.local_pose = message

    def _setpoint_position(self, message: PoseStamped) -> None:
        self.setpoint_position = message

    def _setpoint_raw(self, message: PositionTarget) -> None:
        self.setpoint_raw = message

    def _range(self, message) -> None:
        self.range_m = float(message.range)

    def _emergency_service(self, _request: Trigger.Request, response: Trigger.Response):
        response.success = self.armed
        response.message = "Start emergency landing" if self.armed else "Copter is disarmed, no need for emergency landing!"
        self.emergency_pending = self.armed
        return response

    def _service_call(self, client, request) -> None:
        if client.service_is_ready():
            client.call_async(request)

    def _mode(self, mode: str) -> None:
        request = SetMode.Request()
        request.base_mode, request.custom_mode = 0, mode
        self._service_call(self.mode_client, request)

    def _arming(self, armed: bool) -> None:
        request = CommandBool.Request()
        request.value = armed
        self._service_call(self.arming_client, request)

    def _emergency_step(self, now: float) -> None:
        if not self.armed:
            self.emergency_active = False
            self.emergency_thrust = float(self.config.emergency_land_thrust)
            return
        if self.emergency_thrust >= 0.03:
            request = SetAttitude.Request()
            request.roll = request.pitch = math.nan
            request.yaw = 0.0
            request.frame_id = "body"
            request.auto_arm = True
            request.thrust = self.emergency_thrust
            self._service_call(self.set_attitude_client, request)
        elapsed = now - (self.action_started or now)
        if elapsed > float(self.config.failsafe_disarm_timeout):
            self._arming(False)
        if self.range_m < 0.1 or elapsed > float(self.config.emergency_land_decrease_thrust_after):
            self.emergency_thrust -= 0.02
            if self.emergency_thrust <= 0.03:
                self.emergency_thrust = 0.0
                self._arming(False)

    def _watchdog(self) -> None:
        now = time.time()
        visual_age = abs(now - self.visual_pose_stamp) if self.visual_pose_stamp else math.inf
        current_position = _xyz(self.local_pose)
        raw_position = _xyz(self.setpoint_raw)
        pose_position = _xyz(self.setpoint_position)
        if raw_position is None:
            target = self.setpoint_position
        elif pose_position is None:
            target = self.setpoint_raw
        else:
            target = self.setpoint_raw if _stamp_seconds(self.setpoint_raw) > _stamp_seconds(self.setpoint_position) else self.setpoint_position
        position_delta = distance3d(current_position, _xyz(target))

        if self.config.failsafe_log_state:
            self.get_logger().info(
                f"armed={self.armed} mode={self.mode} visual_age={visual_age:.2f} "
                f"position_delta={position_delta:.2f} range={self.range_m:.2f} "
                f"action={self.config.failsafe_action}"
            )

        if self.mode == "OFFBOARD":
            if self.offboard_started is None:
                self.offboard_started = now
            if self.armed:
                if self.arm_started is None:
                    self.arm_started = now
                arm_age = now - self.arm_started
                enabled = bool(self.config.failsafe_enabled) and arm_age > float(
                    self.config.failsafe_vision_pose_delay_after_arm)
                decision = evaluate_watchdog(
                    enabled=enabled, mode=self.mode, armed=self.armed, arm_age=arm_age,
                    visual_age=visual_age, visual_timeout=float(self.config.failsafe_vision_pose_timeout),
                    position_delta=position_delta, position_delta_max=float(self.config.failsafe_position_delta_max),
                    action=str(self.config.failsafe_action),
                )
                if decision.action and self.action_started is None:
                    self.action_started = now
                    self._land_requested = self._disarm_requested = False
                    self.emergency_active = decision.action == "emergency_land"
                    self.get_logger().warning(f"Vision watchdog triggered {decision.action}")
                if not self.emergency_active and self.action_started is not None:
                    action = decision.action or str(self.config.failsafe_action)
                    elapsed = now - self.action_started
                    if action == "disarm":
                        self._arming(False)
                        if not self.armed:
                            self.action_started = None
                    elif action == "land":
                        if self.mode != "AUTO.LAND":
                            self._mode("AUTO.LAND")
                        if self.mode == "AUTO.LAND":
                            self._land_requested = True
                        if elapsed > float(self.config.failsafe_disarm_timeout) and self.armed:
                            self._arming(False)
                    if not self.armed:
                        self.action_started = None
            else:
                self.arm_started = None
                if self.offboard_started and now - self.offboard_started > 3.0:
                    self._mode("AUTO.LAND")
        else:
            self.offboard_started = None
            self.arm_started = None
            if float(self.config.failsafe_vision_pose_timeout) and visual_age > float(self.config.failsafe_vision_pose_timeout):
                self.get_logger().info("Visual pose data is too old")


    def _emergency_tick(self) -> None:
        if self.mode == "OFFBOARD" and self.emergency_pending and self.armed:
            self.emergency_pending = False
            self.emergency_active = True
            self.action_started = time.time()
        if self.emergency_active:
            self._emergency_step(time.time())

    def _publish_emergency(self) -> None:
        message = Bool()
        message.data = self.emergency_active
        self.emergency_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FailsafeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

"""ROS 2 port of the Clover Show vision-position watchdog."""

from __future__ import annotations

import math
import os
import time
from pathlib import Path

import rclpy
from clover_msgs.srv import SetAttitude
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .config import ShowConfig
from .failsafe_logic import distance3d, evaluate_watchdog
from .ros_control import FCU_STATE_TIMEOUT


def _xyz(message: PoseStamped | PositionTarget | None):
    if message is None:
        return None
    if isinstance(message, PositionTarget):
        ignored = PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
        if message.type_mask & ignored or message.coordinate_frame != PositionTarget.FRAME_LOCAL_NED:
            return None
        point = message.position
    else:
        point = message.pose.position
    values = (float(point.x), float(point.y), float(point.z))
    return values if all(math.isfinite(value) for value in values) else None


def _stamp_seconds(message) -> float:
    if message is None:
        return 0.0
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9


class FailsafeNode(Node):
    """Nonblocking watchdog retaining the original 2 Hz thresholds and actions."""

    def __init__(self, config_path: str | None = None, *, config: ShowConfig | None = None):
        super().__init__("clover_show_failsafe")
        path = config_path or os.environ.get("CLOVER_SHOW_CONFIG", "/home/clover/clever-show/client.ini")
        self.config = config if config is not None else ShowConfig(path)
        self.armed = False
        self.connected = False
        self.mode = ""
        self.state_received = -math.inf
        self.local_pose: PoseStamped | None = None
        self.visual_pose_stamp = 0.0
        self.setpoint_position: PoseStamped | None = None
        self.setpoint_raw: PositionTarget | None = None
        self.ranges: dict[str, tuple[float, float]] = {}
        self.arm_started: float | None = None
        self.action_started: float | None = None
        self.action: str | None = None
        self.emergency_thrust = 0.0
        self._pending_calls = {}
        self.set_attitude_client = self.create_client(SetAttitude, "/set_attitude")
        self.mode_client = self.create_client(SetMode, "/mavros/set_mode")
        self.arming_client = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.emergency_service = self.create_service(Trigger, "/emergency_land", self._emergency_service)
        self.emergency_publisher = self.create_publisher(Bool, "/emergency", 10)
        self.create_subscription(PoseStamped, "/mavros/vision_pose/pose", self._visual_pose, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/mavros/vision_pose/pose_cov", self._visual_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._local_pose, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/setpoint_position/local", self._setpoint_position,
                                 qos_profile_sensor_data)
        self.create_subscription(PositionTarget, "/mavros/setpoint_raw/local", self._setpoint_raw,
                                 qos_profile_sensor_data)
        self.create_subscription(State, "/mavros/state", self._state, qos_profile_sensor_data)
        self.create_subscription(Range, "/mavros/distance_sensor/rangefinder",
                                 lambda message: self._range("mavros", message), qos_profile_sensor_data)
        self.create_subscription(Range, "/rangefinder/range",
                                 lambda message: self._range("native", message), qos_profile_sensor_data)
        self.create_timer(0.5, self._watchdog)
        self.create_timer(0.1, self._action_tick)
        self.get_logger().info(
            f"Failsafe active={self.config.failsafe_enabled} "
            f"visual_timeout={self.config.failsafe_vision_pose_timeout:.2f} "
            f"position_delta_max={self.config.failsafe_position_delta_max:.2f} "
            f"action={self.config.failsafe_action}"
        )

    def _state(self, message: State) -> None:
        self.armed, self.connected, self.mode = message.armed, message.connected, message.mode
        self.state_received = time.monotonic()
        if not self._controlling(self.state_received):
            self._clear_action()

    def _visual_pose(self, message: PoseStamped | PoseWithCovarianceStamped) -> None:
        pose = message.pose.pose if isinstance(message, PoseWithCovarianceStamped) else message.pose
        stamp = _stamp_seconds(message)
        now = self.get_clock().now().nanoseconds * 1e-9
        if (0 < stamp <= now + 0.1 and
                all(math.isfinite(value) for value in (pose.position.x, pose.position.y, pose.position.z))):
            self.visual_pose_stamp = max(self.visual_pose_stamp, stamp)

    def _local_pose(self, message: PoseStamped) -> None:
        self.local_pose = message

    def _setpoint_position(self, message: PoseStamped) -> None:
        self.setpoint_position = message

    def _setpoint_raw(self, message: PositionTarget) -> None:
        self.setpoint_raw = message

    def _range(self, source: str, message: Range) -> None:
        if math.isfinite(message.range) and message.min_range <= message.range <= message.max_range:
            self.ranges[source] = (message.range, time.monotonic())
        else:
            self.ranges.pop(source, None)

    def _range_m(self, now: float) -> float:
        for source in ("native", "mavros"):
            value, received = self.ranges.get(source, (math.inf, -math.inf))
            if now - received <= 1.0:
                return value
        return math.inf

    def _controlling(self, now: float) -> bool:
        return self.connected and self.armed and self.mode == "OFFBOARD" and (
            now - self.state_received <= FCU_STATE_TIMEOUT)

    def _clear_action(self) -> None:
        self.arm_started = None
        self.action_started = None
        self.action = None

    def _start_action(self, action: str, now: float) -> None:
        self.action = action
        self.action_started = now
        self.emergency_thrust = self.config.emergency_land_thrust
        self._publish_emergency()

    def _emergency_service(self, _request: Trigger.Request, response: Trigger.Response):
        now = time.monotonic()
        response.success = self._controlling(now)
        if response.success:
            if self.action is None:
                self._start_action("emergency_land", now)
            response.message = f"Failsafe action active: {self.action}"
        else:
            response.message = "Emergency landing requires a connected, armed FCU in OFFBOARD"
        return response

    def _service_call(self, client, request) -> None:
        pending = self._pending_calls.get(client)
        if pending is not None:
            previous, deadline = pending
            if not previous.done():
                if time.monotonic() < deadline:
                    return
                previous.cancel()
        if client.service_is_ready():
            self._pending_calls[client] = (client.call_async(request), time.monotonic() + 3.0)

    def _mode(self, mode: str) -> None:
        request = SetMode.Request()
        request.base_mode, request.custom_mode = 0, mode
        self._service_call(self.mode_client, request)

    def _arming(self, armed: bool) -> None:
        request = CommandBool.Request()
        request.value = armed
        self._service_call(self.arming_client, request)

    def _emergency_step(self, now: float) -> None:
        elapsed = now - self.action_started
        if self._range_m(now) < 0.1 or elapsed > self.config.emergency_land_decrease_thrust_after:
            self.emergency_thrust = max(0.0, self.emergency_thrust - 0.02)
        if self.emergency_thrust >= 0.03:
            request = SetAttitude.Request()
            request.roll = request.pitch = 0.0
            request.yaw = 0.0
            request.frame_id = "body"
            request.auto_arm = False
            request.thrust = self.emergency_thrust
            self._service_call(self.set_attitude_client, request)
        if self.emergency_thrust < 0.03 or elapsed > self.config.failsafe_disarm_timeout:
            self._arming(False)

    def _watchdog(self) -> None:
        now = time.monotonic()
        if not self._controlling(now):
            self._clear_action()
            return
        if self.arm_started is None:
            self.arm_started = now
        if not self.config.failsafe_enabled or self.action is not None:
            return
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        visual_age = max(0.0, ros_now - self.visual_pose_stamp) if self.visual_pose_stamp else math.inf
        target = max((self.setpoint_position, self.setpoint_raw), key=_stamp_seconds)
        position_delta = math.nan
        if (self.local_pose and target and
                self.local_pose.header.frame_id == target.header.frame_id and
                all(0 <= ros_now - _stamp_seconds(message) <= 1.0 for message in (self.local_pose, target))):
            position_delta = distance3d(_xyz(self.local_pose), _xyz(target))

        if self.config.failsafe_log_state:
            self.get_logger().info(
                f"armed={self.armed} mode={self.mode} visual_age={visual_age:.2f} "
                f"position_delta={position_delta:.2f} range={self._range_m(now):.2f} "
                f"action={self.config.failsafe_action}"
            )

        arm_age = now - self.arm_started
        decision = evaluate_watchdog(
            enabled=arm_age >= self.config.failsafe_vision_pose_delay_after_arm,
            mode=self.mode, armed=self.armed, arm_age=arm_age, visual_age=visual_age,
            visual_timeout=self.config.failsafe_vision_pose_timeout, position_delta=position_delta,
            position_delta_max=self.config.failsafe_position_delta_max, action=self.config.failsafe_action,
        )
        if decision.action:
            self._start_action(decision.action, now)
            self.get_logger().warning(f"Vision watchdog triggered {decision.action}")

    def _action_tick(self) -> None:
        now = time.monotonic()
        if not self._controlling(now):
            self._clear_action()
        if self.action == "emergency_land":
            self._emergency_step(now)
        elif self.action == "land":
            self._mode("AUTO.LAND")
        elif self.action == "disarm":
            self._arming(False)
        self._publish_emergency()

    def _publish_emergency(self) -> None:
        message = Bool()
        message.data = self.action is not None
        self.emergency_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FailsafeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

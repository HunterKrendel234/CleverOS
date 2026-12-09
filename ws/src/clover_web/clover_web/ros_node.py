"""ROS 2 subscriptions and thread-safe telemetry snapshots for the web API."""

from __future__ import annotations

import array
import json
import math
import threading
import time
from typing import Any

from clover_msgs.msg import LedState, MarkerArray, NavTarget
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State, StatusText
from rcl_interfaces.msg import Log as RosLog
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import BatteryState, CameraInfo, Image, Imu, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

from .critical import CriticalErrorStore, sensor_timeout_alerts
from .map_data import Marker, markers_from_ros_msg
from .telemetry import range_reading_status
from .transforms import FrameTransforms, quaternion_to_euler


_POSE_FRAMES = {
    "map", "odom", "base_link", "body", "main_camera_optical", "rangefinder",
    "aruco_map", "aruco_map_detected", "navigate_target",
}


def _stamp(message) -> tuple[int, int]:
    stamp = message.header.stamp
    return stamp.sec, stamp.nanosec


class DashboardNode(Node):
    def __init__(
        self,
        *,
        rangefinder_enabled: bool = True,
        camera_enabled: bool = True,
        stale_timeout_sec: float = 3.0,
    ) -> None:
        super().__init__("clover_web_backend")
        self._lock = threading.RLock()
        self._started_at = time.monotonic()
        self._rangefinder_enabled = rangefinder_enabled
        self._camera_enabled = camera_enabled
        self._stale_timeout_sec = max(0.1, float(stale_timeout_sec))
        self._critical_errors = CriticalErrorStore()
        self._tf: dict[str, tuple] = {}
        self._static_tf: dict[str, tuple] = {}
        self._static_tf_revision = 0
        self._fcu: dict[str, Any] = {"connected": False, "armed": False, "last_received": None}
        self._battery: dict[str, Any] = {"available": False, "percentage": None, "voltage": None, "cell_voltage": []}
        self._rangefinder: dict[str, Any] = {
            "enabled": rangefinder_enabled,
            "valid": False,
            "range_m": None,
            "min_range": 0.0,
            "max_range": 0.0,
            "status": "offline",
            "last_received": None,
            "last_healthy": None,
        }
        self._pose: dict[str, Any] | None = None
        self._imu_attitude: dict[str, Any] | None = None
        self._velocity: dict[str, Any] | None = None
        self._led: dict[str, Any] = {"effect": "off", "r": 96, "g": 104, "b": 120, "active": False}
        self._target_received = False
        self._target: dict[str, Any] = {
            "active": False,
            "frame_id": "",
            "marker_id": -1,
            "position_in_map": None,
        }
        self._calibration: dict[str, Any] = {
            "state": "waiting_boot",
            "paused": False,
            "seconds_until_next": None,
            "interval_sec": 120.0,
            "armed": False,
            "connected": False,
            "last_result": "",
            "last_completed_ts": None,
        }
        self._last_camera_frame: float | None = None
        self._map_image: Image | None = None
        self._map_markers: MarkerArray | None = None
        self._parsed_map_markers: tuple[MarkerArray, list[Marker]] | None = None
        self._topics: list[dict[str, str]] = []
        self._previews: dict[str, dict[str, Any]] = {}
        self._topic_refresh_lock = threading.Lock()
        self._next_topic_refresh = 0.0

        latest_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(State, "/mavros/state", self._on_fcu_state, latest_qos)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self._on_statustext, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/mavros/battery", self._on_battery, latest_qos)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, latest_qos)
        self.create_subscription(Imu, "/mavros/imu/data", self._on_imu, latest_qos)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._on_velocity, latest_qos)
        self.create_subscription(Range, "/rangefinder/range", self._on_range, latest_qos)
        self.create_subscription(CameraInfo, "/main_camera/camera_info", self._on_camera, latest_qos)
        led_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Image, "/aruco_map/image", self._on_map_image, led_qos)
        self.create_subscription(MarkerArray, "/aruco_map/map", self._on_map_markers, led_qos)
        self.create_subscription(LedState, "/led/state", self._on_led, led_qos)
        self.create_subscription(NavTarget, "/simple_offboard/target", self._on_target, led_qos)
        self.create_subscription(String, "/autocalib/status", self._on_calibration, led_qos)
        tf_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        static_tf_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, "/tf", self._on_tf, tf_qos)
        self.create_subscription(TFMessage, "/tf_static", self._on_static_tf, static_tf_qos)
        self._calibration_trigger_client = self.create_client(Trigger, "/autocalib/trigger")
        self._calibration_pause_client = self.create_client(SetBool, "/autocalib/set_paused")

    def _on_map_image(self, message: Image) -> None:
        with self._lock:
            self._map_image = message

    def map_image(self) -> Image | None:
        with self._lock:
            return self._map_image

    def _on_map_markers(self, message: MarkerArray) -> None:
        with self._lock:
            self._map_markers = message

    def map_markers(self) -> list[Marker] | None:
        with self._lock:
            message = self._map_markers
            if message is None:
                return None
            cached = self._parsed_map_markers
        if cached is not None and cached[0] is message:
            return list(cached[1])
        parsed = markers_from_ros_msg(message)
        with self._lock:
            if self._map_markers is message:
                self._parsed_map_markers = (message, parsed)
        return list(parsed)

    def _on_fcu_state(self, message: State) -> None:
        with self._lock:
            self._fcu = {
                "connected": bool(message.connected),
                "armed": bool(message.armed),
                "last_received": time.monotonic(),
            }

    def _on_statustext(self, message: StatusText) -> None:
        with self._lock:
            self._critical_errors.add_statustext(int(message.severity), message.text)

    def _on_battery(self, message: BatteryState) -> None:
        with self._lock:
            self._battery = {
                "available": True,
                "percentage": float(message.percentage),
                "voltage": float(message.voltage),
                "cell_voltage": [float(value) for value in message.cell_voltage],
            }

    def _on_range(self, message: Range) -> None:
        now = time.monotonic()
        value = float(message.range)
        minimum, maximum = float(message.min_range), float(message.max_range)
        status = range_reading_status(value, minimum, maximum)
        with self._lock:
            self._rangefinder.update(
                {
                    "valid": status == "valid",
                    "status": status,
                    "range_m": value if status == "valid" else None,
                    "last_received": now,
                    "min_range": minimum,
                    "max_range": maximum,
                }
            )
            if not math.isnan(value):
                self._rangefinder["last_healthy"] = now

    def _on_imu(self, message: Imu) -> None:
        q = message.orientation
        quaternion = (q.x, q.y, q.z, q.w)
        if message.orientation_covariance[0] == -1 or not 1e-12 <= math.hypot(*quaternion) < math.inf:
            return
        with self._lock:
            self._imu_attitude = {
                "quaternion": quaternion, "stamp": _stamp(message), "received_at": time.monotonic(),
            }

    def _on_pose(self, message: PoseStamped) -> None:
        p = message.pose.position
        q = message.pose.orientation
        if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))):
            return
        with self._lock:
            self._pose = {
                "frame_id": message.header.frame_id.lstrip("/") or "map",
                "x": float(p.x),
                "y": float(p.y),
                "z": float(p.z),
                "quaternion": (float(q.x), float(q.y), float(q.z), float(q.w)),
                "stamp": _stamp(message),
                "received_at": time.monotonic(),
            }

    def _on_velocity(self, message: TwistStamped) -> None:
        vector = message.twist.linear
        if not all(map(math.isfinite, (vector.x, vector.y, vector.z))):
            return
        with self._lock:
            self._velocity = {
                "frame_id": message.header.frame_id.lstrip("/") or "map",
                "vx": float(vector.x),
                "vy": float(vector.y),
                "vz": float(vector.z),
                "stamp": _stamp(message),
                "received_at": time.monotonic(),
            }

    def _on_camera(self, _message: Any) -> None:
        with self._lock:
            self._last_camera_frame = time.monotonic()

    def _on_led(self, message: LedState) -> None:
        with self._lock:
            self._led = {
                "effect": message.effect,
                "r": int(message.r),
                "g": int(message.g),
                "b": int(message.b),
                "active": bool(message.active),
            }

    def _on_target(self, message: NavTarget) -> None:
        point = message.position_in_map
        with self._lock:
            self._target_received = True
            self._target = {
                "active": bool(message.active),
                "frame_id": message.frame_id,
                "marker_id": int(message.marker_id),
                "position_in_map": {"x": point.x, "y": point.y, "z": point.z}
                if all(map(math.isfinite, (point.x, point.y, point.z))) else None,
            }

    def _on_calibration(self, message: String) -> None:
        try:
            value = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            self.get_logger().warning("Ignoring malformed /autocalib/status JSON")
            return
        if not isinstance(value, dict):
            return
        defaults = {
            "state": "waiting_boot",
            "paused": False,
            "seconds_until_next": None,
            "interval_sec": 120.0,
            "armed": False,
            "connected": False,
            "last_result": "",
            "last_completed_ts": None,
        }
        allowed_states = {"waiting_boot", "idle", "calibrating", "paused", "armed", "disconnected"}
        parsed = {**defaults, **{key: value.get(key, default) for key, default in defaults.items()}}
        if parsed["state"] not in allowed_states:
            parsed["state"] = "waiting_boot"
        parsed["paused"] = bool(parsed["paused"])
        parsed["armed"] = bool(parsed["armed"])
        parsed["connected"] = bool(parsed["connected"])
        parsed["last_result"] = str(parsed["last_result"] or "")
        with self._lock:
            self._calibration = parsed

    def calibration_trigger_future(self):
        if not self._calibration_trigger_client.service_is_ready():
            return None
        return self._calibration_trigger_client.call_async(Trigger.Request())

    def calibration_pause_future(self, paused: bool):
        if not self._calibration_pause_client.service_is_ready():
            return None
        request = SetBool.Request()
        request.data = bool(paused)
        return self._calibration_pause_client.call_async(request)

    def create_rosout_subscription(self, callback):
        """Create a temporary /rosout reader for an attached Logs client."""
        return self.create_subscription(RosLog, "/rosout", callback, 100)

    def destroy_rosout_subscription(self, subscription) -> None:
        self.destroy_subscription(subscription)

    def _on_tf(self, message: TFMessage) -> None:
        self._store_tf(message, static=False)

    def _on_static_tf(self, message: TFMessage) -> None:
        self._store_tf(message, static=True)

    def _store_tf(self, message: TFMessage, *, static: bool) -> None:
        received_at = None if static else time.monotonic()
        updates = {}
        for transform in message.transforms:
            child, parent = transform.child_frame_id.lstrip("/"), transform.header.frame_id.lstrip("/")
            if child not in _POSE_FRAMES or not parent or parent == child:
                continue
            p, q = transform.transform.translation, transform.transform.rotation
            translation, rotation = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
            if all(map(math.isfinite, (*translation, *rotation))):
                updates[child] = (parent, child, translation, rotation, _stamp(transform), received_at)
        if not updates:
            return
        with self._lock:
            if static:
                if any(self._static_tf.get(child) != edge for child, edge in updates.items()):
                    self._static_tf.update(updates)
                    self._static_tf_revision += 1
            else:
                self._tf.update(updates)

    def _refresh_topics(self) -> None:
        try:
            topics = [
                {"name": name, "type": ", ".join(types)}
                for name, types in self.get_topic_names_and_types()
                if self.get_publishers_info_by_topic(name)
            ]
        except Exception as exc:
            self.get_logger().warning(f"Unable to refresh topic list: {exc}")
            return
        with self._lock:
            self._topics = sorted(topics, key=lambda topic: topic["name"])
            active = {topic["name"] for topic in topics}
            if "/aruco_map/image" not in active:
                self._map_image = None
            if "/aruco_map/map" not in active:
                self._map_markers = None
                self._parsed_map_markers = None
            stale = [
                topic
                for topic, preview in self._previews.items()
                if topic not in active or time.monotonic() - preview["requested_at"] > 30.0
            ]
            subscriptions = [self._previews.pop(topic)["subscription"] for topic in stale]
        for subscription in subscriptions:
            self.destroy_subscription(subscription)

    def _refresh_topics_if_due(self) -> None:
        # This runs in the HTTP worker, outside the single-threaded ROS executor.
        with self._topic_refresh_lock:
            now = time.monotonic()
            if now >= self._next_topic_refresh:
                self._refresh_topics()
                self._next_topic_refresh = now + 3.0

    @staticmethod
    def _compact_message(value: Any, depth: int = 0) -> Any:
        if isinstance(value, bytes):
            return {"byte_length": len(value)}
        if isinstance(value, dict):
            if depth >= 5:
                return "…"
            return {str(key): DashboardNode._compact_message(item, depth + 1) for key, item in value.items()}
        if isinstance(value, (list, tuple, array.array)):
            if len(value) > 48:
                return {
                    "items": [DashboardNode._compact_message(item, depth + 1) for item in value[:48]],
                    "total_length": len(value),
                    "truncated": True,
                }
            return [DashboardNode._compact_message(item, depth + 1) for item in value]
        if isinstance(value, float) and not math.isfinite(value):
            return None
        return value

    def topic_preview(self, name: str) -> dict[str, Any] | None:
        """Create a bounded, best-effort subscription for an expanded topic row."""
        topic = "/" + name.strip("/")
        if topic == "/":
            return None
        now = time.monotonic()
        with self._lock:
            existing = self._previews.get(topic)
            if existing is not None:
                existing["requested_at"] = now
                message, received_at, type_name = (
                    existing["message"], existing["received_at"], existing["type"],
                )
        if existing is not None:
            return {
                "name": topic, "type": type_name, "received_at": received_at,
                "message": self._decode_preview(message) if message is not None else None,
            }
        with self._lock:
            if topic in self._previews:
                return {"name": topic, "type": self._previews[topic]["type"], "message": None}
            if len(self._previews) >= 16:
                oldest = min(self._previews, key=lambda key: self._previews[key]["requested_at"])
                removed = self._previews.pop(oldest)
                self.destroy_subscription(removed["subscription"])
            type_names = dict(self.get_topic_names_and_types()).get(topic)
            if not type_names:
                return None
            type_name = type_names[0]
            try:
                message_type = get_message(type_name)
            except (AttributeError, ImportError, ValueError) as exc:
                return {"name": topic, "type": type_name, "error": f"Message type unavailable: {exc}"}
            preview: dict[str, Any] = {
                "type": type_name,
                "message": None,
                "received_at": None,
                "requested_at": now,
                "subscription": None,
            }

            def receive(message: Any, topic_name: str = topic) -> None:
                with self._lock:
                    current = self._previews.get(topic_name)
                    if current is preview:
                        current["message"] = message
                        current["received_at"] = time.time()

            try:
                preview["subscription"] = self.create_subscription(
                    message_type, topic, receive, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                )
            except Exception as exc:
                return {"name": topic, "type": type_name, "error": f"Unable to subscribe: {exc}"}
            self._previews[topic] = preview
            return {"name": topic, "type": type_name, "message": None, "received_at": None}

    def _decode_preview(self, message: Any) -> Any:
        try:
            payload = getattr(message, "data", None)
            if payload is not None and hasattr(payload, "__len__") and len(payload) > 8192:
                decoded = {}
                for field_name in message.get_fields_and_field_types():
                    field_value = getattr(message, field_name)
                    if field_name == "data":
                        decoded[field_name] = {"length": len(payload), "truncated": True}
                    elif hasattr(field_value, "get_fields_and_field_types"):
                        decoded[field_name] = message_to_ordereddict(field_value)
                    else:
                        decoded[field_name] = self._compact_message(field_value)
            else:
                decoded = message_to_ordereddict(message)
            return self._compact_message(decoded)
        except Exception as exc:
            return {"error": f"Unable to decode message: {exc}"}

    def dismiss_error(self, code: str) -> bool:
        with self._lock:
            return self._critical_errors.dismiss(code)

    def pose_snapshot(self, static_revision: int | None) -> tuple[dict[str, Any], int]:
        """Copy the bounded latest slots. All entries except range are replaced on receipt."""
        with self._lock:
            now = time.monotonic()
            rangefinder = self._rangefinder
            fcu = self._fcu
            pose = {
                "sample_time": now,
                "pose": self._pose,
                "imu": self._imu_attitude,
                "velocity": self._velocity,
                "range": (rangefinder["range_m"], rangefinder["last_received"]),
                "led": self._led,
                "target": self._target if self._target_received else None,
                "armed": fcu["armed"] and now - (fcu["last_received"] or 0) <= self._stale_timeout_sec,
                "tf": tuple(self._tf.values()),
            }
            if static_revision != self._static_tf_revision:
                pose["static_tf"] = tuple(self._static_tf.values())
            return pose, self._static_tf_revision

    def status_snapshot(self, *, include_topics: bool = True) -> dict[str, Any]:
        if include_topics:
            self._refresh_topics_if_due()
        return self.snapshot(include_topics=include_topics, include_motion=False)

    def snapshot(self, *, include_topics: bool = True, include_motion: bool = True) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            fcu = dict(self._fcu)
            battery = {**self._battery, "cell_voltage": list(self._battery.get("cell_voltage", ()))}
            rangefinder = dict(self._rangefinder)
            if include_motion:
                pose, imu_attitude, velocity = self._pose, self._imu_attitude, self._velocity
                led, target = self._led, dict(self._target)
                if target.get("position_in_map") is not None:
                    target["position_in_map"] = dict(target["position_in_map"])
                target_received = self._target_received
                edges = tuple({**self._static_tf, **self._tf}.values())
            calibration = dict(self._calibration)
            last_camera = self._last_camera_frame
            topics = [dict(item) for item in self._topics] if include_topics else []
            map_stamp = self._map_image.header.stamp if self._map_image is not None else None
            px4_alerts = self._critical_errors.snapshot()

        fcu_age = now - (fcu["last_received"] or self._started_at)
        camera_age = now - (last_camera or self._started_at)
        range_age = now - (rangefinder["last_healthy"] or self._started_at)
        range_message_age = now - (rangefinder["last_received"] or self._started_at)
        if range_message_age > self._stale_timeout_sec:
            rangefinder.update(status="offline", valid=False, range_m=None)

        persistent = sensor_timeout_alerts(
            fcu_age=fcu_age,
            fcu_received=fcu["last_received"] is not None,
            fcu_connected=bool(fcu["connected"]),
            camera_age=camera_age,
            camera_enabled=self._camera_enabled,
            range_age=range_age,
            range_message_age=range_message_age,
            range_enabled=self._rangefinder_enabled,
            timeout_sec=self._stale_timeout_sec,
        )

        fcu_fresh = fcu["last_received"] is not None and fcu_age <= self._stale_timeout_sec
        fcu_connected = bool(fcu["connected"] and fcu_fresh)
        fcu_armed = bool(fcu["armed"] and fcu_fresh)
        if fcu_fresh:
            calibration["connected"] = fcu_connected
            calibration["armed"] = fcu_armed
            if fcu_armed and calibration.get("state") not in {"calibrating", "paused"}:
                calibration["state"] = "armed"
            elif not fcu_armed and calibration.get("state") == "armed":
                calibration["state"] = "idle" if fcu_connected else "disconnected"

        result = {
            "timestamp": time.time(),
            "fcu": {
                "connected": fcu_connected,
                "armed": fcu_armed,
                "age_sec": fcu_age,
            },
            "map_image_revision": f"{map_stamp.sec}-{map_stamp.nanosec}" if map_stamp else None,
            "battery": battery,
            "rangefinder": rangefinder,
            "calibration": calibration,
            "camera_age_sec": camera_age,
            "topics": topics,
            "persistent_errors": persistent,
            "transient_errors": px4_alerts,
        }

        if include_motion:
            result.update(self._legacy_motion(
                pose, imu_attitude, velocity, target, target_received, fcu["armed"], fcu_fresh, now, edges,
            ), led=dict(led))
        return result

    def _legacy_motion(self, pose, imu_attitude, velocity, target, target_received,
                       armed, fcu_fresh, now, edges):
        """Keep the internal formatted snapshot available to existing Python callers."""
        transforms = FrameTransforms()
        for parent, child, translation, rotation, _stamp, _received in edges:
            transforms.update(parent, child, translation, rotation)
        position = {"frame_id": "aruco_map", "x": 0.0, "y": 0.0, "z": 0.0}
        quaternion = (0.0, 0.0, 0.0, 1.0)
        if imu_attitude is not None and now - imu_attitude["received_at"] <= self._stale_timeout_sec:
            quaternion = imu_attitude["quaternion"]
        if pose is not None:
            source_frame = pose["frame_id"]
            raw_point = (pose["x"], pose["y"], pose["z"])
            point = transforms.transform_point(source_frame, "aruco_map", raw_point)
            aligned_frame = "aruco_map" if point is not None else source_frame
            point = point or raw_point
            position.update(
                frame_id=aligned_frame, x=point[0], y=point[1], z=point[2], received_at=pose["received_at"]
            )
            if now - pose["received_at"] <= self._stale_timeout_sec:
                orientation = transforms.transform_quaternion(source_frame, "aruco_map", pose["quaternion"])
                quaternion = orientation or pose["quaternion"]
        roll, pitch, yaw = quaternion_to_euler(quaternion)
        position.update(roll=roll, pitch=pitch, yaw=yaw)

        velocity_data = {"vx": 0.0, "vy": 0.0}
        if velocity is not None:
            raw_vector = (velocity["vx"], velocity["vy"], velocity["vz"])
            vector = transforms.transform_vector(velocity["frame_id"], "aruco_map", raw_vector)
            if vector is None:
                vector = raw_vector
            velocity_data = {"vx": vector[0], "vy": vector[1]}

        if target["active"] and target.get("position_in_map") is not None:
            goal = target["position_in_map"]
            transformed_goal = transforms.transform_point(
                "map", "aruco_map", (goal["x"], goal["y"], goal["z"])
            )
            if transformed_goal is not None:
                target["position_in_map"] = dict(zip(("x", "y", "z"), transformed_goal))
        elif not target_received and armed and fcu_fresh:
            target_origin = transforms.transform_point("navigate_target", "aruco_map", (0.0, 0.0, 0.0))
            if target_origin is not None:
                target["active"] = True
                target["frame_id"] = "navigate_target"
                target["marker_id"] = -1
                target["position_in_map"] = dict(zip(("x", "y", "z"), target_origin))

        return {"pose": position, "velocity": velocity_data, "target": target}

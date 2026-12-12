"""ROS-independent dashboard telemetry payload formatting."""

from __future__ import annotations

import math
from typing import Any

from .transforms import FrameTransforms, quaternion_normalize, transform_point


FCU_TITLE = "Нет связи с полётным контроллером"
CAMERA_TITLE = "Нет сигнала с камеры"
RANGE_TITLE = "Нет данных с лазерного дальномера"
BATTERY_TITLE = "Критический разряд батареи"
CPU_TITLE = "Перегрев Raspberry Pi"


def is_finite_number(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def battery_is_critical(voltage: float, percentage: float, cells: list[float] | None = None) -> bool:
    valid_cells = [float(value) for value in cells or () if is_finite_number(value) and float(value) > 0.0]
    if not valid_cells and is_finite_number(voltage) and float(voltage) == 0.0:
        return False
    if is_finite_number(percentage) and 0.0 <= float(percentage) < 0.15:
        return True
    if valid_cells:
        return min(valid_cells) < 3.3
    if not is_finite_number(voltage) or float(voltage) < 0.0:
        return False
    cell_count = max(1, round(float(voltage) / 3.7))
    return float(voltage) < 3.3 * cell_count


def range_is_valid(value: Any, minimum: float, maximum: float) -> bool:
    return is_finite_number(value) and minimum <= float(value) <= maximum and float(value) >= 0.0


def range_text(value: Any, valid: bool) -> str:
    return f"{float(value):.2f} м" if valid and is_finite_number(value) else "—"


def range_reading_status(value: float, minimum: float, maximum: float) -> str:
    if value == -math.inf:
        return "too_close"
    if value == math.inf:
        return "too_far"
    return "valid" if range_is_valid(value, minimum, maximum) else "invalid"


def status_payload(
    snapshot: dict[str, Any],
    *,
    wifi: dict[str, Any],
    aruco_map: dict[str, Any],
    cpu: dict[str, float | None],
    critical_errors: list[dict[str, Any]],
    image_version: str = "v1.0.0",
    features: dict[str, bool] | None = None,
) -> dict[str, Any]:
    battery = snapshot.get("battery") or {}
    range_data = snapshot.get("rangefinder") or {}
    valid_range = bool(range_data.get("valid"))
    range_status = range_data.get("status")
    formatted_range = range_text(range_data.get("range_m"), valid_range)
    if range_status == "too_close":
        formatted_range = f"< {range_data['min_range']:.2f} м"
    elif range_status == "too_far":
        formatted_range = f"> {range_data['max_range']:.2f} м"
    percent = battery.get("percentage")
    percent_value = float(percent) * 100.0 if is_finite_number(percent) and float(percent) >= 0.0 else None
    return {
        "timestamp": snapshot.get("timestamp"),
        "starting": bool(snapshot.get("starting")),
        "image_version": image_version,
        "fcu": snapshot.get("fcu", {"connected": False, "armed": False}),
        "wifi": wifi,
        "aruco_map": {
            "enabled": bool(aruco_map.get("enabled")),
            "image_revision": snapshot.get("map_image_revision") if aruco_map.get("enabled") else None,
            "marker_revision": aruco_map.get("marker_revision"),
            "filename": aruco_map.get("filename", ""),
            "marker_size_m": aruco_map.get("marker_size_m", 0.0),
            "marker_sizes_m": aruco_map.get("marker_sizes_m", []),
            "marker_count": aruco_map.get("marker_count", 0),
            "dictionary": aruco_map.get("dictionary"),
            "parameters": aruco_map.get("parameters", {}),
        },
        "battery": {
            "available": bool(battery.get("available")),
            "percentage": percent_value,
            "voltage": float(battery["voltage"]) if is_finite_number(battery.get("voltage")) else None,
        },
        "rangefinder": {
            "enabled": bool(range_data.get("enabled")),
            "valid": valid_range,
            "status": range_status,
            "range_m": range_data.get("range_m") if valid_range else None,
            "formatted": formatted_range,
        },
        "cpu": cpu,
        "topics": snapshot.get("topics", []),
        "calibration": snapshot.get(
            "calibration",
            {
                "state": "waiting_boot",
                "paused": False,
                "seconds_until_next": None,
                "interval_sec": 120.0,
                "armed": False,
                "connected": False,
                "last_result": "",
                "last_completed_ts": None,
            },
        ),
        "features": {
            "camera": bool((features or {}).get("camera", True)),
            "optical_flow": bool((features or {}).get("optical_flow", True)),
            "aruco_detect": bool((features or {}).get("aruco_detect", False)),
            "aruco_map": bool((features or {}).get("aruco_map", False)),
        },
        "critical_errors": critical_errors,
    }


def _recent(received_at: float | None, now: float, timeout: float = 0.5) -> bool:
    return received_at is not None and 0.0 <= now - received_at <= timeout


def telemetry_3d_payload(
    snapshot: dict[str, Any], *, aruco_map_enabled: bool, range_timeout_sec: float,
) -> dict[str, Any]:
    """Resolve one scene sample in ROS coordinates for the browser and calibration view."""
    now = snapshot["sample_time"]
    pose = snapshot["pose"]
    imu = snapshot["imu"]
    local_attitude = None
    if imu and _recent(imu["received_at"], now):
        local_attitude = quaternion_normalize(imu["quaternion"])
    elif pose and pose["quaternion"] is not None and _recent(pose["received_at"], now):
        local_attitude = quaternion_normalize(pose["quaternion"])

    range_data = snapshot["rangefinder"]
    range_m = range_data["range_m"] if (
        range_data["enabled"] and range_data["valid"]
        and _recent(range_data["last_received"], now, range_timeout_sec)
    ) else None
    local_frame = pose["frame_id"] if pose else "map"
    velocity = snapshot["velocity"]
    velocity = velocity if velocity and _recent(velocity["received_at"], now) else None
    transforms = FrameTransforms()
    if aruco_map_enabled or (velocity and velocity["frame_id"] != local_frame):
        edges = {edge[1]: edge for edge in snapshot["tf"] if edge[4] is None or _recent(edge[4], now)}
        for parent, child, translation, rotation, received_at in edges.values():
            transforms.update(parent, child, translation, rotation, live=received_at is not None)

    observation = None
    scene_frame = local_frame
    if aruco_map_enabled:
        # VPE publishes a static offset separately from the live camera-to-board TF.
        # aruco_map_detected uses the original marker coordinates of the same board.
        for map_frame in ("aruco_map_detected", "aruco_map"):
            observation = transforms.lookup("base_link", map_frame, live_anchor=True)
            if observation is not None:
                scene_frame = map_frame
                break

    range_ray = target = None
    if observation is None:
        z = range_m if range_m is not None else (pose["z"] if pose else 0.0)
        position, quaternion = (0.0, 0.0, max(0.0, z)), local_attitude
    else:
        position, quaternion = observation
        quaternion = quaternion_normalize(quaternion)
        if range_m is not None:
            sensor = transforms.lookup(range_data["frame_id"], "base_link")
            if sensor is None:
                origin, hit = (0.0, 0.0, 0.0), (0.0, 0.0, -range_m)
            else:
                origin = sensor[0]
                hit = transform_point(sensor, (range_m, 0.0, 0.0))
            range_ray = transform_point(observation, origin), transform_point(observation, hit)

        goal = snapshot["target"]
        if goal and goal["active"] and goal["position_in_map"] is not None:
            point = goal["position_in_map"]
            point = transforms.transform_point("map", scene_frame, (point["x"], point["y"], point["z"]))
            if point is not None:
                target = {"position": point, "marker_id": goal["marker_id"]}
        elif goal is None and snapshot["armed"]:
            target_tf = transforms.lookup("navigate_target", scene_frame)
            if target_tf is not None:
                target = {"position": target_tf[0], "marker_id": -1}

    scene_velocity = None
    if velocity:
        vector = velocity["vx"], velocity["vy"], velocity["vz"]
        scene_velocity = vector if velocity["frame_id"] == scene_frame else transforms.transform_vector(
            velocity["frame_id"], scene_frame, vector,
        )

    return {
        "sample_time": now,
        "mode": "flow" if observation is None else "aruco",
        "frame_id": scene_frame,
        "position": position,
        "quaternion": quaternion,
        "local_attitude": local_attitude,
        "velocity": scene_velocity,
        "range_m": range_m,
        "range_ray": range_ray,
        "led": snapshot["led"],
        "target": target,
    }

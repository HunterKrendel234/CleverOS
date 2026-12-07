"""ROS-independent dashboard telemetry payload formatting."""

from __future__ import annotations

import math
from typing import Any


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
    if is_finite_number(percentage) and 0.0 <= float(percentage) < 0.15:
        return True
    if cells:
        valid_cells = [float(value) for value in cells if is_finite_number(value) and float(value) >= 0.0]
        return bool(valid_cells) and min(valid_cells) < 3.3
    if not is_finite_number(voltage) or float(voltage) < 0.0:
        return False
    cell_count = max(1, round(float(voltage) / 3.7))
    return float(voltage) < 3.3 * cell_count


def range_is_valid(value: Any, minimum: float, maximum: float) -> bool:
    return is_finite_number(value) and minimum <= float(value) <= maximum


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


def telemetry_3d_payload(snapshot: dict[str, Any]) -> dict[str, Any]:
    pose = snapshot.get("pose") or {}
    range_data = snapshot.get("rangefinder") or {}
    velocity = snapshot.get("velocity") or {}
    led = snapshot.get("led") or {"effect": "off", "r": 96, "g": 104, "b": 120, "active": False}
    target = snapshot.get("target") or {"active": False, "marker_id": -1, "position_in_map": None}
    pose_z = float(pose.get("z", 0.0)) if is_finite_number(pose.get("z")) else 0.0
    range_valid = bool(range_data.get("valid")) and is_finite_number(range_data.get("range_m"))
    altitude = float(range_data["range_m"]) if range_valid else pose_z
    vx = float(velocity.get("vx", 0.0)) if is_finite_number(velocity.get("vx")) else 0.0
    vy = float(velocity.get("vy", 0.0)) if is_finite_number(velocity.get("vy")) else 0.0
    raw_target_point = target.get("position_in_map")
    target_point = None
    if isinstance(raw_target_point, dict):
        target_point = {
            key: float(raw_target_point[key]) if is_finite_number(raw_target_point.get(key)) else 0.0
            for key in ("x", "y", "z")
        }
    return {
        "timestamp": snapshot.get("timestamp"),
        "frame_id": pose.get("frame_id", ""),
        "position": {
            "x": float(pose.get("x", 0.0)) if is_finite_number(pose.get("x")) else 0.0,
            "y": float(pose.get("y", 0.0)) if is_finite_number(pose.get("y")) else 0.0,
            "z": altitude,
        },
        "pose_z": pose_z,
        "range_valid": range_valid,
        "roll": float(pose["roll"]) if is_finite_number(pose.get("roll")) else 0.0,
        "pitch": float(pose["pitch"]) if is_finite_number(pose.get("pitch")) else 0.0,
        "yaw": float(pose["yaw"]) if is_finite_number(pose.get("yaw")) else 0.0,
        "velocity": {"vx": vx, "vy": vy},
        "speed_m_s": math.hypot(vx, vy),
        "led": {
            "effect": led.get("effect", "off"),
            "r": int(led.get("r", 96)),
            "g": int(led.get("g", 104)),
            "b": int(led.get("b", 120)),
            "active": bool(led.get("active", False)),
        },
        "target": {
            "active": bool(target.get("active", False)),
            "marker_id": int(target.get("marker_id", -1)),
            "frame_id": target.get("frame_id", ""),
            "position_in_map": target_point,
        },
    }

"""Clover ArUco map parsing, image bounds math, and offline SVG preview rendering."""

from __future__ import annotations

from dataclasses import dataclass
import html
import math
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Marker:
    marker_id: int
    length: float
    x: float
    y: float
    z: float
    yaw: float
    pitch: float
    roll: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.marker_id,
            "length": self.length,
            "x": self.x,
            "y": self.y,
            "z": self.z,
            "yaw": self.yaw,
            "pitch": self.pitch,
            "roll": self.roll,
            "position": {"x": self.x, "y": self.y, "z": self.z},
            "orientation": {"yaw": self.yaw, "pitch": self.pitch, "roll": self.roll},
        }


def parse_map_text(text: str) -> list[Marker]:
    """Parse Clover rows: id, length, x, y, z, yaw, pitch, roll."""
    markers: list[Marker] = []
    for line_number, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        fields = line.split()
        if len(fields) != 8:
            raise ValueError(f"line {line_number}: expected 8 fields, got {len(fields)}")
        try:
            marker_id = int(fields[0])
            length, x, y, z, yaw, pitch, roll = map(float, fields[1:])
        except ValueError as exc:
            raise ValueError(f"line {line_number}: invalid marker value") from exc
        values = (length, x, y, z, yaw, pitch, roll)
        if not all(math.isfinite(value) for value in values) or length <= 0.0:
            raise ValueError(f"line {line_number}: marker values must be finite and length positive")
        markers.append(Marker(marker_id, *values))
    return markers


def load_map_file(path: Path) -> list[Marker]:
    return parse_map_text(path.read_text(encoding="utf-8"))


def compute_map_image_bounds(
    markers: list[Marker],
    *,
    size: int = 2000,
    margin: int = 100,
) -> dict[str, float]:
    """Compute world-space center and square extent matching ArucoMapNode::publish_map_image()."""
    min_x = 0.0
    max_x = 0.0
    min_y = 0.0
    max_y = 0.0
    for marker in markers:
        half = marker.length / 2.0
        cos_y = math.cos(marker.yaw)
        sin_y = math.sin(marker.yaw)
        for dx, dy in ((-half, half), (half, half), (half, -half), (-half, -half)):
            wx = marker.x + dx * cos_y - dy * sin_y
            wy = marker.y + dx * sin_y + dy * cos_y
            min_x = min(min_x, wx)
            max_x = max(max_x, wx)
            min_y = min(min_y, wy)
            max_y = max(max_y, wy)
    span_x = max_x - min_x
    span_y = max_y - min_y
    max_span = max(span_x, span_y, 0.1)
    scale = (size - 2 * margin) / max_span
    world_size = size / scale
    center_x = (min_x + max_x) / 2.0
    center_y = (min_y + max_y) / 2.0
    return {
        "center_x": center_x,
        "center_y": center_y,
        "world_size": world_size,
        "min_x": min_x,
        "max_x": max_x,
        "min_y": min_y,
        "max_y": max_y,
    }


def load_map_info(config: dict[str, Any], maps_dir: Path) -> dict[str, Any]:
    map_settings = config.get("aruco_map", {}) or {}
    detect_settings = config.get("aruco_detect", {}) or {}
    filename = str(map_settings.get("map_file", "map.txt"))
    base = maps_dir.resolve()
    path = (base / filename).resolve()
    if not path.is_relative_to(base):
        raise ValueError("configured ArUco map must stay within the maps directory")
    markers = load_map_file(path) if path.is_file() else []
    sizes = sorted({round(marker.length, 6) for marker in markers})
    return {
        "enabled": bool(config.get("features", {}).get("aruco", True)),
        "filename": path.name,
        "frame_id": str(map_settings.get("frame_id", "aruco_map")),
        "dictionary": int(map_settings.get("dictionary", detect_settings.get("dictionary", 2))),
        "marker_size_m": float(sizes[0] if sizes else detect_settings.get("length", 0.0)),
        "marker_sizes_m": sizes,
        "marker_count": len(markers),
        "image_bounds": compute_map_image_bounds(markers) if markers else None,
        "parameters": {
            "dictionary": int(map_settings.get("dictionary", detect_settings.get("dictionary", 2))),
            "markers_parent_frame": str(map_settings.get("markers_parent_frame", "aruco_map")),
            "flip_vertical": bool(map_settings.get("flip_vertical", False)),
            "auto_flip": bool(map_settings.get("auto_flip", False)),
            "estimate_poses": bool(detect_settings.get("estimate_poses", True)),
            "send_tf": bool(detect_settings.get("send_tf", True)),
        },
        "markers": [marker.to_dict() for marker in markers],
    }


def render_map_svg(map_info: dict[str, Any], width: int = 720, height: int = 440) -> str:
    """Render a top-down preview with yaw-rotated marker squares and labels."""
    markers = map_info.get("markers", [])
    padding = 44.0
    coordinates = []
    for marker in markers:
        half = float(marker["length"]) / 2.0
        yaw = float(marker["yaw"])
        for dx, dy in ((-half, -half), (half, -half), (half, half), (-half, half)):
            coordinates.append(
                (
                    float(marker["x"]) + dx * math.cos(yaw) - dy * math.sin(yaw),
                    float(marker["y"]) + dx * math.sin(yaw) + dy * math.cos(yaw),
                )
            )
    if coordinates:
        min_x = min(point[0] for point in coordinates)
        max_x = max(point[0] for point in coordinates)
        min_y = min(point[1] for point in coordinates)
        max_y = max(point[1] for point in coordinates)
    else:
        min_x = min_y = -0.5
        max_x = max_y = 0.5
    span_x, span_y = max(max_x - min_x, 0.2), max(max_y - min_y, 0.2)
    scale = min((width - padding * 2) / span_x, (height - padding * 2) / span_y)
    center_x = (min_x + max_x) / 2.0
    center_y = (min_y + max_y) / 2.0

    def project(x: float, y: float) -> tuple[float, float]:
        return width / 2 + (x - center_x) * scale, height / 2 - (y - center_y) * scale

    shapes = []
    for marker in markers:
        half = float(marker["length"]) / 2.0
        yaw = float(marker["yaw"])
        corners = []
        for dx, dy in ((-half, -half), (half, -half), (half, half), (-half, half)):
            x = float(marker["x"]) + dx * math.cos(yaw) - dy * math.sin(yaw)
            y = float(marker["y"]) + dx * math.sin(yaw) + dy * math.cos(yaw)
            corners.append(project(x, y))
        points = " ".join(f"{x:.2f},{y:.2f}" for x, y in corners)
        label_x, label_y = project(float(marker["x"]), float(marker["y"]))
        shapes.append(
            f'<polygon points="{points}" class="marker" data-marker-id="{int(marker["id"])}" />'
            f'<text x="{label_x:.2f}" y="{label_y:.2f}" class="marker-label" fill="#d4d4d8" stroke="none" '
            f'font-family="system-ui,sans-serif" font-size="13" text-anchor="middle" dominant-baseline="central">{int(marker["id"])}</text>'
        )
    title = html.escape(str(map_info.get("filename", "ArUco map")))
    empty = '<text x="360" y="220" class="empty">Карта меток пуста</text>' if not markers else ""
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" role="img" aria-label="{title}">'
        '<rect width="100%" height="100%" rx="8" fill="#141417"/>'
        '<g stroke="#3f3f46" stroke-width="1" opacity=".6">'
        f'<path d="M {width/2:.1f} 20 V {height-20} M 20 {height/2:.1f} H {width-20}"/>'
        '</g><g fill="none" stroke="#a1a1aa" stroke-width="1.8">'
        + "".join(shapes)
        + '</g><g fill="#d4d4d8" font-family="system-ui,sans-serif" font-size="13" text-anchor="middle" dominant-baseline="central">'
        + empty
        + '</g></svg>'
    )

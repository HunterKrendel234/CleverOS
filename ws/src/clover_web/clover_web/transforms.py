"""Small TF graph for converting dashboard telemetry into ArUco-map coordinates."""

from __future__ import annotations

from collections import deque
import math
from typing import Iterable


Quaternion = tuple[float, float, float, float]
Vector3 = tuple[float, float, float]
Transform = tuple[Vector3, Quaternion]
IDENTITY: Transform = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def quaternion_normalize(value: Iterable[float]) -> Quaternion:
    x, y, z, w = (float(part) for part in value)
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    return x / norm, y / norm, z / norm, w / norm


def quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quaternion_rotate(q: Quaternion, vector: Vector3) -> Vector3:
    x, y, z, w = quaternion_normalize(q)
    vx, vy, vz = vector
    # q*v*q^-1, expanded to avoid allocating intermediate quaternions.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def transform_point(transform: Transform, point: Vector3) -> Vector3:
    (tx, ty, tz), rotation = transform
    x, y, z = quaternion_rotate(rotation, point)
    return x + tx, y + ty, z + tz


class FrameTransforms:
    """Resolve ROS transforms, distinguishing live TF from static alignment."""

    def __init__(self) -> None:
        self._neighbors: dict[str, dict[str, tuple[Transform, bool]]] = {}

    def update(
        self, parent: str, child: str, translation: Vector3, rotation: Quaternion, *, live: bool = False,
    ) -> None:
        parent, child = parent.lstrip("/"), child.lstrip("/")
        if not parent or not child or parent == child:
            return
        rotation = quaternion_normalize(rotation)
        x, y, z, w = rotation
        inverse = (-x, -y, -z, w)
        tx, ty, tz = translation
        inverse_translation = quaternion_rotate(inverse, (-tx, -ty, -tz))
        self._neighbors.setdefault(child, {})[parent] = ((translation, rotation), live)
        self._neighbors.setdefault(parent, {})[child] = ((inverse_translation, inverse), live)

    def lookup(self, source: str, target: str, *, live_anchor: bool = False) -> Transform | None:
        """Return the source pose in target, optionally requiring live TF at the target."""
        source, target = source.lstrip("/"), target.lstrip("/")
        if not source or not target:
            return None
        if source == target:
            return None if live_anchor else IDENTITY
        queue = deque([(source, IDENTITY)])
        visited = {source}
        while queue:
            frame, (position, orientation) = queue.popleft()
            for neighbor, (edge, live) in self._neighbors.get(frame, {}).items():
                if neighbor in visited or (neighbor == target and live_anchor and not live):
                    continue
                result = transform_point(edge, position), quaternion_multiply(edge[1], orientation)
                if neighbor == target:
                    return result
                visited.add(neighbor)
                queue.append((neighbor, result))
        return None

    def transform_point(self, source: str, target: str, point: Vector3) -> Vector3 | None:
        transform = self.lookup(source, target)
        return transform_point(transform, point) if transform is not None else None

    def transform_vector(self, source: str, target: str, vector: Vector3) -> Vector3 | None:
        transform = self.lookup(source, target)
        return quaternion_rotate(transform[1], vector) if transform is not None else None


def quaternion_to_euler(value: Quaternion) -> tuple[float, float, float]:
    x, y, z, w = quaternion_normalize(value)
    sin_roll_cos_pitch = 2.0 * (w * x + y * z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll_cos_pitch, cos_roll_cos_pitch)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sin_pitch) if abs(sin_pitch) >= 1.0 else math.asin(sin_pitch)
    sin_yaw_cos_pitch = 2.0 * (w * z + x * y)
    cos_yaw_cos_pitch = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw_cos_pitch, cos_yaw_cos_pitch)
    return roll, pitch, yaw

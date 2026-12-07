"""Small TF graph for converting dashboard telemetry into ArUco-map coordinates."""

from __future__ import annotations

from collections import deque
import math
from typing import Iterable


Quaternion = tuple[float, float, float, float]
Vector3 = tuple[float, float, float]


def quaternion_normalize(value: Iterable[float]) -> Quaternion:
    x, y, z, w = (float(part) for part in value)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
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


class FrameTransforms:
    """Store TF edges and transform points/vectors/quaternions with BFS."""

    def __init__(self) -> None:
        self._edges: dict[tuple[str, str], tuple[Vector3, Quaternion]] = {}

    def copy(self) -> "FrameTransforms":
        clone = FrameTransforms()
        clone._edges = dict(self._edges)
        return clone

    def update(self, parent: str, child: str, translation: Vector3, rotation: Quaternion) -> None:
        parent, child = parent.lstrip("/"), child.lstrip("/")
        if not parent or not child or parent == child:
            return
        self._edges[(parent, child)] = (translation, quaternion_normalize(rotation))

    def _path(self, source: str, target: str) -> list[tuple[Quaternion, Vector3]] | None:
        source, target = source.lstrip("/"), target.lstrip("/")
        if not source or not target:
            return None
        if source == target:
            return []
        adjacency: dict[str, list[tuple[str, Quaternion, Vector3]]] = {}
        for (parent, child), (translation, rotation) in self._edges.items():
            adjacency.setdefault(child, []).append((parent, rotation, translation))
            inverse = (-rotation[0], -rotation[1], -rotation[2], rotation[3])
            inverse_translation = quaternion_rotate(inverse, tuple(-value for value in translation))
            adjacency.setdefault(parent, []).append((child, inverse, inverse_translation))
        queue = deque([(source, [])])
        visited = {source}
        while queue:
            frame, path = queue.popleft()
            for neighbor, rotation, translation in adjacency.get(frame, []):
                if neighbor in visited:
                    continue
                next_path = path + [(rotation, translation)]
                if neighbor == target:
                    return next_path
                visited.add(neighbor)
                queue.append((neighbor, next_path))
        return None

    def transform_point(self, source: str, target: str, point: Vector3) -> Vector3 | None:
        path = self._path(source, target)
        if path is None:
            return None
        transformed = point
        for rotation, translation in path:
            rotated = quaternion_rotate(rotation, transformed)
            transformed = tuple(rotated[index] + translation[index] for index in range(3))
        return transformed

    def transform_vector(self, source: str, target: str, vector: Vector3) -> Vector3 | None:
        path = self._path(source, target)
        if path is None:
            return None
        transformed = vector
        for rotation, _translation in path:
            transformed = quaternion_rotate(rotation, transformed)
        return transformed

    def transform_quaternion(self, source: str, target: str, value: Quaternion) -> Quaternion | None:
        path = self._path(source, target)
        if path is None:
            return None
        transformed = quaternion_normalize(value)
        for rotation, _translation in path:
            transformed = quaternion_normalize(quaternion_multiply(rotation, transformed))
        return transformed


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

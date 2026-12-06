"""Pure NumPy ROS tf.transformations compatibility module."""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

_EPS = np.finfo(float).eps * 4.0

_NEXT_AXIS = [1, 2, 0, 1]
_AXES2TUPLE = {
    "sxyz": (0, 0, 0, 0), "sxyx": (0, 0, 1, 0), "sxzy": (0, 1, 0, 0), "sxzx": (0, 1, 1, 0),
    "syzx": (1, 0, 0, 0), "syzy": (1, 0, 1, 0), "syxz": (1, 1, 0, 0), "syxy": (1, 1, 1, 0),
    "szxy": (2, 0, 0, 0), "szxz": (2, 0, 1, 0), "szyx": (2, 1, 0, 0), "szyz": (2, 1, 1, 0),
    "rzyx": (0, 0, 0, 1), "rxyx": (0, 0, 1, 1), "ryzx": (0, 1, 0, 1), "rxzx": (0, 1, 1, 1),
    "rxzy": (1, 0, 0, 1), "ryzy": (1, 0, 1, 1), "rzxy": (1, 1, 0, 1), "ryxy": (1, 1, 1, 1),
    "ryxz": (2, 0, 0, 1), "rzxz": (2, 0, 1, 1), "rxyz": (2, 1, 0, 1), "rzyz": (2, 1, 1, 1),
}


def unit_vector(data: Sequence[float]) -> np.ndarray:
    vec = np.array(data, dtype=np.float64, copy=True)
    norm = float(np.linalg.norm(vec))
    return vec / norm if norm > _EPS else vec


def identity_matrix() -> np.ndarray:
    return np.identity(4, dtype=np.float64)


def translation_matrix(direction: Sequence[float]) -> np.ndarray:
    mat = np.identity(4, dtype=np.float64)
    mat[:3, 3] = direction[:3]
    return mat


def translation_from_matrix(matrix: np.ndarray) -> np.ndarray:
    return np.array(matrix, copy=False)[:3, 3].copy()


def quaternion_matrix(quaternion: Sequence[float]) -> np.ndarray:
    qx, qy, qz, qw = [float(v) for v in quaternion]
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n < _EPS:
        return np.identity(4, dtype=np.float64)
    s = 2.0 / n
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return np.array(
        [
            [1.0 - (yy + zz), xy - wz, xz + wy, 0.0],
            [xy + wz, 1.0 - (xx + zz), yz - wx, 0.0],
            [xz - wy, yz + wx, 1.0 - (xx + yy), 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def quaternion_from_matrix(matrix: np.ndarray) -> np.ndarray:
    m = np.array(matrix, dtype=np.float64, copy=False)[:3, :3]
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s
    return np.array([qx, qy, qz, qw], dtype=np.float64)


def euler_matrix(ai: float, aj: float, ak: float, axes: str = "sxyz") -> np.ndarray:
    firstaxis, parity, repetition, frame = _AXES2TUPLE[axes]
    i = firstaxis
    j = _NEXT_AXIS[i + parity]
    k = _NEXT_AXIS[i - parity + 1]
    if frame:
        ai, ak = ak, ai
    if parity:
        ai, aj, ak = -ai, -aj, -ak
    si, sj, sk = math.sin(ai), math.sin(aj), math.sin(ak)
    ci, cj, ck = math.cos(ai), math.cos(aj), math.cos(ak)
    cc, cs = ci * ck, ci * sk
    sc, ss = si * ck, si * sk
    mat = np.identity(4, dtype=np.float64)
    if repetition:
        mat[i, i] = cj
        mat[i, j] = sj * si
        mat[i, k] = sj * ci
        mat[j, i] = sj * sk
        mat[j, j] = -cj * ss + cc
        mat[j, k] = -cj * cs - sc
        mat[k, i] = -sj * ck
        mat[k, j] = cj * sc + cs
        mat[k, k] = cj * cc - ss
    else:
        mat[i, i] = cj * ck
        mat[i, j] = sj * sc - cs
        mat[i, k] = sj * cc + ss
        mat[j, i] = cj * sk
        mat[j, j] = sj * ss + cc
        mat[j, k] = sj * cs - sc
        mat[k, i] = -sj
        mat[k, j] = cj * si
        mat[k, k] = cj * ci
    return mat


def euler_from_matrix(matrix: np.ndarray, axes: str = "sxyz") -> tuple[float, float, float]:
    firstaxis, parity, repetition, frame = _AXES2TUPLE[axes]
    i = firstaxis
    j = _NEXT_AXIS[i + parity]
    k = _NEXT_AXIS[i - parity + 1]
    m = np.array(matrix, dtype=np.float64, copy=False)[:3, :3]
    if repetition:
        sy = math.sqrt(m[i, j] * m[i, j] + m[i, k] * m[i, k])
        if sy > _EPS:
            ax = math.atan2(m[i, j], m[i, k])
            ay = math.atan2(sy, m[i, i])
            az = math.atan2(m[j, i], -m[k, i])
        else:
            ax = math.atan2(-m[j, k], m[j, j])
            ay = math.atan2(sy, m[i, i])
            az = 0.0
    else:
        cy = math.sqrt(m[i, i] * m[i, i] + m[j, i] * m[j, i])
        if cy > _EPS:
            ax = math.atan2(m[k, j], m[k, k])
            ay = math.atan2(-m[k, i], cy)
            az = math.atan2(m[j, i], m[i, i])
        else:
            ax = math.atan2(-m[j, k], m[j, j])
            ay = math.atan2(-m[k, i], cy)
            az = 0.0
    if parity:
        ax, ay, az = -ax, -ay, -az
    if frame:
        ax, az = az, ax
    return ax, ay, az


def euler_from_quaternion(quaternion: Sequence[float], axes: str = "sxyz") -> tuple[float, float, float]:
    return euler_from_matrix(quaternion_matrix(quaternion), axes)


def quaternion_from_euler(ai: float, aj: float, ak: float, axes: str = "sxyz") -> np.ndarray:
    return quaternion_from_matrix(euler_matrix(ai, aj, ak, axes))


def quaternion_multiply(q1: Sequence[float], q0: Sequence[float]) -> np.ndarray:
    x0, y0, z0, w0 = [float(v) for v in q0]
    x1, y1, z1, w1 = [float(v) for v in q1]
    return np.array(
        [
            x1 * w0 + y1 * z0 - z1 * y0 + w1 * x0,
            -x1 * z0 + y1 * w0 + z1 * x0 + w1 * y0,
            x1 * y0 - y1 * x0 + z1 * w0 + w1 * z0,
            -x1 * x0 - y1 * y0 - z1 * z0 + w1 * w0,
        ],
        dtype=np.float64,
    )


def quaternion_conjugate(quaternion: Sequence[float]) -> np.ndarray:
    x, y, z, w = [float(v) for v in quaternion]
    return np.array([-x, -y, -z, w], dtype=np.float64)


def quaternion_inverse(quaternion: Sequence[float]) -> np.ndarray:
    q = np.array(quaternion, dtype=np.float64)
    return quaternion_conjugate(q) / float(np.dot(q, q))


def quaternion_slerp(q0: Sequence[float], q1: Sequence[float], fraction: float) -> np.ndarray:
    v0 = unit_vector(q0)
    v1 = unit_vector(q1)
    dot = float(np.dot(v0, v1))
    if dot < 0.0:
        v1 = -v1
        dot = -dot
    if dot > 0.9995:
        return unit_vector(v0 + float(fraction) * (v1 - v0))
    theta0 = math.acos(max(-1.0, min(1.0, dot)))
    sin0 = math.sin(theta0)
    s0 = math.sin((1.0 - float(fraction)) * theta0) / sin0
    s1 = math.sin(float(fraction) * theta0) / sin0
    return unit_vector(s0 * v0 + s1 * v1)


def concatenate_matrices(*matrices: np.ndarray) -> np.ndarray:
    out = np.identity(4, dtype=np.float64)
    for m in matrices:
        out = np.dot(out, m)
    return out


def inverse_matrix(matrix: np.ndarray) -> np.ndarray:
    return np.linalg.inv(matrix)

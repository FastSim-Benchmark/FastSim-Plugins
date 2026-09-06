"""Numerical transform helpers with explicit xyzw quaternion conventions."""

from __future__ import annotations

import math

import numpy as np
import numpy.typing as npt

FloatArray = npt.NDArray[np.float64]


def identity_transform() -> FloatArray:
    return np.eye(4, dtype=np.float64)


def origin_transform(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> FloatArray:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = np.array(
        (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        ),
        dtype=np.float64,
    )
    result = identity_transform()
    result[:3, :3] = rotation
    result[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return result


def revolute_transform(axis: tuple[float, float, float], angle_rad: float) -> FloatArray:
    x, y, z = axis
    skew = np.array(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)), dtype=np.float64)
    rotation = np.eye(3, dtype=np.float64) + math.sin(angle_rad) * skew + (1.0 - math.cos(angle_rad)) * (
        skew @ skew
    )
    result = identity_transform()
    result[:3, :3] = rotation
    return result


def prismatic_transform(axis: tuple[float, float, float], distance_m: float) -> FloatArray:
    result = identity_transform()
    result[:3, 3] = np.asarray(axis, dtype=np.float64) * distance_m
    return result


def matrix_to_quat_xyzw(rotation: FloatArray) -> tuple[float, float, float, float]:
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = float(rotation[2, 1] - rotation[1, 2]) / scale
        y = float(rotation[0, 2] - rotation[2, 0]) / scale
        z = float(rotation[1, 0] - rotation[0, 1]) / scale
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = math.sqrt(max(0.0, 1.0 + float(rotation[0, 0] - rotation[1, 1] - rotation[2, 2]))) * 2.0
        x = 0.25 * scale
        y = float(rotation[0, 1] + rotation[1, 0]) / scale
        z = float(rotation[0, 2] + rotation[2, 0]) / scale
        w = float(rotation[2, 1] - rotation[1, 2]) / scale
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(max(0.0, 1.0 + float(rotation[1, 1] - rotation[0, 0] - rotation[2, 2]))) * 2.0
        x = float(rotation[0, 1] + rotation[1, 0]) / scale
        y = 0.25 * scale
        z = float(rotation[1, 2] + rotation[2, 1]) / scale
        w = float(rotation[0, 2] - rotation[2, 0]) / scale
    else:
        scale = math.sqrt(max(0.0, 1.0 + float(rotation[2, 2] - rotation[0, 0] - rotation[1, 1]))) * 2.0
        x = float(rotation[0, 2] + rotation[2, 0]) / scale
        y = float(rotation[1, 2] + rotation[2, 1]) / scale
        z = 0.25 * scale
        w = float(rotation[1, 0] - rotation[0, 1]) / scale
    quaternion = np.asarray((x, y, z, w), dtype=np.float64)
    quaternion /= np.linalg.norm(quaternion)
    if quaternion[3] < 0.0 or (quaternion[3] == 0.0 and _first_nonzero_negative(quaternion[:3])):
        quaternion = -quaternion
    return tuple(float(value) for value in quaternion)  # type: ignore[return-value]


def quat_xyzw_to_matrix(quaternion: tuple[float, float, float, float]) -> FloatArray:
    values = np.asarray(quaternion, dtype=np.float64)
    values /= np.linalg.norm(values)
    x, y, z, w = (float(value) for value in values)
    return np.array(
        (
            (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
            (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
            (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
        ),
        dtype=np.float64,
    )


def orientation_residual_xyzw(
    target: tuple[float, float, float, float], current: tuple[float, float, float, float]
) -> FloatArray:
    """Return the shortest target*inverse(current) rotation vector in the base frame."""

    tx, ty, tz, tw = target
    cx, cy, cz, cw = current
    # Hamilton product using explicit xyzw storage: target * conjugate(current).
    x = -tw * cx + tx * cw - ty * cz + tz * cy
    y = -tw * cy + tx * cz + ty * cw - tz * cx
    z = -tw * cz - tx * cy + ty * cx + tz * cw
    w = tw * cw + tx * cx + ty * cy + tz * cz
    quaternion = np.asarray((x, y, z, w), dtype=np.float64)
    quaternion /= np.linalg.norm(quaternion)
    if quaternion[3] < 0.0:
        quaternion = -quaternion
    vector_norm = math.hypot(*quaternion[:3])
    if vector_norm < 1e-14:
        # atan2(|v|, w) / |v| tends to 1 for a unit quaternion near
        # identity. Preserve nonzero rotations, including subnormal vectors;
        # replacing them with zero can falsely satisfy a tighter IK tolerance.
        return quaternion[:3] * 2.0
    angle = 2.0 * math.atan2(vector_norm, float(quaternion[3]))
    return quaternion[:3] * (angle / vector_norm)


def _first_nonzero_negative(values: FloatArray) -> bool:
    for raw in values:
        value = float(raw)
        if value != 0.0:
            return value < 0.0
    return False


__all__ = (
    "FloatArray",
    "identity_transform",
    "matrix_to_quat_xyzw",
    "orientation_residual_xyzw",
    "origin_transform",
    "prismatic_transform",
    "quat_xyzw_to_matrix",
    "revolute_transform",
)

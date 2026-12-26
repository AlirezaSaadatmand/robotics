"""Unit-quaternion utilities using the scalar-last ``(qx, qy, qz, qw)`` order.

The module implements the Hamilton product used by the teleoperation target
orientation controls, together with conversions to and from rotation matrices
and 3-D vector rotations.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

Quaternion = tuple[float, float, float, float]
Vector3 = tuple[float, float, float]


def _as_quaternion(quaternion: Sequence[float]) -> np.ndarray:
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,):
        raise ValueError("Quaternion must contain exactly four values (qx, qy, qz, qw).")
    if not np.all(np.isfinite(q)):
        raise ValueError("Quaternion must contain only finite values.")
    return q


def normalize(quaternion: Sequence[float]) -> Quaternion:
    """Return a unit quaternion, rejecting zero-length input."""
    q = _as_quaternion(quaternion)
    norm = float(np.linalg.norm(q))
    if norm == 0.0:
        raise ValueError("Quaternion must be non-zero.")
    q = q / norm
    return tuple(float(value) for value in q)


# Common aliases.
normalize_quaternion = normalize


def multiply(q1: Sequence[float], q2: Sequence[float]) -> Quaternion:
    """Return the Hamilton product ``q1 * q2`` in ``(qx, qy, qz, qw)`` order."""
    x1, y1, z1, w1 = _as_quaternion(q1)
    x2, y2, z2, w2 = _as_quaternion(q2)

    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


hamilton_product = multiply
quaternion_multiply = multiply


def conjugate(quaternion: Sequence[float]) -> Quaternion:
    """Return the conjugate of a unit quaternion."""
    x, y, z, w = _as_quaternion(quaternion)
    return (-float(x), -float(y), -float(z), float(w))


def inverse(quaternion: Sequence[float]) -> Quaternion:
    """Return the multiplicative inverse of a quaternion."""
    q = _as_quaternion(quaternion)
    norm_sq = float(np.dot(q, q))
    if norm_sq == 0.0:
        raise ValueError("Quaternion must be non-zero.")
    x, y, z, w = q / norm_sq
    return (-float(x), -float(y), -float(z), float(w))


def from_axis_angle(axis: Sequence[float], angle: float) -> Quaternion:
    """Create a unit quaternion for a rotation about ``axis`` by ``angle`` radians."""
    vector = np.asarray(axis, dtype=float)
    if vector.shape != (3,) or not np.all(np.isfinite(vector)):
        raise ValueError("Rotation axis must contain three finite values.")
    length = float(np.linalg.norm(vector))
    if length == 0.0:
        raise ValueError("Rotation axis must be non-zero.")
    if not math.isfinite(float(angle)):
        raise ValueError("Rotation angle must be finite.")

    axis_unit = vector / length
    half = 0.5 * float(angle)
    sin_half = math.sin(half)
    return (
        float(axis_unit[0] * sin_half),
        float(axis_unit[1] * sin_half),
        float(axis_unit[2] * sin_half),
        float(math.cos(half)),
    )


axis_angle_quaternion = from_axis_angle


def rotate(quaternion: Sequence[float], axis: Sequence[float], angle: float) -> Quaternion:
    """Compose a base-frame rotation on the left of ``quaternion``.

    Returns a normalized quaternion in ``(qx, qy, qz, qw)`` order, matching
    :class:`teleop_contract.OrientationInterface`.
    """
    increment = from_axis_angle(axis, angle)
    current = normalize(quaternion)
    return normalize(multiply(increment, current))


def rotate_vector(quaternion: Sequence[float], vector: Sequence[float]) -> tuple[float, ...]:
    """Rotate a 3-D vector by a unit quaternion."""
    x, y, z, w = normalize(quaternion)
    v = np.asarray(vector, dtype=float)
    if v.shape != (3,) or not np.all(np.isfinite(v)):
        raise ValueError("Vector must contain three finite values.")

    # v' = v + 2 * (q_vec x (q_vec x v + w * v))
    q_vec = np.array([x, y, z], dtype=float)
    t = 2.0 * np.cross(q_vec, v)
    rotated = v + w * t + np.cross(q_vec, t)
    return tuple(float(value) for value in rotated)


def to_rotation_matrix(quaternion: Sequence[float]) -> np.ndarray:
    """Convert a quaternion to a 3x3 rotation matrix."""
    x, y, z, w = normalize(quaternion)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


quaternion_to_rotation_matrix = to_rotation_matrix


def from_rotation_matrix(rotation: Sequence[Sequence[float]]) -> Quaternion:
    """Convert an orthonormal 3x3 rotation matrix to a unit quaternion."""
    R = np.asarray(rotation, dtype=float)
    if R.shape != (3, 3) or not np.all(np.isfinite(R)):
        raise ValueError("Rotation matrix must be a finite 3x3 array.")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6):
        raise ValueError("Rotation matrix must be orthonormal.")

    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2]))
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(max(0.0, 1.0 + R[1, 1] - R[0, 0] - R[2, 2]))
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(max(0.0, 1.0 + R[2, 2] - R[0, 0] - R[1, 1]))
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return normalize((x, y, z, w))


rotation_matrix_to_quaternion = from_rotation_matrix


def rotation_distance(q1: Sequence[float], q2: Sequence[float]) -> float:
    """Return the geodesic angle (radians) between two orientations.

    ``q`` and ``-q`` represent the same rotation, so the absolute scalar part
    of the relative quaternion is used. The result is in ``[0, pi]``.
    """
    first = normalize(q1)
    second = normalize(q2)
    relative = multiply(conjugate(first), second)
    vector_norm = math.sqrt(
        relative[0] ** 2 + relative[1] ** 2 + relative[2] ** 2
    )
    return float(2.0 * math.atan2(vector_norm, abs(relative[3])))


__all__ = [
    "Quaternion",
    "Vector3",
    "axis_angle_quaternion",
    "conjugate",
    "from_axis_angle",
    "from_rotation_matrix",
    "hamilton_product",
    "inverse",
    "multiply",
    "normalize",
    "normalize_quaternion",
    "quaternion_multiply",
    "quaternion_to_rotation_matrix",
    "rotate",
    "rotate_vector",
    "rotation_distance",
    "rotation_matrix_to_quaternion",
    "to_rotation_matrix",
]

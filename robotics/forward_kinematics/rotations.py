"""Rotation, quaternion, and homogeneous-transform conversion helpers."""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from teleop_contract import Pose


def rotation_z(angle: float) -> np.ndarray:
    """Return a 3x3 rotation matrix about the Z axis."""
    angle = float(angle)
    c = math.cos(angle)
    s = math.sin(angle)
    return np.array(
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float
    )


def rotation_matrix_to_quaternion(rotation: np.ndarray) -> tuple[float, ...]:
    """Convert a 3x3 rotation matrix to a unit ``(qx, qy, qz, qw)`` tuple.

    The branch selection keeps the largest quaternion component positive,
    which gives a stable, well-conditioned conversion away from 180-degree
    rotations.
    """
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

    q = np.array([x, y, z, w], dtype=float)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm == 0.0:
        raise ValueError("Rotation matrix produced an invalid quaternion.")
    q /= norm
    return tuple(float(value) for value in q)


def quaternion_to_rotation_matrix(
    quaternion: Sequence[float],
) -> np.ndarray:
    """Convert a quaternion ``(qx, qy, qz, qw)`` to a 3x3 rotation matrix."""
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("Quaternion must contain four finite values.")
    norm = float(np.linalg.norm(q))
    if norm == 0.0:
        raise ValueError("Quaternion must be non-zero.")
    x, y, z, w = q / norm

    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def transform_from_pose(pose: Pose) -> np.ndarray:
    """Build a 4x4 homogeneous transform from a :class:`Pose`."""
    position = np.asarray(pose.position, dtype=float)
    if position.shape != (3,) or not np.all(np.isfinite(position)):
        raise ValueError("Pose position must contain three finite values.")

    transform = np.eye(4, dtype=float)
    transform[:3, :3] = quaternion_to_rotation_matrix(pose.orientation)
    transform[:3, 3] = position
    return transform


def pose_from_transform(transform: np.ndarray) -> Pose:
    """Extract a :class:`Pose` from a 4x4 homogeneous transform."""
    T = np.asarray(transform, dtype=float)
    if T.shape != (4, 4) or not np.all(np.isfinite(T)):
        raise ValueError("Transform must be a finite 4x4 array.")
    if not np.allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6):
        raise ValueError("Transform bottom row must be (0, 0, 0, 1).")

    position = tuple(float(value) for value in T[:3, 3])
    orientation = rotation_matrix_to_quaternion(T[:3, :3])
    return Pose(position=position, orientation=orientation)


__all__ = [
    "pose_from_transform",
    "quaternion_to_rotation_matrix",
    "rotation_matrix_to_quaternion",
    "rotation_z",
    "transform_from_pose",
]

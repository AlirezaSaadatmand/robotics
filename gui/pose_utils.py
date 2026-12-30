"""Small pose helpers used by the GUI layer (Member 4).

Conventions (same as ``project.md``):
    - positions are ``(x, y, z)`` in metres in the robot base frame
    - orientations are unit quaternions ``(qx, qy, qz, qw)`` (scalar last)
    - a rotation about a base-frame axis is applied by LEFT-multiplying the
      target quaternion with the increment (Hamilton product)

These helpers only serve the user interface (composing operator increments,
displaying poses and checking IK results).  They intentionally do not depend
on the internal API of ``robotics/quaternion.py`` so the GUI keeps working
while the math modules evolve.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]

IDENTITY_QUATERNION: Quaternion = (0.0, 0.0, 0.0, 1.0)


# ---------------------------------------------------------------------------
# Quaternions
# ---------------------------------------------------------------------------
def normalize_quaternion(quaternion: Sequence[float]) -> Quaternion:
    """Validate and normalize an ``xyzw`` quaternion (rejects zero/non-finite)."""
    values = tuple(float(value) for value in quaternion)
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        raise ValueError("quaternion must contain four finite values")
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 1e-12:
        raise ValueError("zero quaternion is not a valid orientation")
    x, y, z, w = (value / norm for value in values)
    # q and -q are the same rotation; keep w >= 0 for a stable display.
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return (x, y, z, w)


def quaternion_multiply(a: Sequence[float], b: Sequence[float]) -> Quaternion:
    """Hamilton product ``a ⊗ b`` for ``xyzw`` quaternions."""
    ax, ay, az, aw = (float(value) for value in a)
    bx, by, bz, bw = (float(value) for value in b)
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quaternion_from_axis_angle(axis: Sequence[float], angle: float) -> Quaternion:
    """Unit quaternion for a rotation of ``angle`` radians about ``axis``."""
    ax, ay, az = (float(value) for value in axis)
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-12 or not math.isfinite(norm):
        raise ValueError("rotation axis must be a non-zero finite vector")
    if not math.isfinite(float(angle)):
        raise ValueError("rotation angle must be finite")
    half = 0.5 * float(angle)
    scale = math.sin(half) / norm
    return (ax * scale, ay * scale, az * scale, math.cos(half))


def compose_base_rotation(
    quaternion: Sequence[float], axis: Sequence[float], angle: float
) -> Quaternion:
    """Rotate ``quaternion`` by ``angle`` about a BASE-frame ``axis``.

    ``q_new = normalize(dq ⊗ q)`` (left multiplication), so successive
    increments accumulate in the base frame as required by the project.
    """
    increment = quaternion_from_axis_angle(axis, angle)
    return normalize_quaternion(
        quaternion_multiply(increment, normalize_quaternion(quaternion))
    )


def rotation_angle_between(a: Sequence[float], b: Sequence[float]) -> float:
    """Smallest rotation angle (radians) between two orientations."""
    qa = normalize_quaternion(a)
    qb = normalize_quaternion(b)
    dot = abs(sum(x * y for x, y in zip(qa, qb)))
    return 2.0 * math.acos(min(1.0, dot))


def quaternion_to_matrix(quaternion: Sequence[float]) -> np.ndarray:
    """3x3 rotation matrix of an ``xyzw`` quaternion."""
    x, y, z, w = normalize_quaternion(quaternion)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def matrix_to_quaternion(rotation: Sequence[Sequence[float]]) -> Quaternion:
    """``xyzw`` quaternion of a 3x3 rotation matrix (Shepperd's method)."""
    r = np.asarray(rotation, dtype=float)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        raise ValueError("rotation must be a finite 3x3 matrix")
    trace = r[0, 0] + r[1, 1] + r[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return normalize_quaternion((x, y, z, w))


def quaternion_to_rpy_degrees(quaternion: Sequence[float]) -> Vector3:
    """Roll/pitch/yaw in degrees (Z-Y-X convention), for display only.

    Near pitch = ±90° (gimbal lock) roll and yaw are not unique; the target
    itself is always stored as a quaternion, so this never affects control.
    """
    x, y, z, w = normalize_quaternion(quaternion)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


# ---------------------------------------------------------------------------
# Poses
# ---------------------------------------------------------------------------
def validate_position(position: Sequence[float]) -> Vector3:
    values = tuple(float(value) for value in position)
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError("position must contain three finite values")
    return values  # type: ignore[return-value]


def position_distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(sum((float(p) - float(q)) ** 2 for p, q in zip(a, b)))


def pose_to_matrix(position: Sequence[float], quaternion: Sequence[float]) -> np.ndarray:
    """Homogeneous ``T_base_tool`` from a position and an ``xyzw`` quaternion."""
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = quaternion_to_matrix(quaternion)
    transform[:3, 3] = validate_position(position)
    return transform


def fk_tool_pose(joints: Sequence[float]) -> tuple[Vector3, Quaternion]:
    """Tool pose from the team's forward kinematics module.

    Accepts both forms used in the project history: a pose object with
    ``position`` / ``orientation`` attributes, or a 4x4 homogeneous matrix.
    """
    from robotics.forward_kinematics import forward_kinematics

    result = forward_kinematics(tuple(float(value) for value in joints))
    position = getattr(result, "position", None)
    orientation = getattr(result, "orientation", None)
    if position is not None and orientation is not None:
        orientation_array = np.asarray(orientation, dtype=float)
        if orientation_array.shape == (3, 3):
            quaternion = matrix_to_quaternion(orientation_array)
        else:
            quaternion = normalize_quaternion(orientation_array.reshape(-1))
        return validate_position(np.asarray(position, dtype=float).reshape(-1)), quaternion
    matrix = np.asarray(result, dtype=float)
    if matrix.shape == (4, 4):
        return validate_position(matrix[:3, 3]), matrix_to_quaternion(matrix[:3, :3])
    raise TypeError("forward_kinematics returned an unsupported pose type")


__all__ = [
    "IDENTITY_QUATERNION",
    "Quaternion",
    "Vector3",
    "compose_base_rotation",
    "fk_tool_pose",
    "matrix_to_quaternion",
    "normalize_quaternion",
    "pose_to_matrix",
    "position_distance",
    "quaternion_from_axis_angle",
    "quaternion_multiply",
    "quaternion_to_matrix",
    "quaternion_to_rpy_degrees",
    "rotation_angle_between",
    "validate_position",
]

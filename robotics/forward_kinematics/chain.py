"""Forward kinematics chain for the UR5 end effector."""

from __future__ import annotations

import numpy as np

from teleop_contract import Pose

from .dh import joint_transform
from .parameters import (
    NUMBER_OF_JOINTS,
    UR5_BASE_TRANSFORM,
    UR5_TOOL_TRANSFORM,
)
from .rotations import pose_from_transform
from .validation import validate_joint_angles


def forward_kinematics_all(joint_angles) -> list[np.ndarray]:
    """Compute the homogeneous transform of every UR5 frame.

    All transforms are expressed in the URDF ``base_link`` frame, matching
    PyBullet's reported tool pose.

    Args:
        joint_angles: Six joint angles in radians.

    Returns:
        A list of seven 4x4 matrices:
        - index 0: ``base_link`` frame (identity);
        - indices 1..5: frame after joints 1..5;
        - index 6: ``tool0`` frame after joint 6 and the tool offset.
    """
    q = validate_joint_angles(joint_angles)

    transform = np.eye(4, dtype=float)
    frames = [transform.copy()]

    # Move from the URDF base_link frame into the DH base frame.
    transform = transform @ UR5_BASE_TRANSFORM

    for index in range(NUMBER_OF_JOINTS):
        transform = transform @ joint_transform(index, float(q[index]))
        frames.append(transform.copy())

    # Account for any fixed tool offset between DH frame 6 and tool0.
    frames[-1] = frames[-1] @ UR5_TOOL_TRANSFORM
    return frames


# Descriptive alias for callers that think in terms of per-link frames.
forward_kinematics_frames = forward_kinematics_all


def forward_kinematics_transform(joint_angles) -> np.ndarray:
    """Return ``T_base_tool`` as a 4x4 homogeneous transform.

    The upper-left 3x3 block is the rotation matrix and the upper-right
    column is the tool position in metres.
    """
    return forward_kinematics_all(joint_angles)[-1].copy()


# Explicit matrix-oriented name (kept as an alias for readability).
forward_kinematics_matrix = forward_kinematics_transform


def forward_kinematics(joint_angles) -> Pose:
    """Return the UR5 end-effector pose for the given joint angles.

    Args:
        joint_angles: Six joint angles in radians in UR5 model order.

    Returns:
        A :class:`teleop_contract.Pose` with a three-element position tuple
        (metres) and a unit quaternion ``(qx, qy, qz, qw)`` orientation.
    """
    return pose_from_transform(forward_kinematics_transform(joint_angles))


def get_end_effector_pose(
    joint_angles,
) -> tuple[np.ndarray, np.ndarray]:
    """Return the end-effector position and 3x3 rotation matrix.

    Returns:
        ``(position, rotation)`` where ``position`` has shape ``(3,)`` and
        ``rotation`` has shape ``(3, 3)``.
    """
    transform = forward_kinematics_transform(joint_angles)
    position = transform[:3, 3].copy()
    rotation = transform[:3, :3].copy()
    return position, rotation


__all__ = [
    "forward_kinematics",
    "forward_kinematics_all",
    "forward_kinematics_frames",
    "forward_kinematics_matrix",
    "forward_kinematics_transform",
    "get_end_effector_pose",
]

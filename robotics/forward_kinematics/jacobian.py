"""Geometric Jacobian for the UR5."""

from __future__ import annotations

import numpy as np

from .chain import forward_kinematics_all
from .parameters import NUMBER_OF_JOINTS
from .validation import validate_joint_angles


def geometric_jacobian(joint_angles) -> np.ndarray:
    """Compute the 6x6 geometric Jacobian of the UR5.

    The Jacobian maps joint velocities to end-effector spatial velocity in the
    URDF ``base_link`` frame::

        V = J(q) @ q_dot

    The first three rows are linear velocity (m/s) and the last three rows
    are angular velocity (rad/s).

    Args:
        joint_angles: Six joint angles in radians.

    Returns:
        A 6x6 geometric Jacobian matrix.
    """
    q = validate_joint_angles(joint_angles)
    frames = forward_kinematics_all(q)

    tool_position = frames[-1][:3, 3]
    jacobian = np.zeros((6, NUMBER_OF_JOINTS), dtype=float)

    for index in range(NUMBER_OF_JOINTS):
        # frames[index] is the frame in which joint index rotates.
        z_axis = frames[index][:3, 2]
        joint_position = frames[index][:3, 3]

        jacobian[:3, index] = np.cross(z_axis, tool_position - joint_position)
        jacobian[3:, index] = z_axis

    return jacobian


__all__ = ["geometric_jacobian"]

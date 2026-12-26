"""Standard (distal) Denavit-Hartenberg transformations for the UR5."""

from __future__ import annotations

import math

import numpy as np

from .parameters import NUMBER_OF_JOINTS, UR5_DH_PARAMETERS


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    """Build a single standard Denavit-Hartenberg homogeneous transform.

    The transform follows the convention
    ``Rz(theta) @ Tz(d) @ Tx(a) @ Rx(alpha)``:

    Args:
        a: Link length in metres.
        alpha: Link twist in radians.
        d: Link offset in metres.
        theta: Joint angle in radians.

    Returns:
        A 4x4 homogeneous transformation matrix.
    """
    values = np.asarray([a, alpha, d, theta], dtype=float)
    if not np.all(np.isfinite(values)):
        raise ValueError("DH parameters and joint angles must be finite.")
    a, alpha, d, theta = (float(value) for value in values)

    cos_theta = math.cos(theta)
    sin_theta = math.sin(theta)
    cos_alpha = math.cos(alpha)
    sin_alpha = math.sin(alpha)

    return np.array(
        [
            [
                cos_theta,
                -sin_theta * cos_alpha,
                sin_theta * sin_alpha,
                a * cos_theta,
            ],
            [
                sin_theta,
                cos_theta * cos_alpha,
                -cos_theta * sin_alpha,
                a * sin_theta,
            ],
            [0.0, sin_alpha, cos_alpha, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


# Explicit alias that makes the convention clear at call sites.
standard_dh_transform = dh_transform


def joint_transform(joint_index: int, theta: float) -> np.ndarray:
    """Return the DH transform for one UR5 joint.

    Args:
        joint_index: Zero-based joint index in UR5 model order (0..5).
        theta: Joint angle in radians.

    Returns:
        A 4x4 homogeneous transformation matrix.
    """
    if not isinstance(joint_index, (int, np.integer)):
        raise TypeError("joint_index must be an integer.")
    if not 0 <= int(joint_index) < NUMBER_OF_JOINTS:
        raise IndexError(
            f"joint_index must be in [0, {NUMBER_OF_JOINTS - 1}], "
            f"got {joint_index}."
        )

    a, alpha, d = UR5_DH_PARAMETERS[int(joint_index)]
    return dh_transform(a, alpha, d, theta)


__all__ = ["dh_transform", "joint_transform", "standard_dh_transform"]

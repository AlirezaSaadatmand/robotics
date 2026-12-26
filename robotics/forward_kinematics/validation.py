"""Input validation for joint-angle vectors."""

from __future__ import annotations

import numpy as np

from .parameters import NUMBER_OF_JOINTS


def validate_joint_angles(joint_angles) -> np.ndarray:
    """Validate a six-joint UR5 configuration.

    Args:
        joint_angles: Iterable of six joint angles in radians.

    Returns:
        A new one-dimensional float array with shape ``(6,)``.

    Raises:
        ValueError: If the input cannot be converted to exactly six finite
            numbers.
    """
    try:
        q = np.asarray(joint_angles, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError("Joint angles must be numeric.") from exc

    if q.shape != (NUMBER_OF_JOINTS,):
        raise ValueError(
            f"UR5 requires exactly {NUMBER_OF_JOINTS} joint angles; "
            f"received shape {q.shape}."
        )
    if not np.all(np.isfinite(q)):
        raise ValueError("Joint angles must contain only finite values.")

    return q.copy()


__all__ = ["validate_joint_angles"]

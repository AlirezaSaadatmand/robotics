"""Result container for inverse-kinematics solves."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

JointAngles = tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class IKResult:
    """Outcome of one inverse-kinematics solve.

    Attributes:
        success: ``True`` when a joint configuration meets both tolerances.
        joints: Six joint angles in radians, or ``None`` on failure.
        position_error: Position error of the returned/best configuration (m).
        orientation_error: Orientation error of the returned/best
            configuration (radians).
        iterations: Number of solver iterations used for the winning seed.
        message: Short human-readable status.
        position_only: ``True`` when orientation was not constrained and only
            the target position was solved for.
    """

    success: bool
    joints: Optional[JointAngles]
    position_error: float
    orientation_error: float
    iterations: int
    message: str
    position_only: bool = False

    @property
    def joint_angles(self) -> Optional[JointAngles]:
        """Alias for :attr:`joints` used by some callers."""
        return self.joints

    def __bool__(self) -> bool:
        return self.success


__all__ = ["IKResult", "JointAngles"]

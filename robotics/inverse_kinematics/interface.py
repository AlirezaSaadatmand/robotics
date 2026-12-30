"""High-level UR5 kinematics interface and convenience wrappers."""

from __future__ import annotations

from typing import Optional, Sequence

from teleop_contract import Pose

from ..forward_kinematics import forward_kinematics
from .result import IKResult, JointAngles
from .solver import solve_inverse_kinematics


def inverse_kinematics(
    target: Pose,
    current_joints: Sequence[float] | None = None,
    **kwargs,
) -> Optional[JointAngles]:
    """Return a valid joint configuration for ``target``, or ``None``.

    This is the :class:`teleop_contract.KinematicsInterface`-compatible
    convenience wrapper around :func:`solve_inverse_kinematics`.  Invalid
    targets/seeds and non-converged solves both return ``None``.
    """
    try:
        result = solve_inverse_kinematics(target, current_joints, **kwargs)
    except (TypeError, ValueError):
        return None
    return result.joints if result.success else None


class UR5Kinematics:
    """Small adapter implementing the project's kinematics interfaces."""

    def forward(self, joints: Sequence[float]) -> Pose:
        """Return the end-effector pose for six joint angles."""
        return forward_kinematics(joints)

    def inverse(
        self, target: Pose, current_joints: Sequence[float]
    ) -> Optional[JointAngles]:
        """Return joint angles reaching ``target``, or ``None`` on failure."""
        return inverse_kinematics(target, current_joints)

    def solve(
        self,
        target: Pose,
        current_joints: Sequence[float] | None = None,
        **kwargs,
    ) -> IKResult:
        """Return the full :class:`IKResult` with errors and status."""
        return solve_inverse_kinematics(target, current_joints, **kwargs)


# Short aliases kept alongside the descriptive public names.
solve_ik = solve_inverse_kinematics
inverse = inverse_kinematics

__all__ = [
    "UR5Kinematics",
    "inverse",
    "inverse_kinematics",
    "solve_ik",
]

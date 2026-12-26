"""UR5 geometric parameters used by the forward kinematics package.

The actual numeric values live in :mod:`config.robot_config` so that the
simulator and the kinematics share one source of truth.
"""

from __future__ import annotations

from config.robot_config import (
    NUMBER_OF_JOINTS,
    UR5_BASE_TRANSFORM,
    UR5_DH_PARAMETERS,
    UR5_TOOL_TRANSFORM,
)

__all__ = [
    "NUMBER_OF_JOINTS",
    "UR5_BASE_TRANSFORM",
    "UR5_DH_PARAMETERS",
    "UR5_TOOL_TRANSFORM",
]

"""Solver defaults and workspace parameters for UR5 inverse kinematics.

Geometric values are shared with :mod:`robotics.forward_kinematics` through
:mod:`config.robot_config` so the solver and simulator use one source of truth.
"""

from __future__ import annotations

import numpy as np

from config.robot_config import (
    UR5_BASE_TRANSFORM,
    UR5_DH_PARAMETERS,
    UR5_HOME_JOINTS,
    UR5_JOINT_LIMITS,
    UR5_TOOL_TRANSFORM,
)

from .result import JointAngles

DEFAULT_POSITION_TOLERANCE = 1e-4  # metres (0.1 mm)
DEFAULT_ORIENTATION_TOLERANCE = 1e-3  # radians (~0.057 degrees)
DEFAULT_MAX_ITERATIONS = 150
DEFAULT_MAX_STEP = 0.5  # radians, norm of one joint update
DEFAULT_DAMPING = 1e-2

# Conservative upper bound on the distance from the base origin to tool0.
# Reject targets beyond this instantly instead of exhausting every restart.
MAX_TOOL_REACH = float(
    np.linalg.norm(UR5_BASE_TRANSFORM[:3, 3])
    + np.sum(np.linalg.norm(UR5_DH_PARAMETERS[:, [0, 2]], axis=1))
    + np.linalg.norm(UR5_TOOL_TRANSFORM[:3, 3])
)

# Well-conditioned configurations tried after the caller's seed fails.  They
# are intentionally spread across elbow/wrist branches so a target is not
# rejected just because the current pose is singular (for example at home).
CURATED_RESTART_SEEDS: tuple[JointAngles, ...] = (
    (0.0, -1.2, 0.6, -1.2, 0.4, 0.0),
    (0.0, -1.5, 1.0, -1.5, -0.5, 0.0),
    (0.5, -1.5, 1.0, -1.0, 0.5, 0.0),
    (-0.5, -1.5, 1.0, -1.0, 0.5, 0.0),
)
RANDOM_RESTART_COUNT = 10
RESTART_SEED = 20261229

__all__ = [
    "CURATED_RESTART_SEEDS",
    "DEFAULT_DAMPING",
    "DEFAULT_MAX_ITERATIONS",
    "DEFAULT_MAX_STEP",
    "DEFAULT_ORIENTATION_TOLERANCE",
    "DEFAULT_POSITION_TOLERANCE",
    "MAX_TOOL_REACH",
    "RANDOM_RESTART_COUNT",
    "RESTART_SEED",
    "UR5_BASE_TRANSFORM",
    "UR5_DH_PARAMETERS",
    "UR5_HOME_JOINTS",
    "UR5_JOINT_LIMITS",
    "UR5_TOOL_TRANSFORM",
]

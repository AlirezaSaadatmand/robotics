"""Shared UR5 configuration: geometry, joint metadata, and simulation bounds.

All kinematics and simulation modules read the robot description from here so
that the URDF model and the analytical forward kinematics cannot drift apart.
Angles are in radians and lengths are in metres.
"""

from __future__ import annotations

from math import pi
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------------------
# Simulation model
# ---------------------------------------------------------------------------
PROJECT_ROOT = Path(__file__).resolve().parent.parent
UR5_URDF_PATH = str(PROJECT_ROOT / "simulation" / "assets" / "ur5" / "ur5.urdf")
TOOL_LINK_NAME = "tool0"

SIMULATION_TIME_STEP = 1.0 / 240.0

# ---------------------------------------------------------------------------
# UR5 joints (URDF / PyBullet model order)
# ---------------------------------------------------------------------------
NUMBER_OF_JOINTS = 6

UR5_JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

# Joint limits from the UR5 URDF (radians).
UR5_JOINT_LIMITS = (
    (-2.0 * pi, 2.0 * pi),
    (-2.0 * pi, 2.0 * pi),
    (-pi, pi),
    (-2.0 * pi, 2.0 * pi),
    (-2.0 * pi, 2.0 * pi),
    (-2.0 * pi, 2.0 * pi),
)

# Joint velocity limits from the UR5 URDF (radians / second).
UR5_MAX_JOINT_SPEEDS = (pi, pi, pi, pi, pi, pi)

# A safe upright home configuration that keeps the arm clear of the ground.
UR5_HOME_JOINTS = (0.0, -pi / 2.0, 0.0, -pi / 2.0, 0.0, 0.0)

# ---------------------------------------------------------------------------
# UR5 Denavit-Hartenberg geometry (Universal Robots published parameters)
# ---------------------------------------------------------------------------
# Standard (distal) DH parameters. Each row is ordered as:
#     [a_i, alpha_i, d_i]
# The joint angle theta_i is supplied at evaluation time.
UR5_DH_PARAMETERS = np.array(
    [
        [0.0, pi / 2.0, 0.089159],
        [-0.425, 0.0, 0.0],
        [-0.39225, 0.0, 0.0],
        [0.0, pi / 2.0, 0.10915],
        [0.0, -pi / 2.0, 0.09465],
        [0.0, 0.0, 0.0823],
    ],
    dtype=float,
)

# Fixed transform between the URDF ``base_link`` frame (the frame PyBullet
# reports poses in) and the UR5 DH base frame (``base_link_inertia``). The URDF
# defines ``base_link`` -> ``base_link_inertia`` as a rotation of pi about Z.
UR5_BASE_TRANSFORM = np.array(
    [
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=float,
)

# Fixed transform from the final DH frame to the URDF ``tool0`` frame. The
# published UR5 DH chain already ends at the ``tool0`` frame orientation.
UR5_TOOL_TRANSFORM = np.eye(4, dtype=float)

__all__ = [
    "NUMBER_OF_JOINTS",
    "PROJECT_ROOT",
    "SIMULATION_TIME_STEP",
    "TOOL_LINK_NAME",
    "UR5_BASE_TRANSFORM",
    "UR5_DH_PARAMETERS",
    "UR5_HOME_JOINTS",
    "UR5_JOINT_LIMITS",
    "UR5_JOINT_NAMES",
    "UR5_MAX_JOINT_SPEEDS",
    "UR5_TOOL_TRANSFORM",
    "UR5_URDF_PATH",
]

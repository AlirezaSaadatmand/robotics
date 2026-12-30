"""Modular inverse kinematics for the Universal Robots UR5.

The package is split into small, single-purpose modules:

* :mod:`parameters`    -- solver defaults, workspace bound, and restart config;
* :mod:`validation`    -- target-pose, joint-limit, and solver-option validation;
* :mod:`result`        -- :class:`IKResult` and joint-angle tuple alias;
* :mod:`least_squares` -- damped least-squares iteration and pose errors;
* :mod:`restarts`      -- deterministic fallback restart seeds;
* :mod:`solver`        -- full-pose, position-only, and fallback target solvers;
* :mod:`interface`     -- high-level ``inverse_kinematics`` adapter.

The solver uses the same forward-kinematics chain, tool frame, base frame,
and geometric Jacobian used by :mod:`robotics.forward_kinematics`.  A solve
is seeded with the current joint configuration, and automatically retries from
deterministic fallback configurations when the seed is singular or stuck in a
local minimum (the upright home configuration is singular).

Conventions match the forward-kinematics package:
    - Joint angles are in radians in URDF / UR5 model order (joints 1..6).
    - Lengths are in metres.
    - Target poses use :class:`teleop_contract.Pose` with a position in the
      URDF ``base_link`` frame and a unit quaternion ``(qx, qy, qz, qw)``.
"""

from .interface import UR5Kinematics, inverse, inverse_kinematics, solve_ik
from .least_squares import pose_errors, rotation_vector, solve_from_seed
from .parameters import (
    CURATED_RESTART_SEEDS,
    DEFAULT_DAMPING,
    DEFAULT_MAX_ITERATIONS,
    DEFAULT_MAX_STEP,
    DEFAULT_ORIENTATION_TOLERANCE,
    DEFAULT_POSITION_TOLERANCE,
    MAX_TOOL_REACH,
    RANDOM_RESTART_COUNT,
    RESTART_SEED,
    UR5_BASE_TRANSFORM,
    UR5_DH_PARAMETERS,
    UR5_HOME_JOINTS,
    UR5_JOINT_LIMITS,
    UR5_TOOL_TRANSFORM,
)
from .restarts import restart_seeds
from .result import IKResult, JointAngles
from .solver import (
    orientation_error_against,
    solve_inverse_kinematics,
    solve_position_inverse_kinematics,
    solve_target_position,
)
from .validation import (
    validate_limits,
    validate_orientation,
    validate_position,
    validate_solver_options,
    validate_target,
)

# Backwards-compatible private aliases from the original single-file module.
_MAX_TOOL_REACH = MAX_TOOL_REACH
_CURATED_RESTART_SEEDS = CURATED_RESTART_SEEDS
_RANDOM_RESTART_COUNT = RANDOM_RESTART_COUNT
_RESTART_SEED = RESTART_SEED
_orientation_error_against = orientation_error_against
_pose_errors = pose_errors
_restart_seeds = restart_seeds
_rotation_vector = rotation_vector
_solve_from_seed = solve_from_seed
_validate_limits = validate_limits
_validate_orientation = validate_orientation
_validate_position = validate_position
_validate_solver_options = validate_solver_options
_validate_target = validate_target

__all__ = [
    "DEFAULT_DAMPING",
    "DEFAULT_MAX_ITERATIONS",
    "DEFAULT_MAX_STEP",
    "DEFAULT_ORIENTATION_TOLERANCE",
    "DEFAULT_POSITION_TOLERANCE",
    "IKResult",
    "JointAngles",
    "MAX_TOOL_REACH",
    "UR5Kinematics",
    "inverse",
    "inverse_kinematics",
    "orientation_error_against",
    "pose_errors",
    "restart_seeds",
    "rotation_vector",
    "solve_from_seed",
    "solve_ik",
    "solve_inverse_kinematics",
    "solve_position_inverse_kinematics",
    "solve_target_position",
    "validate_limits",
    "validate_orientation",
    "validate_position",
    "validate_solver_options",
    "validate_target",
]

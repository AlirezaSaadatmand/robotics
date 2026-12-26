"""Modular forward kinematics for the Universal Robots UR5.

The package is split into small, single-purpose modules:

* :mod:`parameters`   -- UR5 DH table and fixed base/tool transforms;
* :mod:`validation`   -- joint-vector validation;
* :mod:`dh`           -- standard DH transform primitives;
* :mod:`rotations`    -- rotation matrix/quaternion and pose conversions;
* :mod:`chain`        -- cumulative frames and end-effector pose;
* :mod:`jacobian`     -- geometric Jacobian.

Conventions:
    - Joint angles are in radians in URDF / UR5 model order (joints 1..6).
    - Lengths are in metres.
    - Poses are expressed in the URDF ``base_link`` frame (the same frame
      reported by PyBullet's ``RobotModel.get_tool_pose``).
    - ``forward_kinematics`` returns a :class:`teleop_contract.Pose` whose
      orientation is a unit quaternion ``(qx, qy, qz, qw)``.
    - ``forward_kinematics_transform`` returns the equivalent 4x4 matrix
      ``T_base_tool``.
"""

from .chain import (
    forward_kinematics,
    forward_kinematics_all,
    forward_kinematics_frames,
    forward_kinematics_matrix,
    forward_kinematics_transform,
    get_end_effector_pose,
)
from .dh import dh_transform, joint_transform, standard_dh_transform
from .jacobian import geometric_jacobian
from .parameters import (
    NUMBER_OF_JOINTS,
    UR5_BASE_TRANSFORM,
    UR5_DH_PARAMETERS,
    UR5_TOOL_TRANSFORM,
)
from .rotations import (
    pose_from_transform,
    quaternion_to_rotation_matrix,
    rotation_matrix_to_quaternion,
    rotation_z,
    transform_from_pose,
)
from .validation import validate_joint_angles

# Backwards-compatible private alias from the original single-file module.
_validate_joint_angles = validate_joint_angles

__all__ = [
    "NUMBER_OF_JOINTS",
    "UR5_BASE_TRANSFORM",
    "UR5_DH_PARAMETERS",
    "UR5_TOOL_TRANSFORM",
    "dh_transform",
    "forward_kinematics",
    "forward_kinematics_all",
    "forward_kinematics_frames",
    "forward_kinematics_matrix",
    "forward_kinematics_transform",
    "geometric_jacobian",
    "get_end_effector_pose",
    "joint_transform",
    "pose_from_transform",
    "quaternion_to_rotation_matrix",
    "rotation_matrix_to_quaternion",
    "rotation_z",
    "standard_dh_transform",
    "transform_from_pose",
    "validate_joint_angles",
]

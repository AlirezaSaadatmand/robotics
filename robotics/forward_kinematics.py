"""
Forward Kinematics for the Universal Robots UR5.

This module implements:
    1. Standard Denavit-Hartenberg transformations.
    2. Forward kinematics (joint angles -> end-effector pose).
    3. Intermediate transformation matrices.
    4. Geometric Jacobian calculation.

Conventions:
    - Joint angles are in radians.
    - Lengths are in meters.
    - The returned transformation maps tool coordinates
      into the robot base frame.
    - Joint order: UR5 joints 1 through 6.
"""

import numpy as np


# UR5 Standard DH Parameters
# Each row: [a_i, alpha_i, d_i]
UR5_DH_PARAMETERS = np.array([
    [0.0,       np.pi / 2, 0.089159],
    [-0.425,    0.0,       0.0],
    [-0.39225,  0.0,       0.0],
    [0.0,       np.pi / 2, 0.10915],
    [0.0,      -np.pi / 2, 0.09465],
    [0.0,       0.0,       0.0823],
], dtype=float)

NUMBER_OF_JOINTS = 6


def _validate_joint_angles(joint_angles):
    """
    Validate and convert joint angles to a NumPy array.

    Args:
        joint_angles: Six joint angles in radians.

    Returns:
        np.ndarray: Validated array with shape (6,).
    """
    q = np.asarray(joint_angles, dtype=float)

    if q.shape != (NUMBER_OF_JOINTS,):
        raise ValueError(
            "UR5 requires exactly 6 joint angles."
        )

    if not np.all(np.isfinite(q)):
        raise ValueError(
            "Joint angles must contain only finite values."
        )

    return q


def dh_transform(a, alpha, d, theta):
    """
    Calculate a standard Denavit-Hartenberg transformation.

    Args:
        a: Link length (meters).
        alpha: Link twist (radians).
        d: Link offset (meters).
        theta: Joint angle (radians).

    Returns:
        np.ndarray: A 4x4 homogeneous transformation matrix.
    """
    cos_theta = np.cos(theta)
    sin_theta = np.sin(theta)
    cos_alpha = np.cos(alpha)
    sin_alpha = np.sin(alpha)

    return np.array([
        [
            cos_theta,
            -sin_theta * cos_alpha,
            sin_theta * sin_alpha,
            a * cos_theta
        ],
        [
            sin_theta,
            cos_theta * cos_alpha,
            -cos_theta * sin_alpha,
            a * sin_theta
        ],
        [
            0.0,
            sin_alpha,
            cos_alpha,
            d
        ],
        [
            0.0,
            0.0,
            0.0,
            1.0
        ]
    ], dtype=float)


def forward_kinematics(joint_angles):
    """
    Compute the forward kinematics of the UR5 robot.

    Args:
        joint_angles: Iterable containing 6 joint angles in radians.

    Returns:
        np.ndarray: 4x4 transformation matrix (T_base_tool).

        The upper-left 3x3 block represents orientation.
        The upper-right 3x1 column represents position.
    """
    q = _validate_joint_angles(joint_angles)

    T = np.eye(4, dtype=float)

    for i in range(NUMBER_OF_JOINTS):
        a, alpha, d = UR5_DH_PARAMETERS[i]

        A = dh_transform(
            a=a,
            alpha=alpha,
            d=d,
            theta=q[i]
        )

        T = T @ A

    return T


def forward_kinematics_all(joint_angles):
    """
    Compute transformation matrices for all robot links.

    Args:
        joint_angles: Six joint angles in radians.

    Returns:
        list[np.ndarray]:
            A list containing 7 transformation matrices:
            - Base frame (identity).
            - Frame after joint 1.
            - Frame after joint 2.
            - ...
            - Frame after joint 6 (tool frame).
    """
    q = _validate_joint_angles(joint_angles)

    transforms = [np.eye(4, dtype=float)]

    T = np.eye(4, dtype=float)

    for i in range(NUMBER_OF_JOINTS):
        a, alpha, d = UR5_DH_PARAMETERS[i]

        A = dh_transform(
            a=a,
            alpha=alpha,
            d=d,
            theta=q[i]
        )

        T = T @ A
        transforms.append(T.copy())

    return transforms


def get_end_effector_pose(joint_angles):
    """
    Extract the position and rotation of the end-effector.

    Args:
        joint_angles: Six joint angles in radians.

    Returns:
        tuple:
            position: np.ndarray with shape (3,).
            rotation: np.ndarray with shape (3, 3).
    """
    T = forward_kinematics(joint_angles)

    position = T[:3, 3].copy()
    rotation = T[:3, :3].copy()

    return position, rotation


def geometric_jacobian(joint_angles):
    """
    Compute the 6x6 geometric Jacobian of the UR5.

    The Jacobian maps joint velocities to end-effector
    linear and angular velocities:

        V = J(q) @ q_dot

    The first three rows represent linear velocity (m/s).
    The last three rows represent angular velocity (rad/s).

    Args:
        joint_angles: Six joint angles in radians.

    Returns:
        np.ndarray: A 6x6 geometric Jacobian matrix.
    """
    transforms = forward_kinematics_all(joint_angles)

    T_end = transforms[-1]
    p_end = T_end[:3, 3]

    J = np.zeros((6, NUMBER_OF_JOINTS), dtype=float)

    for i in range(NUMBER_OF_JOINTS):
        # Joint axis expressed in the base frame.
        z_axis = transforms[i][:3, 2]

        # Joint origin expressed in the base frame.
        p_joint = transforms[i][:3, 3]

        # Linear velocity contribution.
        J[:3, i] = np.cross(
            z_axis,
            p_end - p_joint
        )

        # Angular velocity contribution.
        J[3:, i] = z_axis

    return J


if __name__ == "__main__":
    # Example joint configuration (radians).
    q = np.zeros(6)

    T = forward_kinematics(q)

    position, rotation = get_end_effector_pose(q)

    J = geometric_jacobian(q)

    np.set_printoptions(precision=5, suppress=True)

    print("UR5 Forward Kinematics")
    print("-" * 40)

    print("\nJoint angles (rad):")
    print(q)

    print("\nEnd-effector transformation (T_base_tool):")
    print(T)

    print("\nEnd-effector position (meters):")
    print(position)

    print("\nEnd-effector rotation:")
    print(rotation)

    print("\nGeometric Jacobian:")
    print(J)

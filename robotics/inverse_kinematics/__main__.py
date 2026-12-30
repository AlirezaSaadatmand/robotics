"""Command-line demonstration for the UR5 inverse kinematics package."""

from __future__ import annotations

import numpy as np

from ..forward_kinematics import forward_kinematics
from . import solve_inverse_kinematics


def main() -> None:
    target_joints = np.array([0.3, -1.1, 0.8, -1.2, 0.35, 0.4], dtype=float)
    seed = np.array([0.1, -1.0, 0.9, -1.0, 0.3, 0.2], dtype=float)
    target = forward_kinematics(target_joints)
    result = solve_inverse_kinematics(target, seed)

    np.set_printoptions(precision=5, suppress=True)
    print("UR5 Inverse Kinematics")
    print("-" * 40)
    print("Target position (m):", np.asarray(target.position))
    print("Target orientation (xyzw):", np.asarray(target.orientation))
    print("Seed joints (rad):", seed)
    print("Success:", result.success)
    print("Status:", result.message)
    print("Position error (m):", result.position_error)
    print("Orientation error (rad):", result.orientation_error)
    if result.joints is not None:
        print("Solved joints (rad):", np.asarray(result.joints))


if __name__ == "__main__":
    main()

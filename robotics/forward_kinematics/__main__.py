"""Command-line demonstration for the UR5 forward kinematics package."""

from __future__ import annotations

import numpy as np

from . import forward_kinematics, geometric_jacobian, get_end_effector_pose


def main() -> None:
    q = np.zeros(6, dtype=float)
    pose = forward_kinematics(q)
    position, rotation = get_end_effector_pose(q)
    jacobian = geometric_jacobian(q)

    np.set_printoptions(precision=5, suppress=True)
    print("UR5 Forward Kinematics")
    print("-" * 40)
    print("Joint angles (rad):", q)
    print("Position (m):", np.asarray(pose.position))
    print("Orientation (xyzw):", np.asarray(pose.orientation))
    print("Rotation matrix:\n", rotation)
    print("Position only:\n", position)
    print("Geometric Jacobian:\n", jacobian)


if __name__ == "__main__":
    main()

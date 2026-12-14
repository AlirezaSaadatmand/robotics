
from dataclasses import dataclass
from typing import Protocol, Tuple, Optional


Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]
JointAngles = Tuple[float, float, float, float, float, float]


@dataclass
class Pose:
    position: Vector3
    orientation: Quaternion


class OrientationInterface(Protocol):

    def rotate(
        self,
        quaternion: Quaternion,
        axis: Vector3,
        angle: float
    ) -> Quaternion:
        """Rotate around a base-frame axis in radians.
        Return a normalized quaternion in xyzw order.
        """
        ...


class KinematicsInterface(Protocol):

    def forward(self, joints: JointAngles) -> Pose:
        """Return the end-effector pose."""
        ...

    def inverse(
        self,
        target: Pose,
        current_joints: JointAngles
    ) -> Optional[JointAngles]:
        """Return joint angles or None if IK fails."""
        ...


class SimulationInterface(Protocol):

    def get_joint_positions(self) -> JointAngles:
        ...

    def set_joint_positions(self, joints: JointAngles) -> None:
        ...

    def step(self) -> None:
        ...

"""PyBullet UR5 model wrapper: loading, joint/tool state, and rendering helpers.

This module only reads/writes simulator state; the kinematics math lives in
``robotics.forward_kinematics`` so both layers stay independent.
"""

from __future__ import annotations

from math import isfinite
from typing import Sequence

import pybullet as bullet

from config.robot_config import (
    TOOL_LINK_NAME,
    UR5_HOME_JOINTS,
    UR5_JOINT_NAMES,
    UR5_URDF_PATH,
)
from teleop_contract import Pose

JointAngles = tuple[float, float, float, float, float, float]
Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


class RobotModel:
    """Wrapper around a loaded UR5 URDF in a PyBullet physics client."""

    def __init__(
        self,
        client_id: int,
        urdf_path: str | None = None,
        *,
        base_position: Sequence[float] = (0.0, 0.0, 0.0),
        base_orientation: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        use_fixed_base: bool = True,
    ) -> None:
        self.client_id = int(client_id)
        self.urdf_path = str(urdf_path if urdf_path is not None else UR5_URDF_PATH)

        self.robot_id = bullet.loadURDF(
            self.urdf_path,
            basePosition=list(base_position),
            baseOrientation=list(base_orientation),
            useFixedBase=use_fixed_base,
            flags=bullet.URDF_USE_INERTIA_FROM_FILE,
            physicsClientId=self.client_id,
        )

        self._joint_name_to_index: dict[str, int] = {}
        self._joint_indices_by_name: dict[str, int] = {}
        self._joint_limits_by_index: dict[int, tuple[float, float]] = {}
        self._max_forces_by_index: dict[int, float] = {}
        self._tool_link_index: int | None = None

        self._discover_robot()

        self.joint_names: tuple[str, ...] = UR5_JOINT_NAMES
        self.joint_indices: tuple[int, ...] = tuple(
            self._joint_indices_by_name[name] for name in self.joint_names
        )
        self.tool_link_index: int = self._tool_link_index  # type: ignore[assignment]
        self.tool_link_name = TOOL_LINK_NAME

    def _discover_robot(self) -> None:
        num_joints = bullet.getNumJoints(
            self.robot_id, physicsClientId=self.client_id
        )
        for joint_index in range(num_joints):
            info = bullet.getJointInfo(
                self.robot_id, joint_index, physicsClientId=self.client_id
            )
            joint_name = info[1].decode("utf-8")
            joint_type = info[2]
            link_name = info[12].decode("utf-8")
            self._joint_name_to_index[joint_name] = joint_index
            if joint_type == bullet.JOINT_REVOLUTE:
                self._joint_indices_by_name[joint_name] = joint_index
                self._joint_limits_by_index[joint_index] = (
                    float(info[8]),
                    float(info[9]),
                )
                self._max_forces_by_index[joint_index] = float(info[10])
            if link_name == TOOL_LINK_NAME:
                self._tool_link_index = joint_index

        missing = [name for name in UR5_JOINT_NAMES if name not in self._joint_indices_by_name]
        if missing:
            raise ValueError(
                f"URDF {self.urdf_path!r} is missing revolute joints: {missing}"
            )
        if self._tool_link_index is None:
            raise ValueError(
                f"URDF {self.urdf_path!r} does not contain tool link {TOOL_LINK_NAME!r}"
            )

    # ------------------------------------------------------------------
    # Joint state
    # ------------------------------------------------------------------
    def get_joint_positions(self) -> JointAngles:
        """Read joint angles (radians) in UR5 model order."""
        states = bullet.getJointStates(
            self.robot_id, list(self.joint_indices), physicsClientId=self.client_id
        )
        return tuple(float(state[0]) for state in states)  # type: ignore[return-value]

    def get_joint_velocities(self) -> JointAngles:
        """Read joint velocities (rad/s) in UR5 model order."""
        states = bullet.getJointStates(
            self.robot_id, list(self.joint_indices), physicsClientId=self.client_id
        )
        return tuple(float(state[1]) for state in states)  # type: ignore[return-value]

    def set_joint_positions(self, joints: Sequence[float]) -> None:
        """Teleport/reset joint positions (radians) in UR5 model order.

        This is a direct state reset (useful for initialization and tests);
        smooth motor-driven motion is handled by ``RobotController``.
        """
        values = self._validate_joint_vector(joints)
        for joint_index, angle in zip(self.joint_indices, values):
            bullet.resetJointState(
                self.robot_id,
                joint_index,
                float(angle),
                physicsClientId=self.client_id,
            )

    def set_joint_motor_targets(
        self,
        targets: Sequence[float],
        *,
        max_forces: Sequence[float] | None = None,
        position_gains: tuple[float, float, float] | None = None,
    ) -> None:
        """Apply PyBullet position control targets to all six joints."""
        values = self._validate_joint_vector(targets)
        if max_forces is None:
            forces = [
                self._max_forces_by_index[joint_index]
                for joint_index in self.joint_indices
            ]
        else:
            forces = [float(force) for force in max_forces]
            if len(forces) != len(self.joint_indices):
                raise ValueError("max_forces must have six entries")
            if any(force < 0.0 for force in forces):
                raise ValueError("max_forces must be non-negative")
        kwargs = {}
        if position_gains is not None:
            kwargs["positionGains"] = list(position_gains)
        bullet.setJointMotorControlArray(
            self.robot_id,
            list(self.joint_indices),
            bullet.POSITION_CONTROL,
            targetPositions=[float(value) for value in values],
            forces=forces,
            physicsClientId=self.client_id,
            **kwargs,
        )

    def get_joint_limits(self) -> tuple[tuple[float, float], ...]:
        """Return URDF joint limits in UR5 model order."""
        return tuple(self._joint_limits_by_index[idx] for idx in self.joint_indices)

    def get_joint_name_map(self) -> dict[str, int]:
        """Return a copy of the joint-name -> PyBullet index mapping."""
        return dict(self._joint_name_to_index)

    # ------------------------------------------------------------------
    # Tool state
    # ------------------------------------------------------------------
    def get_tool_pose(self) -> Pose:
        """Read the tool0 pose (position + xyzw quaternion) in the world frame."""
        state = bullet.getLinkState(
            self.robot_id,
            self.tool_link_index,
            computeForwardKinematics=True,
            physicsClientId=self.client_id,
        )
        position = tuple(float(value) for value in state[4])
        orientation = tuple(float(value) for value in state[5])
        return Pose(position=position, orientation=orientation)  # type: ignore[arg-type]

    def get_tool_position(self) -> Vector3:
        """Read only the tool position (metres) in the world frame."""
        return self.get_tool_pose().position

    def get_tool_orientation(self) -> Quaternion:
        """Read only the tool orientation quaternion (xyzw)."""
        return self.get_tool_pose().orientation

    # ------------------------------------------------------------------
    # Simulation helpers
    # ------------------------------------------------------------------
    def step(self) -> None:
        """Advance the physics client by one simulation step."""
        bullet.stepSimulation(physicsClientId=self.client_id)

    def reset_to_home(self) -> JointAngles:
        """Reset the robot to the configured home joint angles."""
        home = tuple(float(value) for value in UR5_HOME_JOINTS)
        self.set_joint_positions(home)
        self.set_joint_motor_targets(home)
        return home  # type: ignore[return-value]

    @staticmethod
    def _validate_joint_vector(joints: Sequence[float]) -> tuple[float, ...]:
        try:
            values = tuple(float(value) for value in joints)
        except (TypeError, ValueError) as exc:
            raise ValueError("joint angles must be numeric") from exc
        if len(values) != len(UR5_JOINT_NAMES):
            raise ValueError(
                f"expected {len(UR5_JOINT_NAMES)} joint angles, got {len(values)}"
            )
        if any(not isfinite(value) for value in values):
            raise ValueError("joint angles must be finite")
        return values

    def __repr__(self) -> str:
        return (
            f"RobotModel(robot_id={self.robot_id}, client_id={self.client_id}, "
            f"tool_link_index={self.tool_link_index})"
        )


__all__ = ["RobotModel"]

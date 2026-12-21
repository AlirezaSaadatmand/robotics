"""Real-time joint controller for the simulated UR5.

The controller accepts joint-space goals (for example, from the WASD
controller panel or converted from an IK solution), moves the commanded joint
targets toward the goal with bounded joint speed and acceleration, and applies
the result to the simulated robot.  The acceleration bound gives smooth starts
and stops instead of abrupt target steps.  Rejected/failed goals do not change
the previously accepted goal.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import copysign, isfinite, sqrt
from numbers import Integral
from typing import Optional, Sequence

from config.robot_config import (
    SIMULATION_TIME_STEP,
    UR5_HOME_JOINTS,
    UR5_JOINT_LIMITS,
    UR5_JOINT_NAMES,
    UR5_MAX_JOINT_SPEEDS,
)

JointAngles = tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class ControllerStatus:
    """Last controller command/update status for GUI or solver feedback."""

    accepted: bool
    moving: bool
    message: str
    goal_joints: JointAngles
    commanded_joints: JointAngles


class RobotController:
    """Joint-space controller with bounded motion and safe goal handling."""

    def __init__(
        self,
        robot_model,
        *,
        max_joint_speeds: Sequence[float] | None = None,
        max_joint_accelerations: Sequence[float] | None = None,
        joint_limits: Sequence[tuple[float, float]] | None = None,
        default_dt: float = SIMULATION_TIME_STEP,
    ) -> None:
        self.robot = robot_model
        self.joint_limits = tuple(
            joint_limits if joint_limits is not None else UR5_JOINT_LIMITS
        )
        if len(self.joint_limits) != len(UR5_JOINT_NAMES):
            raise ValueError("joint_limits must have six entries")
        speeds = tuple(
            float(speed)
            for speed in (
                max_joint_speeds
                if max_joint_speeds is not None
                else UR5_MAX_JOINT_SPEEDS
            )
        )
        if len(speeds) != len(UR5_JOINT_NAMES):
            raise ValueError("max_joint_speeds must have six entries")
        if any(not isfinite(speed) or speed <= 0.0 for speed in speeds):
            raise ValueError("max_joint_speeds must be positive finite values")
        self.max_joint_speeds = speeds

        # Default acceleration limit: fast enough to follow large IK goals,
        # gentle enough to make WASD jogging visibly smooth.
        accelerations = tuple(
            float(acceleration)
            for acceleration in (
                max_joint_accelerations
                if max_joint_accelerations is not None
                else tuple(3.0 * speed for speed in speeds)
            )
        )
        if len(accelerations) != len(UR5_JOINT_NAMES):
            raise ValueError("max_joint_accelerations must have six entries")
        if any(
            not isfinite(acceleration) or acceleration <= 0.0
            for acceleration in accelerations
        ):
            raise ValueError(
                "max_joint_accelerations must be positive finite values"
            )
        self.max_joint_accelerations = accelerations

        if not isfinite(default_dt) or default_dt <= 0.0:
            raise ValueError("default_dt must be positive")
        self.default_dt = float(default_dt)

        # Start tracking from the robot's actual configuration.
        current = self._validate_measured(self.robot.get_joint_positions())
        self._goal = current
        self._command = current
        self._velocity: JointAngles = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._last_error: Optional[str] = None

    # ------------------------------------------------------------------
    # Goal handling
    # ------------------------------------------------------------------
    def set_joint_goal(self, joints: Sequence[float]) -> bool:
        """Accept a joint goal, clamping it to the configured joint limits.

        Returns ``True`` on success.  Invalid input (wrong length, non-numeric,
        non-finite) is rejected and the previous goal is preserved.
        """
        try:
            candidate = self._validate_goal(joints)
        except (TypeError, ValueError) as exc:
            self._report_failure(f"Joint goal rejected: {exc}")
            return False
        self._goal = candidate
        self._last_error = None
        return True

    def jog_joint(self, joint_index: int, delta: float) -> bool:
        """Increment one joint goal by ``delta`` radians and clamp to limits.

        Used by keyboard/button jog controls. Invalid input is rejected and
        the previous accepted goal is preserved.
        """
        try:
            if isinstance(joint_index, bool) or not isinstance(joint_index, Integral):
                raise ValueError("joint_index must be an integer")
            index = int(joint_index)
            if not 0 <= index < len(UR5_JOINT_NAMES):
                raise ValueError(
                    f"joint_index must be in [0, {len(UR5_JOINT_NAMES) - 1}]"
                )
            delta_value = float(delta)
            if not isfinite(delta_value):
                raise ValueError("delta must be finite")
        except (TypeError, ValueError) as exc:
            self._report_failure(f"Joint jog rejected: {exc}")
            return False

        candidate = list(self._goal)
        candidate[index] += delta_value
        return self.set_joint_goal(candidate)

    def apply_ik_result(self, result: Optional[Sequence[float]]) -> bool:
        """Accept an IK result or keep the previous goal when IK failed.

        ``None`` is the interface's failure return value; in that case the
        previous accepted goal remains active and the failure is reported.
        """
        if result is None:
            self._report_failure("IK failed; keeping the last accepted goal")
            return False
        return self.set_joint_goal(result)

    def reject(self, message: str = "Target rejected; keeping the last accepted goal") -> None:
        """Record a rejected target without changing the active goal."""
        self._report_failure(message)

    def reset(self, *, joints: Sequence[float] | None = None) -> None:
        """Jump the robot and controller to ``joints`` (home by default)."""
        target = (
            self._validate_goal(UR5_HOME_JOINTS)
            if joints is None
            else self._validate_goal(joints)
        )
        self.robot.set_joint_positions(target)
        self.robot.set_joint_motor_targets(target)
        self._goal = target
        self._command = target
        self._velocity = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._last_error = None

    # ------------------------------------------------------------------
    # Real-time update
    # ------------------------------------------------------------------
    def update(self, dt: float | None = None) -> bool:
        """Advance commanded targets toward the goal and apply motor commands.

        Each joint moves at most ``speed * dt`` per call, with its commanded
        velocity limited by ``acceleration * dt`` and reduced smoothly when
        approaching the goal so it stops without overshoot.  Returns ``True``
        if the commanded target changed (robot still moving toward goal).
        """
        step_dt = self.default_dt if dt is None else float(dt)
        if not isfinite(step_dt) or step_dt <= 0.0:
            raise ValueError("dt must be a positive finite number")

        moving = False
        new_commands = []
        new_velocities = []
        for current, goal, velocity, speed, acceleration in zip(
            self._command,
            self._goal,
            self._velocity,
            self.max_joint_speeds,
            self.max_joint_accelerations,
        ):
            error = goal - current
            if abs(error) <= 1e-12:
                next_value = goal
                next_velocity = 0.0
            else:
                direction = 1.0 if error > 0.0 else -1.0
                # Discrete braking envelope: the next commanded speed must be
                # low enough that, after this step, the joint can still stop
                # at the goal with the acceleration bound.  This avoids the
                # abrupt velocity drop caused by snapping onto the goal.
                a_dt = acceleration * step_dt
                braking_limit = -a_dt + sqrt(a_dt * a_dt + 2.0 * acceleration * abs(error))
                desired_speed = min(speed, braking_limit)
                desired_velocity = direction * desired_speed
                max_velocity_change = a_dt
                change = desired_velocity - velocity
                if abs(change) > max_velocity_change:
                    change = copysign(max_velocity_change, change)
                next_velocity = velocity + change
                # Also enforce the configured speed limit in case the caller
                # started with a non-zero velocity and a lower speed limit.
                next_velocity = max(-speed, min(speed, next_velocity))
                step = next_velocity * step_dt
                if abs(step) >= abs(error):
                    next_value = goal
                    next_velocity = 0.0
                else:
                    next_value = current + step
            if abs(next_value - current) > 1e-12:
                moving = True
            new_commands.append(next_value)
            new_velocities.append(next_velocity)
        self._command = tuple(new_commands)  # type: ignore[assignment]
        self._velocity = tuple(new_velocities)  # type: ignore[assignment]
        self.robot.set_joint_motor_targets(self._command)
        return moving

    def sync_to_robot(self) -> None:
        """Synchronize commanded/goal states with the robot's actual joints."""
        current = self._validate_measured(self.robot.get_joint_positions())
        self._goal = current
        self._command = current
        self._velocity = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def is_at_goal(self, tolerance: float = 1e-3) -> bool:
        """Return ``True`` when measured robot joints are within tolerance of goal."""
        measured = self.robot.get_joint_positions()
        return all(
            abs(float(actual) - goal) <= tolerance
            for actual, goal in zip(measured, self._goal)
        )

    # ------------------------------------------------------------------
    # Introspection
    # ------------------------------------------------------------------
    @property
    def goal_joints(self) -> JointAngles:
        """Currently accepted joint goal in radians."""
        return self._goal

    @property
    def commanded_joints(self) -> JointAngles:
        """Joint motor targets currently sent to the simulator (radians)."""
        return self._command

    @property
    def commanded_velocities(self) -> JointAngles:
        """Smoothed commanded joint velocities (rad/s)."""
        return self._velocity

    @property
    def last_error(self) -> Optional[str]:
        """Last rejection/failure message, or ``None`` after a valid goal."""
        return self._last_error

    def get_status(self) -> ControllerStatus:
        """Return a snapshot suitable for GUI/status display."""
        measured = self.robot.get_joint_positions()
        at_goal = all(
            abs(float(actual) - goal) <= 1e-3 for actual, goal in zip(measured, self._goal)
        )
        message = self._last_error if self._last_error else (
            "At goal" if at_goal else "Moving toward goal"
        )
        return ControllerStatus(
            accepted=self._last_error is None,
            moving=not at_goal,
            message=message,
            goal_joints=self._goal,
            commanded_joints=self._command,
        )

    # ------------------------------------------------------------------
    # Validation
    # ------------------------------------------------------------------
    def _validate_goal(self, joints: Sequence[float]) -> JointAngles:
        try:
            values = tuple(float(value) for value in joints)
        except (TypeError, ValueError) as exc:
            raise ValueError("joint angles must be numeric") from exc
        if len(values) != len(UR5_JOINT_NAMES):
            raise ValueError(
                f"expected {len(UR5_JOINT_NAMES)} joint angles, got {len(values)}"
            )
        if not all(isfinite(value) for value in values):
            raise ValueError("joint angles must be finite")
        clamped = tuple(
            min(max(value, lower), upper)
            for value, (lower, upper) in zip(values, self.joint_limits)
        )
        return clamped  # type: ignore[return-value]

    def _validate_measured(self, joints: Sequence[float]) -> JointAngles:
        values = tuple(float(value) for value in joints)
        if len(values) != len(UR5_JOINT_NAMES) or not all(
            isfinite(value) for value in values
        ):
            raise ValueError("robot model returned invalid joint positions")
        return values  # type: ignore[return-value]

    def _report_failure(self, message: str) -> None:
        self._last_error = message


# Descriptive alias for callers that refer to joint-space control explicitly.
JointController = RobotController

__all__ = [
    "ControllerStatus",
    "JointController",
    "RobotController",
]

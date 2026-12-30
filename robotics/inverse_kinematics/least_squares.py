"""Damped least-squares iteration for UR5 inverse kinematics."""

from __future__ import annotations

import math
from typing import Optional

import numpy as np

from ..forward_kinematics import (
    forward_kinematics_transform,
    geometric_jacobian,
)
from ..forward_kinematics.rotations import rotation_matrix_to_quaternion


def rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """Return the axis-angle vector (radians) of a 3x3 rotation matrix."""
    qx, qy, qz, qw = rotation_matrix_to_quaternion(rotation)
    if qw < 0.0:
        qx, qy, qz, qw = -qx, -qy, -qz, -qw
    vector = np.array([qx, qy, qz], dtype=float)
    length = float(np.linalg.norm(vector))
    if length < 1e-12:
        return np.zeros(3, dtype=float)
    angle = 2.0 * math.atan2(length, qw)
    return vector * (angle / length)


def pose_errors(
    q: np.ndarray,
    target_position: np.ndarray,
    target_rotation: Optional[np.ndarray],
) -> tuple[np.ndarray, np.ndarray, float, float, np.ndarray, float]:
    """Evaluate FK at ``q`` and return errors and the required velocity.

    When ``target_rotation`` is ``None`` only the position error contributes
    to the cost (position-only IK).
    """
    transform = forward_kinematics_transform(q)
    position = transform[:3, 3]
    position_error = target_position - position
    position_norm = float(np.linalg.norm(position_error))
    if target_rotation is None:
        orientation_error = np.zeros(3, dtype=float)
        orientation_norm = 0.0
    else:
        orientation_error = rotation_vector(target_rotation @ transform[:3, :3].T)
        orientation_norm = float(np.linalg.norm(orientation_error))
    cost = position_norm * position_norm + orientation_norm * orientation_norm
    return (
        position_error,
        orientation_error,
        position_norm,
        orientation_norm,
        transform,
        cost,
    )


def solve_from_seed(
    target_position: np.ndarray,
    target_rotation: Optional[np.ndarray],
    seed: np.ndarray,
    lower: np.ndarray,
    upper: np.ndarray,
    *,
    position_tolerance: float,
    orientation_tolerance: float,
    max_iterations: int,
    max_step: float,
    initial_damping: float,
) -> tuple[bool, np.ndarray, float, float, int]:
    """Run one damped least-squares solve from ``seed``."""
    q = np.clip(np.asarray(seed, dtype=float), lower, upper)
    damping = initial_damping
    best_cost = math.inf
    best_q = q.copy()
    best_position_error = math.inf
    best_orientation_error = math.inf
    stalled = 0

    for iteration in range(max_iterations):
        (
            position_error,
            orientation_error,
            position_norm,
            orientation_norm,
            _transform,
            cost,
        ) = pose_errors(q, target_position, target_rotation)

        if cost < best_cost:
            best_cost = cost
            best_q = q.copy()
            best_position_error = position_norm
            best_orientation_error = orientation_norm

        if (
            position_norm <= position_tolerance
            and orientation_norm <= orientation_tolerance
        ):
            return True, q, position_norm, orientation_norm, iteration

        full_jacobian = geometric_jacobian(q)
        if target_rotation is None:
            jacobian = full_jacobian[:3, :]
            error = position_error
        else:
            jacobian = full_jacobian
            error = np.concatenate((position_error, orientation_error))
        normal = jacobian.T @ jacobian + damping * np.eye(6)
        gradient = jacobian.T @ error
        try:
            step = np.linalg.solve(normal, gradient)
        except np.linalg.LinAlgError:
            break

        step_norm = float(np.linalg.norm(step))
        if not math.isfinite(step_norm) or step_norm < 1e-12:
            stalled += 1
            if stalled > 3:
                break
            damping = min(1e4, damping * 10.0)
            continue
        if step_norm > max_step:
            step *= max_step / step_norm

        accepted = False
        alpha = 1.0
        for _ in range(8):
            candidate = np.clip(q + alpha * step, lower, upper)
            if float(np.max(np.abs(candidate - q))) < 1e-12:
                break
            _ep, _eo, _pn, _on, _tf, candidate_cost = pose_errors(
                candidate, target_position, target_rotation
            )
            if candidate_cost < cost - 1e-15:
                q = candidate
                damping = max(1e-6, damping * 0.4)
                accepted = True
                break
            alpha *= 0.5

        if not accepted:
            damping = min(1e4, damping * 5.0)
            stalled += 1
            if stalled > 6:
                break
        else:
            stalled = 0

    return (
        False,
        best_q,
        best_position_error,
        best_orientation_error,
        max_iterations,
    )


__all__ = ["pose_errors", "rotation_vector", "solve_from_seed"]

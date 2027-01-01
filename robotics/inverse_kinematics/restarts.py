"""Deterministic fallback seeds for inverse-kinematics restarts."""

from __future__ import annotations

import math

import numpy as np

from .parameters import (
    CURATED_RESTART_SEEDS,
    RANDOM_RESTART_COUNT,
    RESTART_SEED,
)


def restart_seeds(lower: np.ndarray, upper: np.ndarray) -> list[np.ndarray]:
    """Return deterministic fallback seeds within the joint limits."""
    curated = [
        np.clip(np.asarray(seed, dtype=float), lower, upper)
        for seed in CURATED_RESTART_SEEDS
    ]
    # Sample around one full turn per joint where possible: UR5 kinematics is
    # 2*pi-periodic, so covering [-pi, pi] reaches every pose branch without
    # wasting restarts on duplicate angles near +/-2*pi limits.
    restart_lower = np.maximum(lower, -math.pi)
    restart_upper = np.minimum(upper, math.pi)
    invalid = restart_lower > restart_upper
    restart_lower = np.where(invalid, lower, restart_lower)
    restart_upper = np.where(invalid, upper, restart_upper)
    generator = np.random.default_rng(RESTART_SEED)
    random_seeds = [
        generator.uniform(restart_lower, restart_upper)
        for _ in range(RANDOM_RESTART_COUNT)
    ]
    return curated + random_seeds


__all__ = ["restart_seeds"]

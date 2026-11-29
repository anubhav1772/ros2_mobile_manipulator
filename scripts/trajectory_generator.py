"""Joint-space trajectories with zero endpoint velocity and acceleration."""

import numpy as np


def quintic_trajectory(start, goal, time, duration):
    """Return position, velocity and acceleration (scalar or vector endpoints)."""
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    if start.shape != goal.shape or not np.all(np.isfinite(start)) or not np.all(np.isfinite(goal)):
        raise ValueError("Endpoints must have identical shapes and finite values")
    if not np.isfinite(time) or not np.isfinite(duration) or duration <= 0:
        raise ValueError("Time must be finite and duration positive and finite")

    s = np.clip(time / duration, 0.0, 1.0)
    h = 10 * s**3 - 15 * s**4 + 6 * s**5
    dh = 30 * s**2 * (1 - s)**2 / duration
    ddh = 60 * s * (1 - s) * (1 - 2 * s) / duration**2
    delta = goal - start
    return start + delta * h, delta * dh, delta * ddh


def minimum_quintic_duration(start, goal, velocity_limit):
    """Minimum duration satisfying the reference speed bound for every joint."""
    start, goal, limit = map(lambda x: np.asarray(x, dtype=float), (start, goal, velocity_limit))
    if start.shape != goal.shape or start.size == 0:
        raise ValueError("Endpoints must have identical nonempty shapes")
    if not all(np.all(np.isfinite(x)) for x in (start, goal, limit)) or np.any(limit <= 0):
        raise ValueError("Endpoints must be finite and speed limits positive and finite")
    return float(np.max(1.875 * np.abs(goal - start) / np.broadcast_to(limit, start.shape)))

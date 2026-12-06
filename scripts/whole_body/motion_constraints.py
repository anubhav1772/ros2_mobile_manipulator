"""Linear kinematic constraints in canonical body-frame control coordinates."""
from dataclasses import dataclass
import numpy as np
from .forward_kinematics import vector
from ..mecanum.kinematics import MecanumKinematics


@dataclass(frozen=True)
class LinearConstraints:
    A: np.ndarray
    lower: np.ndarray
    upper: np.ndarray

    def __post_init__(self):
        A, l, u = (np.asarray(v, dtype=float).copy() for v in (self.A, self.lower, self.upper))
        if A.ndim != 2 or A.shape[1] == 0 or l.shape != (A.shape[0],) or u.shape != l.shape or not np.isfinite(A).all() or np.isnan(l).any() or np.isnan(u).any() or np.isposinf(l).any() or np.isneginf(u).any():
            raise ValueError('Invalid linear constraint arrays')
        for name, value in [('A', A), ('lower', l), ('upper', u)]:
            object.__setattr__(self, name, value)

    def append(self, other):
        return LinearConstraints(np.vstack((self.A, other.A)), np.r_[self.lower, other.lower], np.r_[self.upper, other.upper])

    def violation(self, velocity):
        v = self.A @ vector(velocity, self.A.shape[1])
        return float(max(0., np.max(self.lower - v, initial=0.), np.max(v - self.upper, initial=0.)))


def motion_constraints(q, joint_limits, dt, whole_body=True, max_arm_speed=1., max_base_speed=.5, max_yaw_speed=1., max_wheel_speed=12., mecanum=None, polygon_sides=16):
    """Bound arm velocity and next position, planar speed, yaw and all wheel rates.

    An inscribed regular polygon conservatively bounds the Euclidean base speed.
    Wheel rates use the repository's ideal Mecanum model, never post-clipped.
    """
    q = vector(q, 6)
    limits = np.asarray(joint_limits, dtype=float)
    arm_speed = np.broadcast_to(np.asarray(max_arm_speed, dtype=float), (6,))
    wheel_speed = np.broadcast_to(np.asarray(max_wheel_speed, dtype=float), (4,))
    values = np.r_[dt, max_base_speed, max_yaw_speed, arm_speed, wheel_speed]
    if limits.shape != (6, 2) or np.isnan(limits).any() or np.any(limits[:, 0] >= limits[:, 1]) or not np.isfinite(values).all() or np.any(values <= 0):
        raise ValueError('Invalid joint limits or motion limits')
    if not isinstance(polygon_sides, (int, np.integer)) or polygon_sides < 4 or polygon_sides % 2:
        raise ValueError('polygon_sides must be even and >= 4')
    lo = np.maximum(-arm_speed, (limits[:, 0] - q) / dt)
    hi = np.minimum(arm_speed, (limits[:, 1] - q) / dt)
    if not whole_body:
        return LinearConstraints(np.eye(6), lo, hi)
    base = np.array([max_base_speed, max_base_speed, max_yaw_speed])
    box = LinearConstraints(np.eye(9), np.r_[-base, lo], np.r_[base, hi])
    angles = (2 * np.arange(polygon_sides) + 1) * np.pi / polygon_sides
    A = np.zeros((polygon_sides, 9))
    A[:, :2] = np.column_stack((np.cos(angles), np.sin(angles)))
    polygon = LinearConstraints(A, np.full(polygon_sides, -np.inf), np.full(polygon_sides, max_base_speed * np.cos(np.pi / polygon_sides)))
    M = (MecanumKinematics() if mecanum is None else mecanum).inverse_matrix
    wheels = np.column_stack((M, np.zeros((4, 6))))
    return box.append(polygon).append(LinearConstraints(wheels, -wheel_speed, wheel_speed))

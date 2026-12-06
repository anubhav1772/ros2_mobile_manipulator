"""Policy-aware velocity dampers for positive, uncapped distance witnesses."""
from dataclasses import dataclass
import json
from pathlib import Path
import numpy as np
from .motion_constraints import LinearConstraints


@dataclass(frozen=True)
class CollisionSettings:
    alpha: float = 5.
    activation_buffer_m: float = .025
    cutoff_m: float = .1
    clearance_tolerance_m: float = 1e-6
    integration_samples: int = 4
    max_backtracks: int = 12
    allow_recovery: bool = False

    def __post_init__(self):
        values = [self.alpha, self.activation_buffer_m, self.cutoff_m, self.clearance_tolerance_m]
        if not np.isfinite(values).all() or min(values) <= 0 or self.clearance_tolerance_m >= self.activation_buffer_m:
            raise ValueError('Invalid collision settings')
        if any(type(v) is not int or v < 1 for v in (self.integration_samples, self.max_backtracks)) or type(self.allow_recovery) is not bool:
            raise ValueError('Invalid sample/backtrack count or recovery flag')

    @classmethod
    def load(cls, path):
        # Repository configs are JSON-compatible YAML.
        return cls(**json.loads(Path(path).read_text()))


@dataclass(frozen=True)
class Clearance:
    pair: tuple
    margin: float
    distance: float
    capped: bool = False
    gradient: np.ndarray | None = None

    @property
    def gap(self):
        return self.distance - self.margin


class CollisionBlocked(RuntimeError):
    """No valid constraint can be constructed at the current pose."""


def collision_constraints(rows, settings, whole_body=True):
    """Build J_d u >= -alpha*(d-margin); fail closed for unusable active rows."""
    A, lower, active = [], [], []
    n = 9 if whole_body else 6
    for row in rows:
        if not np.isfinite([row.distance, row.margin]).all() or row.margin < 0:
            raise CollisionBlocked(f'Invalid distance/margin: {row.pair}')
        if row.capped:
            if row.gap <= settings.activation_buffer_m:
                raise CollisionBlocked(f'Cutoff too short for active pair: {row.pair}')
            continue
        if row.gap > settings.activation_buffer_m:
            continue
        if row.distance <= 1e-9 or row.gradient is None:
            raise CollisionBlocked(f'No positive-distance gradient: {row.pair}')
        g = np.asarray(row.gradient, dtype=float)
        if g.shape != (9,) or not np.isfinite(g).all():
            raise CollisionBlocked(f'Invalid distance gradient: {row.pair}')
        A.append(g if whole_body else g[3:]); lower.append(-settings.alpha * row.gap); active.append(row.pair)
    return LinearConstraints(np.asarray(A).reshape(-1, n), np.asarray(lower), np.full(len(A), np.inf)), active


class MujocoClearanceOracle:
    """Read-only kinematic oracle; owns scratch state, holds passive DOFs fixed."""
    def __init__(self, jacobian, policy, initial_data, settings):
        import mujoco
        self.jacobian, self.backend = jacobian, jacobian.backend
        self.mapping, self.model = jacobian.velocity_map, jacobian.backend.model
        self.settings = settings
        self.decisions = tuple(policy.clearance_pairs(require_resolved=True))
        if not self.decisions:
            raise ValueError('No protected pairs')
        if self.backend.cutoff <= max(d.margin_m for d in self.decisions) + settings.activation_buffer_m:
            raise ValueError('Distance cutoff must exceed all margins + activation buffer')
        self.template = initial_data.qpos.copy()
        self.data = mujoco.MjData(self.model)
        # Validate planar root before using the model.
        self.mapping.matrix(initial_data)

    def set_pose(self, q, base, z):
        import mujoco
        ra = self.mapping.root_qpos
        self.data.qpos[:] = self.template
        yaw = base[2]
        self.data.qpos[ra:ra+7] = [base[0], base[1], z, np.cos(yaw/2), 0., 0., np.sin(yaw/2)]
        self.data.qpos[self.mapping.arm_qpos] = q
        self.data.qvel[:] = 0.
        mujoco.mj_forward(self.model, self.data)
        return self.data

    def sample(self, q, base, z, gradients=False):
        data = self.set_pose(q, base, z)
        B = self.mapping.matrix(data) if gradients else None
        rows = []
        for decision in self.decisions:
            a, b = decision.pair
            r = self.backend.query(data, a, b)
            gradient = None
            if gradients and not r.capped and r.distance - decision.margin_m <= self.settings.activation_buffer_m and r.witnesses is not None:
                g = self.jacobian.query(data, a, b, B)
                gradient = g.gradient
            rows.append(Clearance(decision.pair, decision.margin_m, r.distance, r.capped, gradient))
        return rows

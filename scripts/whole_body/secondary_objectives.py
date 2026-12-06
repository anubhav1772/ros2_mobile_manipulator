"""Optional strictly task-preserving secondary objectives for differential QP."""
from dataclasses import dataclass
import numpy as np
from .jacobian import arm_jacobian
from .motion_constraints import LinearConstraints
from .qp_inverse_kinematics import solve_qp

NOMINAL_ARM = (-np.pi/2, -1.2, 1., -1.3, -.7, .2)


@dataclass(frozen=True)
class SecondarySettings:
    posture_weight: float = 0.
    manipulability_weight: float = 0.
    posture_gain: float = .5
    manipulability_gain: float = .15
    max_secondary_speed: float = .25
    epsilon: float = 1e-4
    fd_step: float = 1e-4
    nominal: tuple = NOMINAL_ARM

    def __post_init__(self):
        v = np.array([self.posture_weight, self.manipulability_weight, self.posture_gain, self.manipulability_gain, self.max_secondary_speed, self.epsilon, self.fd_step])
        q = np.asarray(self.nominal, dtype=float)
        if not np.isfinite(v).all() or np.any(v[:4] < 0) or np.any(v[4:] <= 0) or q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('Invalid secondary-objective settings')
        object.__setattr__(self, 'nominal', tuple(float(x) for x in q))

    @property
    def enabled(self):
        return self.posture_weight > 0 or self.manipulability_weight > 0


def arm_metrics(robot, q, orientation_length=.3, epsilon=1e-4):
    """Regularized log-volume and smallest singular value of scaled arm J."""
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all() or not np.isfinite([orientation_length, epsilon]).all() or min(orientation_length, epsilon) <= 0:
        raise ValueError('Invalid manipulability arguments')
    J = np.r_[np.ones(3), np.full(3, orientation_length)][:, None]*arm_jacobian(robot, q)
    s = np.linalg.svd(J, compute_uv=False)
    return float(.5*np.log(s*s+epsilon).sum()), float(s[-1])


def manipulability_gradient(robot, q, orientation_length=.3, epsilon=1e-4, step=1e-4):
    """Central differences of a smooth regularized objective, not det(J)."""
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all() or not np.isfinite(step) or step <= 0:
        raise ValueError('Invalid gradient arguments')
    gradient = np.empty(6)
    for j in range(6):
        dq = np.zeros(6); dq[j] = step
        gradient[j] = (arm_metrics(robot, q+dq, orientation_length, epsilon)[0]-arm_metrics(robot, q-dq, orientation_length, epsilon)[0])/(2*step)
    return gradient


def secondary_rows(robot, q, settings, orientation_length):
    """Least-squares terms on arm velocity; the primary task is fixed separately."""
    q = np.asarray(q, dtype=float)
    E = np.column_stack((np.zeros((6, 3)), np.eye(6)))
    rows, targets = [], []
    if settings.posture_weight > 0:
        v = np.clip(settings.posture_gain*(np.asarray(settings.nominal)-q), -settings.max_secondary_speed, settings.max_secondary_speed)
        w = np.sqrt(settings.posture_weight)
        rows.append(w*E); targets.append(w*v)
    if settings.manipulability_weight > 0:
        grad = manipulability_gradient(robot, q, orientation_length, settings.epsilon, settings.fd_step)
        v = settings.manipulability_gain*grad
        v /= max(1., np.linalg.norm(v)/settings.max_secondary_speed)
        w = np.sqrt(settings.manipulability_weight)
        rows.append(w*E); targets.append(w*v)
    return (np.vstack(rows), np.concatenate(targets)) if rows else (np.empty((0, 9)), np.empty(0))


def refine_command(J, primary, constraints, rows, targets, damping, weights, backend, tolerance=1e-7):
    """Minimize secondary residuals and regularization with J u = J u_primary.

    Use an independent orthonormal row-space basis to avoid redundant equality
    constraints at singular configurations. Retain primary on solver failure;
    both candidates satisfy the original hard constraints within tolerance.
    """
    if primary.velocity is None or not len(rows):
        return primary, 'disabled' if not len(rows) else 'primary_failed', 0.
    u0 = primary.velocity
    _, s, vh = np.linalg.svd(J, full_matrices=False)
    rank = int(np.count_nonzero(s > np.finfo(float).eps*max(J.shape)*s[0])) if len(s) else 0
    R = vh[:rank]
    refined_constraints = constraints.append(LinearConstraints(R, R@u0, R@u0)) if rank else constraints
    result = solve_qp(rows, targets, refined_constraints, damping, weights, backend, tolerance)
    if result.velocity is None:
        return primary, 'fallback_'+result.status, 0.
    delta = float(np.max(np.abs(J@(result.velocity-u0))))
    if delta > tolerance or constraints.violation(result.velocity) > tolerance:
        return primary, 'fallback_primary_preservation', 0.
    return result, 'refined', delta

"""Constrained weighted differential IK; no dynamics or collision constraints yet."""
from dataclasses import dataclass
import numpy as np
from .forward_kinematics import vector
from .jacobian import whole_body_jacobian
from .inverse_kinematics import DampedIK, IKResult, integrate_base
from .ik_weights import positive_vector
from .motion_constraints import LinearConstraints, motion_constraints
from ..mecanum.kinematics import MecanumKinematics


@dataclass(frozen=True)
class QPStep:
    velocity: np.ndarray | None
    status: str
    max_violation: float | None

    @property
    def solved(self):
        return self.velocity is not None


def solve_qp(J, twist, constraints, damping=.05, weights=None, backend='osqp', feasibility_tolerance=1e-6):
    """Solve weighted DLS with A u in [lower, upper]. Return no command on failure.

    J and twist must already be task-scaled. SciPy is a reference backend,
    not an automatic fallback; OSQP is the intended controller backend.
    """
    J = np.asarray(J, dtype=float)
    if J.ndim != 2 or not all(J.shape) or not np.isfinite(J).all() or not np.isfinite(damping) or damping <= 0 or not np.isfinite(feasibility_tolerance) or feasibility_tolerance <= 0:
        raise ValueError('Invalid Jacobian, damping or feasibility tolerance')
    m, n = J.shape
    twist = vector(twist, m)
    w = np.ones(n) if weights is None else positive_vector(weights, n, 'weights')
    if constraints.A.shape[1] != n or backend not in ('osqp', 'scipy'):
        raise ValueError('Invalid constraint dimensions or backend')
    if np.any(constraints.lower > constraints.upper):
        return QPStep(None, 'primal_infeasible', None)
    H = J.T @ J + damping**2 * np.diag(w)
    g = -J.T @ twist
    A, l, u = constraints.A, constraints.lower, constraints.upper
    if backend == 'osqp':
        import osqp
        from scipy import sparse
        solver = osqp.OSQP()
        solver.setup(P=sparse.csc_matrix(np.triu(H)), q=g, A=sparse.csc_matrix(A), l=l, u=u, verbose=False, eps_abs=1e-9, eps_rel=1e-9, max_iter=10000)
        result = solver.solve()
        status = result.info.status.lower().replace(' ', '_')
        x = result.x if status == 'solved' else None
    else:
        from scipy.optimize import LinearConstraint, minimize, linprog
        # Avoid redundant completely unbounded rows in SLSQP.
        mask = np.isfinite(l) | np.isfinite(u)
        A, l, u = A[mask], l[mask], u[mask]
        # Most IK constraints contain zero. Otherwise find a feasible starting point.
        x0 = np.zeros(n)
        if constraints.violation(x0) > feasibility_tolerance:
            up, low = np.isfinite(u), np.isfinite(l)
            lp = linprog(np.zeros(n), A_ub=np.vstack((A[up], -A[low])), b_ub=np.r_[u[up], -l[low]], bounds=[(None, None)] * n, method='highs')
            if not lp.success:
                return QPStep(None, 'primal_infeasible' if lp.status == 2 else 'reference_feasibility_failed', None)
            x0 = lp.x
        eq = l == u
        cons = [LinearConstraint(A[k], l[k], u[k]) for k in (eq, ~eq) if np.any(k)]
        # Center at unconstrained optimum; scale objective for small velocities.
        optimum = np.linalg.solve(H, -g)
        if constraints.violation(optimum) <= 1e-10:
            x, status = optimum, 'solved'
        else:
            def objective(x):
                d = x - optimum
                return .5 * d @ H @ d
            result = minimize(objective, x0, jac=lambda x: H @ (x - optimum), constraints=cons, method='SLSQP', options={'ftol': 1e-13, 'maxiter': 300})
            x, status = (result.x, 'solved') if result.success else (None, 'reference_solver_failed')
    if x is None or not np.isfinite(x).all():
        return QPStep(None, status if x is None else 'nonfinite_solution', None)
    violation = constraints.violation(x)
    if violation > feasibility_tolerance:
        return QPStep(None, 'constraint_violation', violation)
    return QPStep(np.asarray(x).copy(), 'solved', violation)


@dataclass(frozen=True)
class QPIKResult(IKResult):
    velocity_history: np.ndarray
    dt_history: np.ndarray
    max_constraint_violation: float


class QPIK(DampedIK):
    """Same FK, pose error and weights as DampedIK, but hard linear constraints.

    The iterative solver never clips the arm configuration or scales a solved
    command after optimization. Backtracking changes integration duration only.
    """
    def __init__(self, robot, max_wheel_speed=12., backend='osqp', polygon_sides=16, mecanum=None, **kwargs):
        super().__init__(robot, **kwargs)
        self.max_wheel_speed = positive_vector(np.broadcast_to(max_wheel_speed, (4,)), 4, 'wheel speeds')
        self.backend, self.polygon_sides = backend, polygon_sides
        self.mecanum = MecanumKinematics() if mecanum is None else mecanum
        self.feasibility_tolerance = 1e-6
        if backend not in ('osqp', 'scipy'):
            raise ValueError('Unknown backend')

    def constraints(self, q, whole_body):
        return motion_constraints(q, self.joint_limits, self.dt, whole_body, self.max_arm_speed, self.max_base_speed, self.max_yaw_speed, self.max_wheel_speed, self.mecanum, self.polygon_sides)

    def _qp_step(self, q, base, z, error, whole_body, extra=None):
        J = whole_body_jacobian(self.robot, q, base, z)
        J = J if whole_body else J[:, 3:]
        s = self._scale(error)
        constraints = self.constraints(q, whole_body)
        if extra is not None:
            constraints = constraints.append(extra)
        weights = self.weights if whole_body else self.weights[3:]
        return solve_qp(s[:, None] * J[:len(error)], self.gain * s * error, constraints, self.damping, weights, self.backend, self.feasibility_tolerance)

    def differential_step(self, q, base_pose, target, whole_body=False, base_z=0., extra=None):
        """Return QPStep, not a raw velocity. Caller must check .solved."""
        q, base, target = vector(q, 6), vector(base_pose, 3), self._target(target)
        return self._qp_step(q, base, base_z, self._error(q, base, base_z, target), whole_body, extra)

    def solve(self, q, target, base_pose=(0., 0., 0.), whole_body=False, base_z=0.):
        q, base, target = vector(q, 6).copy(), vector(base_pose, 3).copy(), self._target(target)
        lower, upper = self.joint_limits.T
        if np.any(q < lower) or np.any(q > upper):
            raise ValueError('Initial arm configuration violates joint limits')
        qs, bases, velocities, dts = [q.copy()], [base.copy()], [], []
        status, worst = 'max_iterations', 0.
        for k in range(self.max_iterations + 1):
            error = self._error(q, base, base_z, target)
            ep, er = float(np.linalg.norm(error[:3])), float(np.linalg.norm(error[3:]))
            if ep <= self.position_tolerance and er <= self.orientation_tolerance:
                status = 'converged'
                break
            if k == self.max_iterations:
                break
            step = self._qp_step(q, base, base_z, error, whole_body)
            if not step.solved:
                status = step.status
                break
            u = step.velocity
            worst = max(worst, step.max_violation)
            s = self._scale(error)
            merit, accepted = np.linalg.norm(s * error), False
            for j in range(12):
                dt = self.dt * .5**j
                q_new = q + dt * u[-6:]
                if np.any(q_new < lower - self.dt * self.feasibility_tolerance) or np.any(q_new > upper + self.dt * self.feasibility_tolerance):
                    continue
                base_new = integrate_base(base, u[:3], dt) if whole_body else base.copy()
                if np.linalg.norm(s * self._error(q_new, base_new, base_z, target)) < merit - 1e-12:
                    q, base = q_new, base_new
                    qs.append(q.copy()); bases.append(base.copy()); velocities.append(u.copy()); dts.append(dt)
                    accepted = True
                    break
            if not accepted:
                status = 'stalled'
                break
        return QPIKResult(q.copy(), base.copy(), status == 'converged', status, len(qs)-1, ep, er, np.asarray(qs), np.asarray(bases), np.asarray(velocities).reshape(-1, 9 if whole_body else 6), np.asarray(dts), worst)

"""Collision-aware kinematic QP IK; sampled clearance checks, not a safety certificate."""
from dataclasses import dataclass
import numpy as np
from .forward_kinematics import vector
from .inverse_kinematics import integrate_base
from .qp_inverse_kinematics import QPIKResult
from .collision_constraints import collision_constraints, CollisionBlocked


@dataclass(frozen=True)
class CollisionIKResult(QPIKResult):
    minimum_gap_history_m: np.ndarray
    active_count_history: np.ndarray
    rejected_steps: int
    detail: str


def advance(q, base, u, dt, whole_body):
    return q + dt * u[-6:], integrate_base(base, u[:3], dt) if whole_body else base.copy()


def gaps(rows):
    result = {r.pair: r.gap for r in rows}
    if not result or len(result) != len(rows) or not np.isfinite(list(result.values())).all():
        raise CollisionBlocked('Empty, duplicate or invalid clearance records')
    return result


def check_sample(rows, previous, tolerance):
    """Safe pairs stay safe; during recovery each violated pair cannot worsen."""
    now = gaps(rows)
    if now.keys() != previous.keys():
        raise CollisionBlocked('Protected pair set changed during integration')
    if any(r.distance <= 1e-9 for r in rows):
        return False
    return all(now[k] >= min(0., old) - tolerance for k, old in previous.items())


def deficit(values):
    return sum(max(0., -x) for x in values.values())


class CollisionAwareIK:
    def __init__(self, solver, oracle, settings):
        self.solver, self.oracle, self.settings = solver, oracle, settings

    def solve(self, q, target, base_pose=(0., 0., 0.), whole_body=True, base_z=0.):
        s, cfg = self.solver, self.settings
        q, base, target = vector(q, 6).copy(), vector(base_pose, 3).copy(), s._target(target)
        lower, upper = s.joint_limits.T
        if np.any(q < lower) or np.any(q > upper):
            raise ValueError('Initial arm configuration violates limits')
        rows = self.oracle.sample(q, base, base_z, gradients=True)
        current = gaps(rows)
        qs, bases, velocities, dts, active_counts = [q.copy()], [base.copy()], [], [], []
        min_gaps = [min(current.values())]
        rejected, worst, detail, status = 0, 0., '', 'max_iterations'
        tol = cfg.clearance_tolerance_m
        for k in range(s.max_iterations + 1):
            error = s._error(q, base, base_z, target)
            ep, er = float(np.linalg.norm(error[:3])), float(np.linalg.norm(error[3:]))
            recovering = min(current.values()) < -tol
            # Reject penetration before the convergence test, even at the goal.
            if any(r.distance <= 1e-9 for r in rows):
                status, detail = 'invalid_clearance', 'Touching or penetrating protected geometry; no recovery gradient'
                break
            if recovering and not cfg.allow_recovery:
                status, detail = 'initial_clearance_violation', 'Start outside configured clearance; recovery disabled'
                break
            try:
                extra, active = collision_constraints(rows, cfg, whole_body)
            except CollisionBlocked as exc:
                status, detail = 'invalid_gradient', str(exc)
                break
            if not recovering and ep <= s.position_tolerance and er <= s.orientation_tolerance:
                status = 'converged'
                break
            if k == s.max_iterations:
                break
            # During recovery prefer minimum motion satisfying the damper; do not chase the target.
            step = s._qp_step(q, base, base_z, np.zeros_like(error) if recovering else error, whole_body, extra)
            if not step.solved:
                status, detail = step.status, 'Constrained QP returned no usable command'
                break
            u = step.velocity
            worst = max(worst, step.max_violation)
            scale = s._scale(error)
            merit = np.linalg.norm(scale * error)
            accepted = False
            for j in range(cfg.max_backtracks):
                dt = s.dt * .5**j
                qn, bn = advance(q, base, u, dt, whole_body)
                if np.any(qn < lower - s.dt*s.feasibility_tolerance) or np.any(qn > upper + s.dt*s.feasibility_tolerance):
                    rejected += 1; continue
                # Check intermediate states, not merely endpoints. No swept-volume guarantee.
                prev = current
                for f in np.linspace(1./cfg.integration_samples, 1., cfg.integration_samples):
                    qi, bi = advance(q, base, u, dt*f, whole_body)
                    candidate = self.oracle.sample(qi, bi, base_z)
                    if not check_sample(candidate, prev, tol) or not check_sample(candidate, current, tol) or (not recovering and min(gaps(candidate).values()) < -tol):
                        break
                    prev = gaps(candidate)
                else:
                    progress = deficit(prev) < deficit(current) - 1e-12 if recovering else np.linalg.norm(scale*s._error(qn, bn, base_z, target)) < merit - 1e-12
                    if progress:
                        q, base = qn, bn
                        rows = self.oracle.sample(q, base, base_z, gradients=True)
                        current = gaps(rows)
                        qs.append(q.copy()); bases.append(base.copy()); velocities.append(u.copy()); dts.append(dt)
                        active_counts.append(len(active)); min_gaps.append(min(current.values()))
                        accepted = True
                        break
                rejected += 1
            if not accepted:
                status, detail = 'blocked_or_stalled', 'No sampled-clearance-preserving step with sufficient progress'
                break
        return CollisionIKResult(q.copy(), base.copy(), status == 'converged', status, len(qs)-1, ep, er, np.asarray(qs), np.asarray(bases), np.asarray(velocities).reshape(-1, 9 if whole_body else 6), np.asarray(dts), worst, np.asarray(min_gaps), np.asarray(active_counts, dtype=int), rejected, detail)

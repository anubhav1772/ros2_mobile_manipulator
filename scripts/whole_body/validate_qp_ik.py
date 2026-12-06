"""Convergence, motion limits and independent weighted-QP regressions."""
import argparse
import json
from pathlib import Path
import numpy as np
from .forward_kinematics import RobotKinematics
from .inverse_kinematics import weighted_damped_least_squares, integrate_base
from .jacobian import whole_body_jacobian
from .ik_weights import PRESETS, control_weights, motion_metrics
from .motion_constraints import LinearConstraints
from .qp_inverse_kinematics import QPIK, solve_qp


def audit_history(solver, result, whole_body=True):
    """Independent trajectory audit using actual accepted durations and wheel mapping."""
    q, base, u, dt = result.q_history, result.base_history, result.velocity_history, result.dt_history
    finite = all(np.isfinite(a).all() for a in (q, base, u, dt))
    lower, upper = solver.joint_limits.T
    joint = max(0., float(np.max(lower - q)), float(np.max(q - upper)))
    arm = float(np.max(np.abs(u[:, -6:]), initial=0.))
    speed = float(np.max(np.linalg.norm(u[:, :2], axis=1), initial=0.)) if whole_body else 0.
    yaw = float(np.max(np.abs(u[:, 2]), initial=0.)) if whole_body else 0.
    wheel = np.max(np.abs(u[:, :3] @ solver.mecanum.inverse_matrix.T), axis=0, initial=0.) if whole_body else np.zeros(4)
    integration = float(np.max(np.abs(np.diff(q, axis=0) - dt[:, None] * u[:, -6:]), initial=0.))
    for i in range(len(u)):
        expected = integrate_base(base[i], u[i, :3], dt[i]) if whole_body else base[i]
        integration = max(integration, float(np.max(np.abs(expected - base[i+1]))))
    tol = solver.feasibility_tolerance
    passed = finite and joint <= solver.dt * tol and arm <= solver.max_arm_speed + tol and speed <= solver.max_base_speed + tol and yaw <= solver.max_yaw_speed + tol and np.all(wheel <= solver.max_wheel_speed + tol) and integration <= 1e-10 and result.max_constraint_violation <= tol and bool(np.all((dt > 0) & (dt <= solver.dt)))
    return dict(passed=bool(passed), max_joint_violation_rad=joint, max_arm_speed_rad_s=arm, max_base_speed_m_s=speed, max_yaw_speed_rad_s=yaw, max_wheel_speeds_rad_s=wheel.tolist(), max_integration_error=integration, max_constraint_violation=result.max_constraint_violation)


def benchmark(robot, samples=100, seed=42, limits=None, backend='osqp', max_wheel_speed=12.):
    solvers = {p: QPIK(robot, joint_limits=limits, weights=control_weights(p), backend=backend, max_wheel_speed=max_wheel_speed) for p in PRESETS}
    ref = solvers['balanced']
    lower, upper = ref.joint_limits.T
    lo, hi = np.maximum(lower + .2, -2.5), np.minimum(upper - .2, 2.5)
    if samples < 1 or np.any(lo >= hi):
        raise ValueError('Invalid sample count or joint range')
    rng = np.random.default_rng(seed)
    q0 = np.array([-np.pi/2, -1.2, 1., -1.3, -.7, .2])
    base0 = np.array([.1, -.2, .6])
    if np.any(q0 < lower) or np.any(q0 > upper):
        raise ValueError('Benchmark posture outside limits')
    T = robot.forward(q0, base0)
    T[:3, 3] += [.08, .04, 0.]
    cases = [('allocation', q0, base0, T)]
    for i in range(samples):
        q, base = rng.uniform(lo, hi), rng.uniform([-1., -1., -np.pi], [1., 1., np.pi])
        goal_q = q + rng.uniform(-.12, .12, 6)
        goal_base = base + rng.uniform([-.08]*3, [.08]*3)
        cases.append((f'random_{i}', q, base, robot.forward(goal_q, goal_base)))
    rows = []
    for name, q, base, T in cases:
        for task, target in [('position', T[:3, 3]), ('pose', T)]:
            for preset, solver in solvers.items():
                result = solver.solve(q, target, base, True)
                audit = audit_history(solver, result)
                rows.append(dict(case=name, task=task, preset=preset, status=result.status, converged=result.converged, iterations=result.iterations, position_error_m=result.position_error_m, orientation_error_rad=result.orientation_error_rad, audit=audit, **motion_metrics(result)))
    summary = {}
    for p in PRESETS:
        for task in ('position', 'pose'):
            group = [r for r in rows if r['case'] != 'allocation' and r['preset'] == p and r['task'] == task]
            summary[f'{p}/{task}'] = dict(cases=len(group), converged=sum(r['converged'] for r in group), convergence_rate=sum(r['converged'] for r in group)/len(group), constraints_passed=all(r['audit']['passed'] for r in group), max_wheel_speed_rad_s=max(max(r['audit']['max_wheel_speeds_rad_s']) for r in group), max_base_speed_m_s=max(r['audit']['max_base_speed_m_s'] for r in group))
    allocation = {r['preset']: r for r in rows if r['case'] == 'allocation' and r['task'] == 'pose'}
    a, b = allocation['arm-preferred'], allocation['base-preferred']
    allocation_ok = all(r['converged'] and r['audit']['passed'] for r in rows if r['case'] == 'allocation') and a['base_path_m'] < b['base_path_m'] and a['arm_travel_rad'] > b['arm_travel_rad']
    # Small commands have no active constraints: compare to weighted DLS directly.
    J = whole_body_jacobian(robot, q0, base0)
    S = np.r_[np.ones(3), np.full(3, ref.orientation_length)]
    J = S[:, None] * J
    v = np.array([.001, -.002, .001, .001, 0., -.001])
    expected = weighted_damped_least_squares(J, v, ref.damping, ref.weights)
    eq = solve_qp(J, v, ref.constraints(q0, True), ref.damping, ref.weights, backend)
    eq_error = float(np.max(np.abs(eq.velocity - expected))) if eq.solved else None
    equivalence = eq.solved and eq_error <= 1e-6
    # Force multiple active constraints (at upper joint limit; wheel demand too high).
    qedge = q0.copy(); qedge[0] = upper[0] - .001
    if not np.isfinite(qedge[0]):
        raise ValueError('Finite shoulder-pan upper limit required for stress test')
    demand = np.array([1., 1., 2., 3., 0., 0., 0., 0., 0.])
    edge_constraints = ref.constraints(qedge, True)
    edge = solve_qp(np.eye(9), demand, edge_constraints, backend=backend)
    edge_ok = edge.solved and edge.velocity[3] <= .001/ref.dt + 1e-6 and edge_constraints.violation(edge.velocity) <= 1e-6 and edge_constraints.violation(demand) > 0.
    wheel = solve_qp(np.eye(9), demand, QPIK(robot, joint_limits=limits, max_wheel_speed=2., backend=backend).constraints(qedge, True), backend=backend)
    wheel_max = float(np.max(np.abs(ref.mecanum.inverse(wheel.velocity[:3])))) if wheel.solved else None
    wheel_ok = wheel.solved and wheel_max <= 2. + 1e-6 and wheel_max >= 2. - 1e-5
    conflict = LinearConstraints(np.array([[1.], [1.]]), np.array([1., -np.inf]), np.array([np.inf, 0.]))
    infeasible = solve_qp(np.ones((1,1)), np.zeros(1), conflict, backend=backend)
    infeasible_ok = not infeasible.solved and infeasible.status == 'primal_infeasible'
    singular = solve_qp(np.zeros((6,9)), np.ones(6), ref.constraints(q0, True), backend=backend)
    home = np.clip(np.array([-np.pi/2, -1.57, 0., -1.57, 0., 0.]), lower, upper)
    J_home = whole_body_jacobian(robot, home, base0)[:, 3:]
    singular_arm = solve_qp(S[:, None] * J_home, np.ones(6), ref.constraints(home, False), ref.damping, ref.weights[3:], backend)
    singular_ok = singular.solved and np.max(np.abs(singular.velocity)) <= 1e-6 and singular_arm.solved and ref.constraints(home, False).violation(singular_arm.velocity) <= 1e-6
    arm = ref.solve(q0, robot.forward(q0 + [.03,.04,-.03,.02,.04,.02], base0), base0, False)
    arm_ok = arm.converged and audit_history(ref, arm, False)['passed']
    # Large displacement stresses wheel and base constraints in actual IK trajectory.
    target = robot.forward(q0, base0); target[:3,3] += [1., .5, -.1]
    extended = ref.solve(q0, target, base0, True)
    extended_audit = audit_history(ref, extended)
    checks = dict(inactive_equivalence=bool(equivalence), active_joint_velocity=bool(edge_ok), active_wheel_limit=bool(wheel_ok), infeasible_rejected=bool(infeasible_ok), singular_finite=bool(singular_ok), fixed_base=bool(arm_ok), extended_reach=bool(extended.converged and extended_audit['passed']), allocation=bool(allocation_ok))
    passed = all(checks.values()) and all(r['audit']['passed'] for r in rows) and all(r['convergence_rate'] >= .95 for r in summary.values())
    return dict(backend=backend, samples=samples, seed=seed, max_wheel_speed_rad_s=max_wheel_speed, checks=checks, inactive_max_error=eq_error, active_wheel_max_rad_s=wheel_max, infeasible_status=infeasible.status, home_arm_min_singular_value=float(np.linalg.svd(J_home, compute_uv=False)[-1]), extended_audit=extended_audit, summary=summary, allocation=allocation, cases=rows, passed=bool(passed), note='Kinematic local targets. Motion-limit audit uses numerical tolerances; no collision or dynamic safety validation.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--model', type=Path, help='Optional compiled MJCF for joint-limit intersection')
    p.add_argument('--backend', choices=['osqp','scipy'], default='osqp')
    p.add_argument('--max-wheel-speed', type=float, default=12.)
    p.add_argument('--samples', type=int, default=100)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    robot = RobotKinematics(args.urdf)
    limits = None
    if args.model:
        import mujoco
        model = mujoco.MjModel.from_xml_path(str(args.model))
        ids = [model.joint(n).id for n in robot.joint_names]
        limits = model.jnt_range[ids].copy()
        limits[~model.jnt_limited[ids].astype(bool)] = [-np.inf, np.inf]
    report = benchmark(robot, args.samples, args.seed, limits, args.backend, args.max_wheel_speed)
    report.update(urdf=str(args.urdf), model=str(args.model) if args.model else None)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    for name, row in report['summary'].items():
        print(f"{name}: {row['converged']}/{row['cases']} converged; constraints={'PASS' if row['constraints_passed'] else 'FAIL'}; peak wheel={row['max_wheel_speed_rad_s']:.4f} rad/s")
    print('Checks:', report['checks'])
    print(f"Backend: {args.backend}; overall: {'PASS' if report['passed'] else 'FAIL'}")
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

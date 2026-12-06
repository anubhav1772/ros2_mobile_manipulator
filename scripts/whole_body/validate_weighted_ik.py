"""Compare normalized whole-body motion preferences on identical FK targets."""
import argparse
import json
from pathlib import Path
import numpy as np
from .forward_kinematics import RobotKinematics
from .inverse_kinematics import DampedIK
from .ik_weights import PRESETS, control_weights, motion_metrics
from .pose_error import pose_error


def benchmark(robot, samples=100, seed=42, limits=None):
    solvers = {p: DampedIK(robot, joint_limits=limits, weights=control_weights(p)) for p in PRESETS}
    original = DampedIK(robot, joint_limits=limits)
    lower, upper = original.joint_limits.T
    rng = np.random.default_rng(seed)
    lo, hi = np.maximum(lower + .2, -2.5), np.minimum(upper - .2, 2.5)
    if samples < 1 or np.any(lo >= hi):
        raise ValueError('Positive samples and sufficient interior joint range required')
    q = np.array([-np.pi/2, -1.2, 1., -1.3, -.7, .2])
    if np.any(q < lower) or np.any(q > upper):
        raise ValueError('Comparison posture outside joint limits')
    base = np.array([.1, -.2, .6])
    T = robot.forward(q, base)
    T[:3, 3] += [.08, .04, 0.]
    cases = [('allocation', q, base, T)]
    for i in range(samples):
        q = rng.uniform(lo, hi)
        base = rng.uniform([-1., -1., -np.pi], [1., 1., np.pi])
        goal_q = q + rng.uniform(-.12, .12, 6)
        goal_base = base + rng.uniform([-.08, -.08, -.08], [.08, .08, .08])
        cases.append((f'random_{i}', q, base, robot.forward(goal_q, goal_base)))
    rows, identity_ok = [], True
    for name, q, base, T in cases:
        for task, target in [('position', T[:3, 3]), ('pose', T)]:
            old = original.differential_step(q, base, target, True)
            new = solvers['unweighted'].differential_step(q, base, target, True)
            identity_ok &= bool(np.array_equal(old, new))
            for preset, solver in solvers.items():
                result = solver.solve(q, target, base, True)
                actual = robot.forward(result.q, result.base_pose)
                e = target - actual[:3, 3] if task == 'position' else pose_error(actual, target)
                ep, er = float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))
                finite = bool(np.isfinite(result.q_history).all() and np.isfinite(result.base_history).all() and np.isfinite([ep, er]).all())
                bounds = bool(np.all(result.q_history >= lower - 1e-10) and np.all(result.q_history <= upper + 1e-10))
                meets = ep <= solver.position_tolerance and er <= solver.orientation_tolerance
                passed = bool(finite and bounds and result.converged and meets)
                rows.append(dict(case=name, task=task, preset=preset, status=result.status, iterations=result.iterations, position_error_m=ep, orientation_error_rad=er, finite=finite, bounds_ok=bounds, passed=passed, q_start=q.tolist(), base_start=base.tolist(), target=target.tolist(), q_final=result.q.tolist(), base_final=result.base_pose.tolist(), **motion_metrics(result)))
    summary = {}
    for preset in PRESETS:
        for task in ('position', 'pose'):
            group = [r for r in rows if r['preset'] == preset and r['task'] == task and r['case'] != 'allocation']
            summary[f'{preset}/{task}'] = dict(cases=len(group), passed=sum(r['passed'] for r in group), convergence_rate=sum(r['passed'] for r in group)/len(group), max_position_error_m=max(r['position_error_m'] for r in group), max_orientation_error_rad=max(r['orientation_error_rad'] for r in group), mean_base_path_m=float(np.mean([r['base_path_m'] for r in group])), mean_arm_travel_rad=float(np.mean([r['arm_travel_rad'] for r in group])))
    allocation = {r['preset']: r for r in rows if r['case'] == 'allocation' and r['task'] == 'pose'}
    a, b = allocation['arm-preferred'], allocation['base-preferred']
    allocation_ok = all(r['passed'] for r in rows if r['case'] == 'allocation') and a['base_path_m'] < b['base_path_m'] and a['arm_travel_rad'] > b['arm_travel_rad']
    passed = bool(identity_ok and allocation_ok and all(r['finite'] and r['bounds_ok'] for r in rows) and all(r['convergence_rate'] >= .95 for r in summary.values()))
    return dict(samples=samples, seed=seed, weights={p: s.weights.tolist() for p, s in solvers.items()}, identity_step_exact=identity_ok, allocation_passed=allocation_ok, allocation=allocation, summary=summary, passed=passed, cases=rows, note='Local kinematic targets only; no collision, dynamics or global convergence certification. Allocation preference is soft.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--model', type=Path, help='Optional compiled MJCF for joint-limit intersection')
    p.add_argument('--samples', type=int, default=100)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    if args.samples < 1:
        p.error('samples must be positive')
    robot = RobotKinematics(args.urdf)
    limits = None
    if args.model:
        import mujoco
        model = mujoco.MjModel.from_xml_path(str(args.model))
        ids = [model.joint(n).id for n in robot.joint_names]
        limits = model.jnt_range[ids].copy()
        limits[~model.jnt_limited[ids].astype(bool)] = [-np.inf, np.inf]
    report = benchmark(robot, args.samples, args.seed, limits)
    report.update(urdf=str(args.urdf), model=str(args.model) if args.model else None)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    for name, row in report['summary'].items():
        print(f"{name}: {row['passed']}/{row['cases']} converged; mean base path={row['mean_base_path_m']:.4f} m, mean arm travel={row['mean_arm_travel_rad']:.4f} rad")
    for name, row in report['allocation'].items():
        print(f"allocation/{name}: {row['status']}; base={row['base_path_m']:.4f} m, arm={row['arm_travel_rad']:.4f} rad")
    print(f"Identity regression: {report['identity_step_exact']}; allocation: {report['allocation_passed']}; overall: {'PASS' if report['passed'] else 'FAIL'}")
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

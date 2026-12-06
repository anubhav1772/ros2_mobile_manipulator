"""Deterministic local reachable-target, singularity and mobile-reach IK benchmark."""
import argparse
import json
from pathlib import Path
import numpy as np
from .forward_kinematics import RobotKinematics
from .inverse_kinematics import DampedIK
from .jacobian import arm_jacobian
from .pose_error import pose_error


def benchmark(robot, samples=100, seed=42, joint_limits=None):
    solver = DampedIK(robot, joint_limits=joint_limits)
    rng = np.random.default_rng(seed)
    lower, upper = solver.joint_limits.T
    lo, hi = np.maximum(lower + .1, -2.5), np.minimum(upper - .1, 2.5)
    if np.any(lo >= hi):
        raise ValueError('Insufficient interior joint range for benchmark')
    rows = []

    def run(name, q, base, target, mobile, expected=True):
        result = solver.solve(q, target, base, mobile)
        p = robot.forward(result.q, result.base_pose)
        error = target - p[:3, 3] if target.shape == (3,) else pose_error(p, target)
        pos, ori = float(np.linalg.norm(error[:3])), float(np.linalg.norm(error[3:]))
        within = bool(np.all(result.q_history >= lower - 1e-10) and np.all(result.q_history <= upper + 1e-10))
        finite = bool(np.isfinite(result.q_history).all() and np.isfinite(result.base_history).all() and np.isfinite([pos, ori]).all())
        fixed = mobile or np.array_equal(result.base_history, np.broadcast_to(base, result.base_history.shape))
        meets = pos <= solver.position_tolerance and ori <= solver.orientation_tolerance
        passed = finite and within and fixed and (result.converged == meets) and (result.converged == expected)
        rows.append(dict(case=name, converged=result.converged, expected_converged=expected, status=result.status, iterations=result.iterations, position_error_m=pos, orientation_error_rad=ori, bounds_ok=within, finite=finite, fixed_base_ok=bool(fixed), passed=bool(passed), q_start=q.tolist(), base_start=base.tolist(), target=target.tolist(), q_final=result.q.tolist(), base_final=result.base_pose.tolist()))
        return result

    for _ in range(samples):
        q = rng.uniform(lo, hi)
        base = rng.uniform([-1., -1., -np.pi], [1., 1., np.pi])
        goal_q = np.clip(q + rng.uniform(-.2, .2, 6), lower, upper)
        goal_base = base + rng.uniform([-.15, -.15, -.15], [.15, .15, .15])
        fixed_pose = robot.forward(goal_q, base)
        mobile_pose = robot.forward(goal_q, goal_base)
        for name, target, mobile in [('arm_position', fixed_pose[:3, 3], False), ('arm_pose', fixed_pose, False), ('whole_body_position', mobile_pose[:3, 3], True), ('whole_body_pose', mobile_pose, True)]:
            run(name, q, base, target, mobile)
    # Exact singular posture for UR5 at zero (or closest allowed configuration).
    q = np.clip(np.zeros(6), lower, upper)
    base = np.array([0., 0., 1.1])
    singular_values = np.linalg.svd(arm_jacobian(robot, q), compute_uv=False)
    target = robot.forward(q, base).copy()
    target[:3, 3] += [.02, -.015, .01]
    u = solver.differential_step(q, base, target, False)
    singular_step_ok = bool(np.isfinite(u).all() and np.max(np.abs(u)) <= solver.max_arm_speed + 1e-10)
    # Sum of fixed translation magnitudes is an upper bound on TCP reach.
    reach = sum(np.linalg.norm(j.origin[:3, 3]) for j in robot.chain)
    far = robot.forward(q, base).copy()
    far[0, 3] = base[0] + reach + .4
    run('unreachable_arm_position', q, base, far[:3, 3], False, expected=False)
    run('mobile_extended_reach', q, base, far[:3, 3], True)
    summary = {}
    for name in sorted({r['case'] for r in rows}):
        group = [r for r in rows if r['case'] == name]
        summary[name] = dict(cases=len(group), passed=sum(r['passed'] for r in group), convergence_rate=sum(r['converged'] for r in group) / len(group), max_position_error_m=max(r['position_error_m'] for r in group), max_orientation_error_rad=max(r['orientation_error_rad'] for r in group))
    # All runs must respect numerical/bounds invariants; local success target >=95%.
    invariants = all(r['finite'] and r['bounds_ok'] and r['fixed_base_ok'] for r in rows)
    passed = invariants and singular_step_ok and all(s['passed'] / s['cases'] >= .95 for s in summary.values())
    return dict(samples=samples, seed=seed, summary=summary, singular_values=singular_values.tolist(), singular_step_ok=singular_step_ok, position_tolerance_m=solver.position_tolerance, orientation_tolerance_rad=solver.orientation_tolerance, passed=bool(passed), cases=rows, note='Local FK-generated targets, not global IK or collision-free trajectories. Singular test verifies bounded finite command, not convergence.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--model', type=Path, help='Optional MJCF: intersect compiled arm limits with URDF limits')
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
    print(json.dumps({k: v for k, v in report.items() if k != 'cases'}, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

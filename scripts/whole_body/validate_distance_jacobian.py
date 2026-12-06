"""Compare witness gradients against native distance finite differences without stepping."""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np
from .distance_jacobian import DistanceJacobian, PlanarVelocityMap


def perturbations(model, data, B, eps):
    import mujoco
    states = []
    for i in range(B.shape[1]):
        pair = []
        for sign in (1., -1.):
            scratch = mujoco.MjData(model)
            scratch.qpos[:] = data.qpos
            mujoco.mj_integratePos(model, scratch.qpos, B[:, i].copy(), sign * eps)
            mujoco.mj_forward(model, scratch)
            pair.append(scratch)
        states.append(pair)
    return states


def difference(backend, states, a, b, d0, eps):
    """Return central and one-sided derivatives, or None at an invalid stencil."""
    values = []
    for plus, minus in states:
        rp, rm = backend.query(plus, a, b), backend.query(minus, a, b)
        if any(r.capped or r.witnesses is None for r in (rp, rm)):
            return None
        values.append((rp.distance, rm.distance))
    plus, minus = np.asarray(values).T
    return (plus - minus) / (2 * eps), (plus - d0) / eps, (d0 - minus) / eps


def compare_gradient(analytic, coarse, fine, atol, smooth_tol):
    """Never classify an analytic mismatch alone as nonsmooth."""
    if coarse is None or fine is None:
        return 'invalid_stencil', None
    dc, _, _ = coarse
    df, forward, backward = fine
    error = float(np.max(np.abs(analytic - df)))
    if np.max(np.abs(forward - backward)) > smooth_tol or np.max(np.abs(dc - df)) > smooth_tol:
        return 'unstable_fd', error
    return ('passed' if error <= atol else 'failed'), error


def validate_pose(backend, jacobian, data, pairs, eps, atol, smooth_tol):
    B = jacobian.velocity_map.matrix(data)
    coarse = perturbations(backend.model, data, B, eps)
    fine = perturbations(backend.model, data, B, eps / 10.)
    records = []
    for a, b in pairs:
        result = jacobian.query(data, a, b, B)
        row = dict(pair=[a, b], distance_m=result.distance, status=result.status)
        if result.gradient is not None:
            c = difference(backend, coarse, a, b, result.distance, eps)
            f = difference(backend, fine, a, b, result.distance, eps / 10.)
            status, error = compare_gradient(result.gradient, c, f, atol, smooth_tol)
            row.update(status=status, max_abs_error=error, analytic=result.gradient.tolist(), finite_difference=None if f is None else f[0].tolist())
            ids = [int(backend.model.geom_bodyid[backend.geometry_ids[g]]) for g in (a, b)]
            if all(ids):
                row['self_base_error'] = float(np.max(np.abs(result.gradient[:3])))
                if row['self_base_error'] > 1e-6:
                    row['status'] = 'failed_invariance'
        records.append(row)
    return records


def main():
    from .collision_audit import audit
    from .collision_distance import CollisionDistance
    from .collision_policy import CollisionPolicy
    from .forward_kinematics import RobotKinematics
    from ..mujoco_controller import home_position
    from ..record_mujoco_orbit import initialize_robot
    import mujoco
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf', 'physics', 'visual', 'policy', 'output'):
        p.add_argument('--' + name, type=Path, required=True)
    p.add_argument('--samples', type=int, default=100)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--cutoff', type=float, default=.1)
    p.add_argument('--eps', type=float, default=1e-5)
    p.add_argument('--atol', type=float, default=1e-4)
    p.add_argument('--smooth-tol', type=float, default=5e-4)
    p.add_argument('--min-passed', type=int, default=100)
    args = p.parse_args()
    if args.samples < 1 or args.min_passed < 1 or not all(np.isfinite(x) and x > 0 for x in (args.cutoff, args.eps, args.atol, args.smooth_tol)):
        p.error('Positive samples, minimum coverage and finite positive tolerances required')
    inventory = audit(args.urdf, args.physics, args.visual)
    if not inventory['inventory_passed']:
        raise ValueError('Collision inventory audit failed')
    robot = RobotKinematics(args.urdf)
    paths = (args.physics, args.visual)
    models = [mujoco.MjModel.from_xml_path(str(path.resolve())) for path in paths]
    maps = [PlanarVelocityMap(m) for m in models]
    lower, upper = robot.joint_limits.T.copy()
    for model in models:
        ids = [model.joint(n).id for n in robot.joint_names]
        lower = np.maximum(lower, model.jnt_range[ids, 0])
        upper = np.minimum(upper, model.jnt_range[ids, 1])
    home = home_position(models[0])[:6]
    if np.any(lower >= upper) or np.any(home < lower) or np.any(home > upper):
        raise ValueError('Incompatible arm limits or home')
    rng = np.random.default_rng(args.seed)
    poses = [(home, 0.)] + [(rng.uniform(lower, upper), rng.uniform(-np.pi, np.pi)) for _ in range(args.samples)]
    report = dict(seed=args.seed, eps=args.eps, atol=args.atol, smooth_tol=args.smooth_tol, mujoco_version=mujoco.__version__, models={}, planning_safety_validated=False)
    for key, path, model, mapping in zip(('physics', 'visual'), paths, models, maps):
        backend = CollisionDistance(model, path, inventory[key], args.cutoff)
        policy = CollisionPolicy.load(args.policy, backend.pairs)
        pairs = [d.pair for d in policy.clearance_pairs()]
        if args.cutoff <= max(d.margin_m for d in policy.clearance_pairs()):
            raise ValueError('Cutoff must exceed every protected margin')
        jacobian = DistanceJacobian(backend, mapping)
        data = mujoco.MjData(model)
        rows = []
        for i, (q, yaw) in enumerate(poses):
            mujoco.mj_resetData(model, data)
            initialize_robot(model, data)
            data.qpos[mapping.arm_qpos] = q
            ra = mapping.root_qpos
            data.qpos[ra + 3:ra + 7] = [np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)]
            mujoco.mj_forward(model, data)
            records = validate_pose(backend, jacobian, data, pairs, args.eps, args.atol, args.smooth_tol)
            rows.append(dict(index=i, arm_rad=q.tolist(), yaw_rad=float(yaw), pairs=records))
        counts = Counter(r['status'] for pose in rows for r in pose['pairs'])
        passed = counts['passed'] >= args.min_passed and not (counts['failed'] or counts['failed_invariance'])
        report['models'][key] = dict(path=str(path), counts=dict(counts), passed=passed, poses=rows)
        print(f'{key}: {dict(counts)}; smooth-gradient check: {"PASS" if passed else "FAIL"}', flush=True)
    report['passed'] = all(r['passed'] for r in report['models'].values())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

"""Characterize all audited clearances at home, across gripper travel and sampled arm poses."""
import argparse
import json
from pathlib import Path
import numpy as np
from .collision_audit import audit
from .collision_distance import CollisionDistance, clearance_margin
from .forward_kinematics import ARM_JOINTS, RobotKinematics


def make_cases(home, lower, upper, gripper_range, samples, gripper_samples, seed):
    rng = np.random.default_rng(seed)
    cases = [('home', 'home', home.copy())]
    for i, grip in enumerate(np.linspace(*gripper_range, gripper_samples)):
        q = home.copy()
        q[-1] = grip
        cases.append(('gripper', f'gripper_{i}', q))
    for i in range(samples):
        q = np.r_[rng.uniform(lower, upper), rng.uniform(*gripper_range)]
        cases.append(('random', f'random_{i}', q))
    return cases


def evaluate_model(model, path, inventory, cases, args):
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    backend = CollisionDistance(model, path, inventory, args.cutoff)
    data = mujoco.MjData(model)
    arm = [model.joint(name).id for name in ARM_JOINTS]
    grip = model.joint('robotiq_85_left_knuckle_joint').id
    # Current model has five linear joint equality constraints, each driven by the left knuckle.
    mimic = []
    for i in range(model.neq):
        if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT or int(model.eq_obj2id[i]) != grip:
            raise ValueError('Unexpected equality constraint; review gripper mapping')
        target = int(model.eq_obj1id[i])
        coeff = model.eq_data[i, :5].copy()
        if model.jnt_type[target] != mujoco.mjtJoint.mjJNT_HINGE or np.any(coeff[2:] != 0.):
            raise ValueError('Expected a linear hinge mimic constraint')
        mimic.append((int(model.jnt_qposadr[target]), coeff))
    if len(mimic) != 5:
        raise ValueError('Expected five gripper mimic constraints')
    # Equality joint polynomial is relative to qpos0. Current model has zero reference joint angles.
    if any(abs(model.qpos0[a]) > 1e-12 for a, _ in mimic) or abs(model.qpos0[model.jnt_qposadr[grip]]) > 1e-12:
        raise ValueError('Nonzero gripper equality reference requires explicit offset handling')
    qadr = model.jnt_qposadr[arm + [grip]]
    margins = [clearance_margin(p, args.self_margin, args.sensor_margin, args.environment_margin) for p in backend.pairs]
    values = np.empty((len(cases), len(backend.pairs)))
    capped = np.empty_like(values, dtype=bool)
    native_mismatches = []
    native_penetration_counts = {}
    witnesses = {}
    for k, (_, label, q) in enumerate(cases):
        mujoco.mj_resetData(model, data)
        initialize_robot(model, data)
        data.qpos[qadr] = q
        for a, coeff in mimic:
            data.qpos[a] = coeff[0] + coeff[1] * q[-1]
        data.qvel[:] = 0.
        mujoco.mj_forward(model, data)
        results = backend.evaluate(data)
        for j, result in enumerate(results):
            values[k, j], capped[k, j] = result.distance, result.capped
            # Preserve witnesses for the home pose; sweep minima can be reproduced from saved q.
            if k == 0 and result.witnesses is not None:
                witnesses[j] = result.witnesses
        # Contacts are observations, not the ground truth for filtered-out geometry pairs.
        native = {}
        for contact_index in range(data.ncon):
            c = data.contact[contact_index]
            ids = tuple(sorted((int(c.geom1), int(c.geom2))))
            if ids not in backend.pair_indices:
                raise ValueError(f'Native contact outside audited pairs: {ids}')
            j = backend.pair_indices[ids]
            native[j] = min(native.get(j, float('inf')), float(c.dist))
        for j, d in native.items():
            if d < -args.contact_tolerance:
                native_penetration_counts[j] = native_penetration_counts.get(j, 0) + 1
                if values[k, j] > args.contact_tolerance:
                    native_mismatches.append(dict(case=label, pair_index=j, kind='native_penetration_query_positive', native_distance_m=d, query_distance_m=float(values[k, j])))
        for j, p in enumerate(backend.pairs):
            if p['native_filter_eligible'] and values[k, j] < -args.contact_tolerance and native.get(j, float('inf')) >= -args.contact_tolerance:
                native_mismatches.append(dict(case=label, pair_index=j, kind='query_penetration_no_native_penetration', native_distance_m=native.get(j), query_distance_m=float(values[k, j])))
    records = []
    for j, p in enumerate(backend.pairs):
        margin = margins[j]
        item = dict(p, pair_index=j, margin_m=margin, native_penetration_poses=native_penetration_counts.get(j, 0))
        for group in ('home', 'gripper', 'random'):
            rows = [i for i, c in enumerate(cases) if c[0] == group]
            best = min(rows, key=lambda i: values[i, j])
            item[group] = dict(minimum_or_lower_bound_m=float(values[best, j]), minimum_capped=bool(capped[best, j]), case=cases[best][1], q_rad=cases[best][2].tolist(), capped_poses=int(capped[rows, j].sum()), penetration_poses=int(np.sum(values[rows, j] < -args.contact_tolerance)), below_margin_poses=None if margin is None else int(np.sum(values[rows, j] < margin)))
        item['home']['witnesses_world_m'] = witnesses.get(j)
        records.append(item)
    summary = {}
    for group in ('home', 'gripper', 'random'):
        rows = [i for i, c in enumerate(cases) if c[0] == group]
        checked = [j for j, m in enumerate(margins) if m is not None]
        violations = values[np.ix_(rows, checked)] < np.array([margins[j] for j in checked])
        penetrations = values[np.ix_(rows, checked)] < -args.contact_tolerance
        review = [j for j, p in enumerate(backend.pairs) if p['policy'].startswith('review_')]
        summary[group] = dict(poses=len(rows), checked_margin_violation_poses=int(violations.any(axis=1).sum()), checked_penetration_poses=int(penetrations.any(axis=1).sum()), review_pairs_with_penetration=sum(bool(np.any(values[rows, j] < -args.contact_tolerance)) for j in review), capped_queries=int(capped[rows].sum()))
    sensor_gaps = [r for r in records if r['policy'] == 'check_sensor_clearance' and not r['native_filter_eligible']]
    wrist_pairs = [r for r in records if 'wrist_camera' in r['categories'] and r['policy'] == 'check_sensor_clearance']
    checked_pairs = [r for r in records if r['margin_m'] is not None]
    review_pairs = [r for r in records if r['policy'].startswith('review_')]
    # Sort by measured distance, not by how often the filter suppresses contacts.
    def closest(items, group):
        return sorted(items, key=lambda r: r[group]['minimum_or_lower_bound_m'])[:10]
    report = dict(model=str(path), compiled_geometry_count=len(backend.geometry_ids), pair_count=len(records), summaries=summary, native_disagreement_count=len(native_mismatches), native_disagreements=native_mismatches, sensor_filter_gap_count=len(sensor_gaps), closest_filtered_sensor_pairs={g: closest(sensor_gaps, g) for g in summary}, closest_wrist_camera_pairs={g: closest(wrist_pairs, g) for g in summary}, closest_checked_pairs={g: closest(checked_pairs, g) for g in summary}, closest_review_pairs={g: closest(review_pairs, g) for g in summary}, pairs=records)
    return report, values, capped


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('urdf', 'physics', 'visual', 'output'):
        p.add_argument(f'--{key}', type=Path, required=True)
    p.add_argument('--samples', type=int, default=100)
    p.add_argument('--gripper-samples', type=int, default=201)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--cutoff', type=float, default=.1)
    p.add_argument('--self-margin', type=float, default=.01)
    p.add_argument('--sensor-margin', type=float, default=.02)
    p.add_argument('--environment-margin', type=float, default=.03)
    p.add_argument('--contact-tolerance', type=float, default=1e-5)
    p.add_argument('--compare-tolerance', type=float, default=1e-5)
    args = p.parse_args()
    margins = np.array([args.self_margin, args.sensor_margin, args.environment_margin])
    if args.samples < 1 or args.gripper_samples < 2 or not np.isfinite(margins).all() or not np.isfinite(args.cutoff) or np.any(margins < 0) or args.cutoff <= max(margins) or not all(np.isfinite(x) and x > 0 for x in (args.contact_tolerance, args.compare_tolerance)):
        p.error('Positive finite tolerances; samples >= 1, gripper samples >= 2, and cutoff > all nonnegative margins required')
    import mujoco
    from ..mujoco_controller import home_position
    inventory = audit(args.urdf, args.physics, args.visual)
    if not inventory['inventory_passed']:
        raise ValueError('Collision inventory audit failed; resolve before distance checks')
    models = [mujoco.MjModel.from_xml_path(str(path.resolve())) for path in (args.physics, args.visual)]
    robot = RobotKinematics(args.urdf)
    lower, upper = robot.joint_limits.T.copy()
    grip_range = np.array([0., .8])
    home = home_position(models[0])
    for model in models:
        ids = [model.joint(n).id for n in ARM_JOINTS]
        lower = np.maximum(lower, model.jnt_range[ids, 0])
        upper = np.minimum(upper, model.jnt_range[ids, 1])
        grip = model.joint('robotiq_85_left_knuckle_joint').id
        grip_range = np.array([max(grip_range[0], model.jnt_range[grip, 0]), min(grip_range[1], model.jnt_range[grip, 1])])
        if not np.allclose(home, home_position(model), atol=1e-12, rtol=0):
            raise ValueError('Runtime home differs between models')
    if np.any(lower >= upper) or grip_range[0] >= grip_range[1] or np.any(home[:6] < lower) or np.any(home[:6] > upper) or not grip_range[0] <= home[-1] <= grip_range[1]:
        raise ValueError('Incompatible joint limits or home')
    cases = make_cases(home, lower, upper, grip_range, args.samples, args.gripper_samples, args.seed)
    reports, values, caps = [], [], []
    for key, model in zip(('physics', 'visual'), models):
        path = getattr(args, key)
        r, v, c = evaluate_model(model, path, inventory[key], cases, args)
        reports.append(r); values.append(v); caps.append(c)
        print(f"{key}: {r['compiled_geometry_count']} geoms, {r['pair_count']} pairs, {r['sensor_filter_gap_count']} filtered sensor pairs", flush=True)
        for group, info in r['summaries'].items():
            print(f"  {group}: {info}", flush=True)
        for group in ('home', 'gripper', 'random'):
            nearest = r['closest_wrist_camera_pairs'][group][0]
            d = nearest[group]
            print(f"  Wrist {group}: {nearest['geom_a']} <-> {nearest['geom_b']}: {'>=' if d['minimum_capped'] else ''}{d['minimum_or_lower_bound_m']*1000:.3f} mm", flush=True)
        for group in ('home', 'gripper'):
            print(f'  Closest checked pairs ({group}):', flush=True)
            for pair in r['closest_checked_pairs'][group][:5]:
                d = pair[group]
                print(f"    {pair['geom_a']} <-> {pair['geom_b']}: {'>=' if d['minimum_capped'] else ''}{d['minimum_or_lower_bound_m']*1000:.3f} mm (margin {pair['margin_m']*1000:.1f} mm)", flush=True)
        print(f"  Native contact disagreements: {r['native_disagreement_count']}", flush=True)
    # Compare lower-bounded/capped arrays as well as cap classification separately.
    mismatch = int(np.count_nonzero(caps[0] != caps[1]))
    diff = np.abs(values[0] - values[1])
    max_error = float(diff.max())
    # Tiny rounding at cutoff is acceptable only within the comparison tolerance.
    significant_cap_mismatch = int(np.count_nonzero((caps[0] != caps[1]) & (diff > args.compare_tolerance)))
    consistent = max_error <= args.compare_tolerance and significant_cap_mismatch == 0
    native_agreement = all(r['native_disagreement_count'] == 0 for r in reports)
    report = dict(mujoco_version=mujoco.__version__, urdf=str(args.urdf), seed=args.seed, home_rad=home.tolist(), gripper_range_rad=grip_range.tolist(), cutoff_m=args.cutoff, margins_m=dict(self_collision=args.self_margin, sensor=args.sensor_margin, environment=args.environment_margin), contact_tolerance_m=args.contact_tolerance, comparison_tolerance_m=args.compare_tolerance, physics=reports[0], visual=reports[1], comparison=dict(max_capped_distance_difference_m=max_error, cap_classification_mismatches=mismatch, significant_cap_mismatches=significant_cap_mismatch, consistent=consistent), query_validation_passed=consistent and native_agreement, native_sign_agreement=native_agreement, planning_safety_validated=False, note='Kinematic characterization only; review pairs remain unresolved, capped values are lower bounds, and random pose collisions are expected. Base, wheels and rocker held at runtime initialization. No trajectories or dynamics tested.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(f'Model consistency: {"PASS" if consistent else "FAIL"}; max difference={max_error:.3g} m; planning safety NOT validated')
    print(f'Native contact sign agreement: {"PASS" if native_agreement else "REVIEW"}')
    print(f'Report: {args.output}')
    return 0 if consistent and native_agreement else 1


if __name__ == '__main__':
    raise SystemExit(main())

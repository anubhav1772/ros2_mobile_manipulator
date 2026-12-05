"""Targeted wrist clearance characterization and unresolved collision-pair review."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from .collision_audit import audit
from .collision_distance import CollisionDistance
from .forward_kinematics import ARM_JOINTS, RobotKinematics

TARGET = frozenset(('ur_arm_wrist_2_link:0', 'wrist_d435i_mount_link:0'))


def sweep_axes(home, lower, upper, n5, n6, grid):
    # The full individual joint range; one unique physical revolution for the 2D grid.
    if min(n5, n6, grid) < 3 or any(n % 2 == 0 for n in (n5, n6, grid)):
        raise ValueError('Use odd sample counts >= 3')
    if np.any(lower >= upper) or np.any(home[:6] < lower) or np.any(home[:6] > upper):
        raise ValueError('Invalid joint ranges or home')
    a5, a6 = np.linspace(lower[4], upper[4], n5), np.linspace(lower[5], upper[5], n6)
    g5 = np.linspace(max(lower[4], home[4]-np.pi), min(upper[4], home[4]+np.pi), grid)
    g6 = np.linspace(max(lower[5], home[5]-np.pi), min(upper[5], home[5]+np.pi), grid)
    return {'q6': np.column_stack((np.full(n6, home[4]), a6)), 'q5': np.column_stack((a5, np.full(n5, home[5]))), 'grid': np.stack(np.meshgrid(g5, g6, indexing='ij'), axis=-1).reshape(-1, 2)}


def sampled_intervals(x, mask):
    """Contiguous passing samples, NOT guaranteed safe continuous intervals."""
    ids = np.flatnonzero(mask)
    if not len(ids):
        return []
    groups = np.split(ids, np.flatnonzero(np.diff(ids) != 1) + 1)
    return [[float(x[g[0]]), float(x[g[-1]])] for g in groups]


def summarize(angles, values, capped, margin, tolerance):
    i, j = int(np.argmin(values)), int(np.argmax(values))
    return dict(minimum_or_lower_bound_m=float(values[i]), minimum_capped=bool(capped[i]), minimum_q5_q6_rad=angles[i].tolist(), maximum_or_lower_bound_m=float(values[j]), maximum_capped=bool(capped[j]), maximum_q5_q6_rad=angles[j].tolist(), penetration_samples=int(np.sum(values < -tolerance)), below_margin_samples=int(np.sum(values < margin)), samples=len(values))


def review_rows(report):
    result = []
    for p in report['physics']['pairs']:
        if not p['policy'].startswith('review_'):
            continue
        row = {k: p[k] for k in ('geom_a', 'geom_b', 'body_a', 'body_b', 'policy', 'native_filter_eligible')}
        row['categories'] = ';'.join(p['categories'])
        row['native_filter_reasons'] = ';'.join(p['native_filter_reasons'])
        for g in ('home', 'gripper', 'random'):
            r = p[g]
            row[g+'_min_mm'] = 1000*r['minimum_or_lower_bound_m']
            row[g+'_capped'] = r['minimum_capped']
            row[g+'_penetration_poses'] = r['penetration_poses']
            row[g+'_minimum_q_rad'] = json.dumps(r['q_rad'])
        row['decision'] = 'UNRESOLVED'
        row['justification'] = ''
        result.append(row)
    return sorted(result, key=lambda r: (r['home_min_mm'], r['geom_a'], r['geom_b']))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf', 'physics', 'visual', 'previous', 'output'):
        p.add_argument('--'+name, required=True, type=Path)
    p.add_argument('--q5-samples', type=int, default=361)
    p.add_argument('--q6-samples', type=int, default=721)
    p.add_argument('--grid', type=int, default=91)
    args = p.parse_args()
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    from ..mujoco_controller import home_position

    previous = json.loads(args.previous.read_text())
    if not previous['query_validation_passed']:
        raise ValueError('Previous distance validation did not pass')
    inv = audit(args.urdf, args.physics, args.visual)
    if not inv['inventory_passed']:
        raise ValueError('Collision inventory audit failed')
    model = mujoco.MjModel.from_xml_path(str(args.physics.resolve()))
    backend = CollisionDistance(model, args.physics, inv['physics'], previous['cutoff_m'])
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    home = home_position(model)
    if not np.allclose(home, previous['home_rad'], atol=1e-10, rtol=0):
        raise ValueError('Home pose differs from prior characterization')
    ids = [model.joint(n).id for n in ARM_JOINTS]
    qadr = model.jnt_qposadr[ids]
    lo, hi = RobotKinematics(args.urdf).joint_limits.T
    lo = np.maximum(lo, model.jnt_range[ids, 0]); hi = np.minimum(hi, model.jnt_range[ids, 1])
    axes = sweep_axes(home, lo, hi, args.q5_samples, args.q6_samples, args.grid)
    key = lambda pair: frozenset((pair['geom_a'], pair['geom_b']))
    old = {key(r): r for r in previous['physics']['pairs']}
    if set(old) != {key(r) for r in backend.pairs}:
        raise ValueError('Prior report and current geometry pairs differ')
    selected = [r for r in backend.pairs if r['policy'] == 'check_sensor_clearance' and 'wrist_camera' in r['categories']]
    target = next(i for i, r in enumerate(selected) if key(r) == TARGET)
    margins = np.array([old[key(r)]['margin_m'] for r in selected])
    tol = previous['contact_tolerance_m']
    # Hold the whole initialized configuration fixed except q5/q6; no dynamics steps.
    data.qpos[qadr] = home[:6]
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)
    home_results = [backend.query(data, r['geom_a'], r['geom_b']) for r in selected]
    for r, d in zip(selected, home_results):
        prior = old[key(r)]['home']
        if abs(d.distance - prior['minimum_or_lower_bound_m']) > previous['comparison_tolerance_m'] or d.capped != prior['minimum_capped']:
            raise ValueError(f'Prior home distance differs for {r["geom_a"]} / {r["geom_b"]}')
    arrays, summaries = {}, {}
    for group, angles in axes.items():
        values = np.empty((len(angles), len(selected)))
        capped = np.empty_like(values, dtype=bool)
        for i, (q5, q6) in enumerate(angles):
            data.qpos[qadr[4:]] = [q5, q6]
            mujoco.mj_forward(model, data)
            for j, r in enumerate(selected):
                d = backend.query(data, r['geom_a'], r['geom_b'])
                values[i, j], capped[i, j] = d.distance, d.capped
        records = [dict(r, margin_m=float(margins[j]), **summarize(angles, values[:, j], capped[:, j], margins[j], tol)) for j, r in enumerate(selected)]
        primary = records[target]
        safe_target = values[:, target] >= margins[target]
        all_clear = (values >= margins).all(axis=1)
        summaries[group] = dict(poses=len(angles), target=primary, all_checked_wrist_margin_pass_samples=int(all_clear.sum()), checked_wrist_penetration_samples=int((values < -tol).any(axis=1).sum()), pairs=records)
        if group == 'q6':
            summaries[group]['target_sampled_margin_intervals_rad'] = sampled_intervals(angles[:, 1], safe_target)
            summaries[group]['target_sampled_nonpenetration_intervals_rad'] = sampled_intervals(angles[:, 1], values[:, target] >= 0)
        arrays.update({group+'_angles_rad':angles, group+'_distance_m':values, group+'_capped':capped})
        print(f"{group}: {len(angles)} poses | bracket/wrist2 min={primary['minimum_or_lower_bound_m']*1000:.3f} mm, max={'at least ' if primary['maximum_capped'] else ''}{primary['maximum_or_lower_bound_m']*1000:.3f} mm | target penetration={primary['penetration_samples']} | all wrist margins met={int(all_clear.sum())}", flush=True)
    rows = review_rows(previous)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    csv_path = args.output.with_suffix('.review.csv')
    with csv_path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    npz_path = args.output.with_suffix('.npz')
    np.savez_compressed(npz_path, pair_keys=np.array([[r['geom_a'],r['geom_b']] for r in selected]), **arrays)
    home_penetrating = [r for r in rows if r['home_penetration_poses']]
    for row in home_penetrating:
        print(f"REVIEW {row['geom_a']} <-> {row['geom_b']}: {row['home_min_mm']:.3f} mm ({row['policy']})")
    report = dict(model=str(args.physics), previous=str(args.previous), home_rad=home.tolist(), cutoff_m=previous['cutoff_m'], wrist_pair_count=len(selected), sweeps=summaries, review_count=len(rows), home_penetrating_review_count=len(home_penetrating), home_penetrating_review_pairs=home_penetrating, review_csv=str(csv_path), sweep_npz=str(npz_path), planning_safety_validated=False, note='Only wrist sensor check pairs, home gripper and remaining joints fixed; sampled clearances, not continuous safe ranges. No ACM exemptions approved. Physics-only sweep after prior cross-model comparison.')
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(f'Review pairs: {len(rows)}, penetrating at home: {len(home_penetrating)}; all unresolved.\nReport: {args.output}')


if __name__ == '__main__':
    main()

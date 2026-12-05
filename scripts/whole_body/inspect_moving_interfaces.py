"""Inspect worst sampled interface poses, then explicitly approve reviewed planning exemptions.
No physics stepping, asset edits or contact-filter changes.
"""
import argparse
import hashlib
import json
from pathlib import Path


def load_inputs(policy_path, review_path, prior_path, paths):
    config = json.loads(policy_path.read_text())
    review = json.loads(review_path.read_text())
    prior = json.loads(prior_path.read_text())
    for key, path in paths.items():
        if hashlib.sha256(path.read_bytes()).hexdigest() != prior['inputs'][key]['sha256']:
            raise ValueError(f'{key}: model differs from original reviewed inventory')
    pending = {tuple(sorted(r['pair'])): r for r in config['review_decisions'] if r['status'] == 'proposed'}
    if any(r['decision'] != 'mechanical_overlap' for r in pending.values()) or len(pending) != 15:
        raise ValueError('Expected the 15 proposed V2 mechanical interfaces')
    if review['unresolved_count'] != len(pending) or review['clearance_sweep_violations'] != 0:
        raise ValueError('Review has unresolved coverage mismatch or clearance violations')
    rows = {}
    for sweep in review['sweeps']:
        for row in sweep['pairs']:
            key = tuple(sorted(row['pair']))
            if key in pending:
                if key in rows or row['category'] != 'unresolved' or row['minimum_capped'] or row['maximum_capped'] or row['penetrating_samples'] != row['samples']:
                    raise ValueError(f'Unexpected sampled interface result: {key}')
                rows[key] = row
    if rows.keys() != pending.keys():
        raise ValueError('Missing pending interface sweep results')
    return config, pending, rows


def inspect(paths, rows, prior):
    import time
    import numpy as np
    import mujoco
    import mujoco.viewer
    from .collision_audit import audit
    from .collision_distance import CollisionDistance
    inventory = audit(**paths)
    if not inventory['inventory_passed']:
        raise ValueError('Inventory audit failed')
    model = mujoco.MjModel.from_xml_path(str(paths['visual'].resolve()))
    data = mujoco.MjData(model)
    backend = CollisionDistance(model, paths['visual'], inventory['visual'], .1)
    original_groups = model.geom_group.copy()
    original_rgba = model.geom_rgba.copy()
    if np.any(original_groups == 3):
        raise ValueError('Geometry group 3 already in use')
    pairs = sorted(rows)
    state = {'index': 0, 'changed': True}

    def key_callback(key):
        if key in (ord('N'), ord('n'), 262):
            state['index'] = (state['index'] + 1) % len(pairs); state['changed'] = True
        elif key in (ord('B'), ord('b'), 263):
            state['index'] = (state['index'] - 1) % len(pairs); state['changed'] = True

    def apply(viewer):
        key = pairs[state['index']]; row = rows[key]
        pose = np.asarray(row['minimum_qpos'], dtype=float)
        if pose.shape != (model.nq,) or not np.isfinite(pose).all():
            raise ValueError(f'Invalid stored pose: {key}')
        model.geom_group[:] = original_groups; model.geom_rgba[:] = original_rgba
        data.qpos[:] = pose; data.qvel[:] = 0
        mujoco.mj_forward(model, data)
        measured = backend.query(data, *key).distance
        if abs(measured - row['minimum_or_lower_bound_m']) > 1e-6:
            raise ValueError(f'Visual model does not reproduce sampled minimum: {key}')
        ids = [backend.geometry_ids[k] for k in key]
        model.geom_group[ids] = 3
        model.geom_rgba[ids[0]] = [1., .3, .05, .45]
        model.geom_rgba[ids[1]] = [.05, .5, 1., .45]
        viewer.opt.geomgroup[0] = 0; viewer.opt.geomgroup[1] = 1; viewer.opt.geomgroup[3] = 1
        viewer.cam.lookat[:] = data.geom_xpos[ids].mean(axis=0)
        viewer.cam.distance = 1.3 if 'chassis_link:0' in key else .55
        print(f'[{state["index"]+1}/{len(pairs)}] {key[0]} (orange) <-> {key[1]} (blue): {measured*1000:.3f} mm', flush=True)
        state['changed'] = False

    print('N / Right: next pair; B / Left: previous. Group 1: actual visual meshes; group 3: selected collision proxies. Hide group 3 to inspect visuals alone. No simulation stepping.', flush=True)
    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        while viewer.is_running():
            if state['changed']:
                with viewer.lock():
                    apply(viewer)
            viewer.sync(); time.sleep(.03)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf', 'physics', 'visual', 'policy', 'review', 'previous'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--approve-reviewed', action='store_true', help='Manually approve each reviewed pair for simulation planning only')
    parser.add_argument('--reviewed-by', help='Operator identity for approval record')
    parser.add_argument('--output', type=Path, help='Fresh candidate config, required for approval mode')
    args = parser.parse_args()
    paths = {k: getattr(args, k) for k in ('urdf', 'physics', 'visual')}
    config, pending, rows = load_inputs(args.policy, args.review, args.previous, paths)
    if not args.approve_reviewed:
        inspect(paths, rows, args.previous)
        return
    if not args.reviewed_by or not args.reviewed_by.strip() or args.output is None or args.output.exists() or args.output.resolve() in {p.resolve() for p in (*paths.values(), args.policy, args.review, args.previous)}:
        parser.error('Approval requires reviewer identity and a fresh output path')
    for key in sorted(pending):
        row = rows[key]
        print(f'\n{key[0]} <-> {key[1]}: [{row["minimum_or_lower_bound_m"]*1000:.3f}, {row["maximum_or_lower_bound_m"]*1000:.3f}] mm')
        if input('After visual/mechanical review, approve planning exemption for V2 simulation only? [y/N] ').strip().lower() != 'y':
            continue
        rule = pending[key]
        rule['status'] = 'approved'; rule['reviewed_by'] = args.reviewed_by.strip()
        rule['reason'] += f' Operator-reviewed V2 simulation planning exemption; persistent sampled proxy overlap [{row["minimum_or_lower_bound_m"]*1000:.3f}, {row["maximum_or_lower_bound_m"]*1000:.3f}] mm over {row["samples"]} poses. Not a physical fit or continuous safety certification.'
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as f:
        json.dump(config, f, indent=2, allow_nan=False); f.write('\n')
    print(f'Candidate: {args.output}; remaining proposed: {sum(r["status"] == "proposed" for r in config["review_decisions"])}')


if __name__ == '__main__':
    main()

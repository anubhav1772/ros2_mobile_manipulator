"""Read-only, discrete wrist-camera mounting design search (no physics stepping)."""
import argparse
import copy
import hashlib
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .collision_audit import audit
from .collision_distance import CollisionDistance
from .forward_kinematics import ARM_JOINTS, origin_matrix

BRACKET = 'wrist_d435i_mount_link:0'
HOUSING = 'wrist_d435i_link:0'
WRIST2 = 'ur_arm_wrist_2_link:0'
WRIST3 = 'ur_arm_wrist_3_link:0'
TARGET = frozenset((BRACKET, WRIST2))
ATTACHMENT = frozenset((BRACKET, WRIST3))
ASSEMBLY = frozenset((BRACKET, HOUSING))


def key(pair):
    return frozenset((pair['geom_a'], pair['geom_b']))


def candidate_offsets(step_mm=10, radius_mm=30):
    if not isinstance(step_mm, int) or not isinstance(radius_mm, int) or step_mm <= 0 or radius_mm < step_mm:
        raise ValueError('Positive integer search step and radius >= step required')
    axis = np.arange(-(radius_mm // step_mm), radius_mm // step_mm + 1) * step_mm
    offsets = [np.array(x, dtype=float) / 1000 for x in itertools.product(axis, repeat=3) if np.linalg.norm(x) <= radius_mm + 1e-9]
    return sorted(offsets, key=lambda x: (float(x @ x), *x))


def candidate_config(config, delta):
    result = copy.deepcopy(config)
    mount = result['mounts']['wrist_d435i']
    delta = np.asarray(delta, dtype=float)
    xyz = np.asarray(mount['xyz'], dtype=float)
    if delta.shape != (3,) or xyz.shape != (3,) or not np.isfinite(delta).all() or not np.isfinite(xyz).all():
        raise ValueError('Expected finite XYZ vectors')
    mount['xyz'] = (xyz + delta).tolist()
    return result


def attachment_ok(distance, minimum_overlap=.002, maximum_overlap=.015):
    if not 0 < minimum_overlap <= maximum_overlap:
        raise ValueError('Invalid bracket seating proxy range')
    return bool(-maximum_overlap <= distance <= -minimum_overlap)


def grid_angles(lo, hi, home, n):
    if n < 3 or n % 2 != 1:
        raise ValueError('Use an odd grid size >= 3')
    axes = [np.linspace(max(lo[i], home[i]-np.pi), min(hi[i], home[i]+np.pi), n) for i in (4,5)]
    return np.stack(np.meshgrid(*axes, indexing='ij'), axis=-1).reshape(-1, 2)


def summarize_comparison(values, baseline, margins, tolerance):
    values, baseline, margins = map(np.asarray, (values, baseline, margins))
    if values.shape != baseline.shape or values.ndim != 2 or margins.shape != (values.shape[1],):
        raise ValueError('Incompatible comparison shapes')
    if not all(np.isfinite(v).all() for v in (values, baseline, margins)) or not np.isfinite(tolerance) or tolerance < 0:
        raise ValueError('Nonfinite comparison')
    # Count individual pair/pose events; no cancellation across different collision pairs.
    return dict(new_penetration_events=int(((baseline >= -tolerance) & (values < -tolerance)).sum()),
                new_margin_violation_events=int(((baseline >= margins) & (values < margins)).sum()),
                worsened_existing_penetration_events=int(((baseline < -tolerance) & (values < baseline-tolerance)).sum()),
                penetration_free_poses=int((values >= -tolerance).all(axis=1).sum()),
                margin_clear_poses=int((values >= margins).all(axis=1).sum()),
                minimum_m=float(values.min()))


def check_config(config, urdf, model, bracket_id):
    """Guard against a stale JSON, URDF or unexpected compiled bracket transform."""
    m = config['mounts']['wrist_d435i']
    root = ET.parse(urdf).getroot()
    joint = root.find("joint[@name='wrist_d435i_mount_joint']")
    if joint is None or joint.find('parent').get('link') != 'ur_arm_wrist_3_link' or joint.get('type') != 'fixed':
        raise ValueError('Expected wrist camera fixed to wrist_3_link')
    def pose(xyz, rpy):
        return origin_matrix(ET.Element('origin', xyz=' '.join(map(str, xyz)), rpy=' '.join(map(str, rpy))))
    T = pose(m['xyz'], m['rpy'])
    if not np.allclose(T, origin_matrix(joint.find('origin')), atol=1e-8, rtol=0):
        raise ValueError('Camera configuration and exported URDF do not match')
    length, width = float(m['bracket_length_m']), float(m['bracket_width_m'])
    if not np.isfinite([length,width]).all() or min(length,width) <= 0:
        raise ValueError('Invalid bracket dimensions')
    B = T @ pose(m.get('bracket_xyz', [0,0,-length/2]), m.get('bracket_rpy',[0,0,0]))
    if not np.allclose(model.geom_pos[bracket_id], B[:3,3], atol=3e-6, rtol=0) or not np.allclose(model.geom_size[bracket_id], [width/2,width/2,length/2], atol=1e-6, rtol=0):
        raise ValueError('Compiled bracket position/size differs from configuration')
    import mujoco
    R = np.empty(9)
    mujoco.mju_quat2Mat(R, model.geom_quat[bracket_id])
    if not np.allclose(R.reshape(3,3), B[:3,:3], atol=3e-6, rtol=0):
        raise ValueError('Compiled bracket orientation differs from configuration')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf','physics','visual','config','previous','output'):
        p.add_argument('--'+name, required=True, type=Path)
    p.add_argument('--step-mm', type=int, default=10)
    p.add_argument('--radius-mm', type=int, default=30)
    p.add_argument('--coarse-q6', type=int, default=73)
    p.add_argument('--fine-q6', type=int, default=721)
    p.add_argument('--grid', type=int, default=31)
    p.add_argument('--gripper-samples', type=int, default=201)
    p.add_argument('--shortlist', type=int, default=5)
    p.add_argument('--min-overlap-mm', type=float, default=2.)
    p.add_argument('--max-overlap-mm', type=float, default=15.)
    args = p.parse_args()
    if min(args.coarse_q6,args.fine_q6,args.grid) < 3 or any(n%2 != 1 for n in (args.coarse_q6,args.fine_q6,args.grid)) or min(args.gripper_samples,args.shortlist) < 1 or args.gripper_samples < 2 or not 0 < args.min_overlap_mm <= args.max_overlap_mm:
        p.error('Odd sweep/grid counts >= 3, gripper samples >= 2, positive shortlist and valid overlap range required')
    sources = {getattr(args,n).resolve() for n in ('urdf','physics','visual','config','previous')}
    if args.output.resolve() in sources or args.output.with_suffix('.candidate.json').resolve() in sources:
        p.error('Output and candidate must not overwrite input files')
    if args.output.with_suffix('.candidate.json').exists():
        p.error('Candidate output already exists; choose a new report name to avoid stale designs')
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    from ..mujoco_controller import home_position
    config = json.loads(args.config.read_text())
    previous = json.loads(args.previous.read_text())
    if not previous['query_validation_passed'] or not previous['comparison']['consistent']:
        raise ValueError('Previous distance validation must pass')
    inv = audit(args.urdf,args.physics,args.visual)
    if not inv['inventory_passed']:
        raise ValueError('Inventory audit failed')
    model = mujoco.MjModel.from_xml_path(str(args.physics.resolve()))
    backend = CollisionDistance(model,args.physics,inv['physics'],previous['cutoff_m'])
    data = mujoco.MjData(model)
    initialize_robot(model,data)
    home = home_position(model)
    if not np.allclose(home,previous['home_rad'],atol=1e-10,rtol=0):
        raise ValueError('Home configuration differs from previous report')
    arm = [model.joint(n).id for n in ARM_JOINTS]
    grip = model.joint('robotiq_85_left_knuckle_joint').id
    qadr = model.jnt_qposadr[arm+[grip]]
    lo,hi = model.jnt_range[arm].T.copy()
    # Synchronize equality-driven fingers, as in the validated clearance runner.
    mimic = []
    for i in range(model.neq):
        if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT or int(model.eq_obj2id[i]) != grip or np.any(model.eq_data[i,2:5] != 0):
            raise ValueError('Unexpected gripper equality')
        a = int(model.jnt_qposadr[int(model.eq_obj1id[i])])
        if abs(model.qpos0[a]) > 1e-12 or abs(model.qpos0[qadr[-1]]) > 1e-12:
            raise ValueError('Nonzero mimic reference not supported')
        mimic.append((a,model.eq_data[i,:2].copy()))
    if len(mimic) != 5:
        raise ValueError('Expected five mimic joints')
    old = {key(r):r for r in previous['physics']['pairs']}
    pairs = {key(r):r for r in backend.pairs}
    if set(old) != set(pairs):
        raise ValueError('Previous report geometry pairs differ')
    bracket,housing = (backend.geometry_ids[k] for k in (BRACKET,HOUSING))
    wrist_body = model.body('ur_arm_wrist_3_link').id
    if any(model.geom_bodyid[i] != wrist_body for i in (bracket,housing)):
        raise ValueError('Expected both camera collision shapes fused to wrist 3')
    check_config(config,args.urdf,model,bracket)
    indices = [bracket,housing]
    initial_pos = model.geom_pos[indices].copy()
    target,attachment = pairs[TARGET],pairs[ATTACHMENT]
    checked = [r for r in backend.pairs if 'wrist_camera' in r['categories'] and r['policy']=='check_sensor_clearance']
    other = [r for r in checked if key(r) != TARGET]
    # Same-body pairs are constant under arm rotation. Do not auto-exempt them.
    fixed = [r for r in backend.pairs if 'wrist_camera' in r['categories'] and r['policy']=='review_fixed_clearance' and key(r) not in (ATTACHMENT,ASSEMBLY)]
    margins = np.array([old[key(r)]['margin_m'] for r in other])
    target_margin = float(old[TARGET]['margin_m'])
    tolerance = float(previous['contact_tolerance_m'])
    compare_tol = float(previous['comparison_tolerance_m'])
    if not other or not fixed or target_margin <= 0 or backend.cutoff <= max(target_margin,*margins):
        raise ValueError('Invalid previous margins or wrist pair inventory')

    def apply(delta):
        model.geom_pos[indices] = initial_pos + delta

    def pose(q):
        data.qpos[qadr] = q
        for a,c in mimic:
            data.qpos[a] = c[0]+c[1]*q[-1]
        data.qvel[:] = 0.
        mujoco.mj_forward(model,data)

    def distance(r):
        return backend.query(data,r['geom_a'],r['geom_b']).distance

    def values(qs,rs):
        result = np.empty((len(qs),len(rs)))
        for i,q in enumerate(qs):
            pose(q)
            result[i] = [distance(r) for r in rs]
        return result

    def make_q6(n):
        qs = np.repeat(home[None,:],n,axis=0)
        qs[:,5] = np.linspace(lo[5],hi[5],n)
        return qs

    coarse,fine = make_q6(args.coarse_q6),make_q6(args.fine_q6)
    angles = grid_angles(lo,hi,home,args.grid)
    grid = np.repeat(home[None,:],len(angles),axis=0); grid[:,4:6] = angles
    gripper = np.repeat(home[None,:],args.gripper_samples,axis=0)
    gripper[:,-1] = np.linspace(*model.jnt_range[grip],args.gripper_samples)
    validation_poses = np.vstack((home[None,:],fine,grid,gripper))
    try:
        pose(home)
        for r in checked+fixed+[attachment,pairs[ASSEMBLY]]:
            prior = old[key(r)]['home']['minimum_or_lower_bound_m']
            if abs(distance(r)-prior)>compare_tol:
                raise ValueError(f'Stale model / prior report: {sorted(key(r))}')
        base_fixed = np.array([distance(r) for r in fixed])
        base_attachment = distance(attachment)
        base_assembly = distance(pairs[ASSEMBLY])
        baseline_target = values(fine,[target])[:,0]
        baseline_other = values(validation_poses,other)
        print(f'Baseline: bracket/wrist2 min={baseline_target.min()*1000:.3f} mm; seating={base_attachment*1000:.3f} mm',flush=True)
        offsets = candidate_offsets(args.step_mm,args.radius_mm)
        candidates = []
        for delta in offsets:
            apply(delta); pose(home)
            seat = distance(attachment)
            static = np.array([distance(r) for r in fixed])
            home_other = np.array([distance(r) for r in other])
            # Preserve at least existing fixed separation up to 20 mm; unresolved prior penetrations are flagged.
            fixed_ok = bool((static >= np.minimum(base_fixed,target_margin)-tolerance).all() and (static >= -tolerance).all())
            seat_ok = attachment_ok(seat,args.min_overlap_mm/1000,args.max_overlap_mm/1000)
            assembly_ok = abs(distance(pairs[ASSEMBLY])-base_assembly)<=compare_tol
            row = dict(delta_wrist_m=delta.tolist(),displacement_m=float(np.linalg.norm(delta)),attachment_distance_m=seat,attachment_proxy_passed=seat_ok,fixed_clearance_passed=fixed_ok,assembly_invariance_passed=assembly_ok,home_other_margin_passed=bool((home_other>=margins).all()),coarse_target_min_m=None)
            if seat_ok and fixed_ok and assembly_ok and row['home_other_margin_passed']:
                v = values(coarse,[target])[:,0]
                row['coarse_target_min_m'] = float(v.min())
            candidates.append(row)
        eligible = [r for r in candidates if r['coarse_target_min_m'] is not None]
        eligible.sort(key=lambda r:(r['coarse_target_min_m']<target_margin,-r['coarse_target_min_m'],r['displacement_m']))
        print(f'Screened {len(candidates)} offsets; {len(eligible)} passed seating/fixed/home checks; {sum(r["coarse_target_min_m"]>=target_margin for r in eligible)} passed coarse target margin',flush=True)
        finalists = []
        for row in eligible[:args.shortlist]:
            apply(np.array(row['delta_wrist_m']))
            v = values(validation_poses,[target]+other)
            comp = summarize_comparison(v[:,1:],baseline_other,margins,tolerance)
            minimum = float(v[:,0].min())
            passed = minimum>=target_margin and comp['new_penetration_events']==0 and comp['new_margin_violation_events']==0
            new_pen = (baseline_other >= -tolerance) & (v[:,1:] < -tolerance)
            new_margin = (baseline_other >= margins) & (v[:,1:] < margins)
            affected = [dict(pair=sorted(key(r)),minimum_m=float(v[:,j+1].min()),baseline_minimum_m=float(baseline_other[:,j].min()),new_penetration_events=int(new_pen[:,j].sum()),new_margin_violation_events=int(new_margin[:,j].sum())) for j,r in enumerate(other)]
            item = dict(row,verified_target_min_m=minimum,verified_target_max_m=float(v[:,0].max()),other_pairs_comparison=comp,other_pairs=affected,sampled_candidate_passed=bool(passed),worst_target_q_rad=validation_poses[np.argmin(v[:,0])].tolist())
            finalists.append(item)
            print(f"Offset {np.array(row['delta_wrist_m'])*1000} mm | target min={minimum*1000:.3f} mm | new penetration events={comp['new_penetration_events']} | new margin violations={comp['new_margin_violation_events']} | {'PASS' if passed else 'FAIL'}",flush=True)
        accepted = [r for r in finalists if r['sampled_candidate_passed']]
        best = min(accepted,key=lambda r:(r['displacement_m'],-r['verified_target_min_m'])) if accepted else None
        report = dict(source_sha256={str(x):hashlib.sha256(x.read_bytes()).hexdigest() for x in (args.config,args.urdf,args.physics,args.visual,args.previous)},target_margin_m=target_margin,baseline_target_min_m=float(baseline_target.min()),baseline_attachment_distance_m=base_attachment,baseline_fixed_pairs=[dict(geometry_pair=sorted(key(r)),distance_m=float(d)) for r,d in zip(fixed,base_fixed)],baseline_assembly_distance_m=base_assembly,screened_count=len(candidates),screening_pass_count=len(eligible),coarse_q6_samples=len(coarse),verification_poses=len(validation_poses),grid_size=args.grid,gripper_samples=len(gripper),candidates=candidates,finalists=finalists,selected=best,planning_safety_validated=False,note='Discrete rigid translation of camera and bracket; seating is a signed-overlap proxy only. No dynamics, structural integrity, CAD, FOV or continuous trajectory validation. Existing unsafe sampled poses may remain or worsen (reported); comparison excludes target pair. Capped distances are lower bounds. Source assets unchanged.')
        args.output.parent.mkdir(parents=True,exist_ok=True)
        if best is not None:
            candidate_path = args.output.with_suffix('.candidate.json')
            if candidate_path.resolve() in {args.config.resolve(),args.urdf.resolve(),args.physics.resolve(),args.visual.resolve(),args.previous.resolve()}:
                raise ValueError('Candidate must not overwrite source')
            candidate_path.write_text(json.dumps(candidate_config(config,best['delta_wrist_m']),indent=2,allow_nan=False)+'\n')
            report['candidate_config'] = str(candidate_path)
            print(f'Candidate configuration (NOT approved for deployment): {candidate_path}')
        else:
            print('No verified candidate; inspect finalists and consider a different bracket design. No candidate config written.')
        args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        print(f'Report: {args.output}')
    finally:
        model.geom_pos[indices] = initial_pos
        pose(home)


if __name__ == '__main__':
    main()

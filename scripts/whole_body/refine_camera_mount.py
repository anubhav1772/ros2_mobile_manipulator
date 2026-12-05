"""Focused, read-only wrist bracket refinement. No simulation stepping or asset changes."""
import argparse
import copy
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .collision_audit import audit
from .optimize_camera_mount import BRACKET, HOUSING, TARGET, ATTACHMENT, ASSEMBLY, key, check_config, attachment_ok
from .optimize_bracket_geometry import Evaluator, geometry_variant, poses_for, pose_matrix, matrix_to_rpy, pair_margins


def candidate(config, dy_mm, dz_mm, tilt_deg, width=.015):
    """Translate camera in wrist frame; rotate bracket around camera screw about wrist X."""
    result = copy.deepcopy(config)
    m = result['mounts']['wrist_d435i']
    L = float(m['bracket_length_m'])
    T = pose_matrix(m['xyz'], m['rpy'])
    B = T @ pose_matrix(m.get('bracket_xyz', [0, 0, -L/2]), m.get('bracket_rpy', [0, 0, 0]))
    angle = np.deg2rad(tilt_deg)
    c, s = np.cos(angle), np.sin(angle)
    A = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    tip = T[:3, 3] + np.array([0, dy_mm, dz_mm]) / 1000
    center = tip + A @ (B[:3, 3] - T[:3, 3])
    R = A @ B[:3, :3]
    Rc = T[:3, :3]
    mass = m['bracket_mass_kg'] * (width / m['bracket_width_m'])**2
    m.update(xyz=tip.tolist(), bracket_xyz=(Rc.T @ (center-tip)).tolist(), bracket_rpy=matrix_to_rpy(Rc.T @ R).tolist(), bracket_width_m=width, bracket_mass_kg=mass)
    return result, center, R


def events(values, baseline, margins, tol, mask):
    v, b = values[mask], baseline[mask]
    return dict(new_penetrations=int(((b >= -tol) & (v < -tol)).sum()), new_margin_violations=int(((b >= margins) & (v < margins)).sum()), clear_poses=int((v >= margins).all(axis=1).sum()), baseline_clear_poses=int((b >= margins).all(axis=1).sum()), penetration_free_poses=int((v >= -tol).all(axis=1).sum()), evaluated_poses=len(v))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf', 'physics', 'visual', 'config', 'previous', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--target-margin', type=float, default=.005)
    p.add_argument('--shortlist', type=int, default=10)
    a = p.parse_args()
    dest = a.output.with_suffix('.candidate.json')
    sources = {getattr(a,n).resolve() for n in ('urdf','physics','visual','config','previous')}
    if a.output.resolve() in sources or dest.resolve() in sources or a.output.exists() or dest.exists():
        p.error('Use a fresh output path; no input or previous result may be overwritten')
    if not np.isfinite(a.target_margin) or a.target_margin <= 0 or a.shortlist < 1:
        p.error('Positive finite target margin and shortlist required')
    import mujoco
    config, prev = [json.loads(getattr(a,n).read_text()) for n in ('config','previous')]
    inv = audit(a.urdf,a.physics,a.visual)
    if not inv['inventory_passed'] or not prev['query_validation_passed'] or not prev['comparison']['consistent']:
        raise ValueError('Require passed audit and previous distance validation')
    cutoff, tol, cmp = [prev[k] for k in ('cutoff_m','contact_tolerance_m','comparison_tolerance_m')]
    if a.target_margin >= cutoff:
        p.error('Target margin must be below distance cutoff')
    base = Evaluator(mujoco.MjModel.from_xml_path(str(a.physics.resolve())),a.physics,inv['physics'],cutoff)
    # Allow a width/mass-only edit of the JSON, but use the actual exported URDF as baseline.
    link = ET.parse(a.urdf).getroot().find("link[@name='wrist_d435i_mount_link']")
    dims = np.fromstring(link.find('collision/geometry/box').get('size'),sep=' ')
    if dims.shape != (3,) or not np.isclose(dims[0],dims[1]) or not np.isclose(dims[2],.04):
        raise ValueError('Expected original square 40 mm long bracket')
    original = copy.deepcopy(config)
    original['mounts']['wrist_d435i'].update(bracket_width_m=float(dims[0]), bracket_mass_kg=float(link.find('inertial/mass').get('value')))
    check_config(original,a.urdf,base.m,base.b)
    if not np.allclose(base.home,prev['home_rad'],atol=1e-10,rtol=0):
        raise ValueError('Stale home configuration')
    old = {key(r):r for r in prev['physics']['pairs']}
    if set(old) != set(base.pairs):
        raise ValueError('Stale pair inventory')
    keys = list(old)
    reference = np.array([old[k]['home']['minimum_or_lower_bound_m'] for k in keys])
    if np.max(np.abs(base.values([base.home],keys)[0]-reference)) > cmp:
        raise ValueError('Stale home distances')
    checked = [k for k,r in old.items() if r['margin_m'] is not None]
    cam = [k for k in checked if BRACKET in k or HOUSING in k]
    others = [k for k in checked if k not in cam]
    fixed = [k for k,r in old.items() if r['policy']=='review_fixed_clearance' and (BRACKET in k or HOUSING in k) and k not in (ATTACHMENT,ASSEMBLY)]
    if TARGET not in cam or not fixed:
        raise ValueError('Missing expected camera pairs')
    idx = cam.index(TARGET)
    margins = np.array([old[k]['margin_m'] for k in cam]); margins[idx] = a.target_margin
    other_margins = pair_margins(others,old,.020)
    q6, grid, grip = poses_for(base,721,61,201)
    coarse, cg, _ = poses_for(base,73,11,2)
    mask = (base.values(grid,others)>=other_margins).all(axis=1)
    cmask = (base.values(cg,others)>=other_margins).all(axis=1)
    qmask = (base.values(q6,others)>=other_margins).all(axis=1)
    if not mask.any() or not cmask.any() or not qmask.any():
        raise ValueError('Empty intrinsic workspace')
    base_grid, base_cg, base_q6 = [base.values(poses,cam) for poses in (grid,cg,q6)]
    print(f'Baseline target min: {base_q6[:,idx].min()*1000:.3f} mm; intrinsic grid {mask.sum()}/{len(grid)}',flush=True)
    m, variant = geometry_variant(a.physics,inv['physics'],.015,.040)
    ev = Evaluator(m,a.physics,variant,cutoff)
    rows=[]
    for dy,dz,tilt in itertools.product((0,-2.5,-5),(-5,-2.5,0,2.5,5),(-10,-5,0,5,10)):
        cand, center,R = candidate(original,dy,dz,tilt)
        ev.apply(original,cand,center,R)
        seat, assembly = ev.values([ev.home],[ATTACHMENT,ASSEMBLY])[0]
        f = ev.values([ev.home],fixed)[0]
        home = ev.values([ev.home],cam)[0]
        row = dict(dy_mm=dy,dz_mm=dz,tilt_deg=tilt,seat_m=float(seat),assembly_m=float(assembly),fixed_min_m=float(f.min()),home_target_m=float(home[idx]),config=cand['mounts']['wrist_d435i'])
        row['attachment_ok'] = bool(attachment_ok(seat) and -.010 <= assembly <= .0005)
        row['fixed_ok'] = bool((f>=.005).all())
        row['home_other_ok'] = bool((np.delete(home,idx)>=np.delete(margins,idx)).all())
        # Measure target even for rejected candidates to expose tradeoffs.
        row['coarse_target_min_m'] = float(ev.values(coarse,[TARGET]).min())
        if row['attachment_ok'] and row['fixed_ok'] and row['home_other_ok'] and row['coarse_target_min_m'] >= 0:
            row['coarse_workspace'] = events(ev.values(cg,cam),base_cg,margins,tol,cmask)
        rows.append(row)
    eligible = [r for r in rows if 'coarse_workspace' in r]
    eligible.sort(key=lambda r:(r['coarse_target_min_m']<a.target_margin,r['coarse_workspace']['new_penetrations'],r['coarse_workspace']['new_margin_violations'],-r['coarse_target_min_m']))
    print(f'75 designs; {len(eligible)} passed coarse nonpenetration, seating, fixed and home-other checks',flush=True)
    finalists=[]
    # If no full-rotation coarse design survives, still characterize the best
    # attached, fixed-clear, home-other-clear designs; never mark them accepted
    # unless all fine checks pass.
    fallback = sorted((r for r in rows if r['attachment_ok'] and r['fixed_ok'] and r['home_other_ok']), key=lambda r: -r['coarse_target_min_m'])
    for row in (eligible[:a.shortlist] if eligible else fallback[:3]):
        cand,center,R = candidate(original,row['dy_mm'],row['dz_mm'],row['tilt_deg'])
        ev.apply(original,cand,center,R)
        v6, vg, vgrip = [ev.values(poses,cam) for poses in (q6,grid,grip)]
        q6_stats=events(v6,base_q6,margins,tol,qmask)
        stats=events(vg,base_grid,margins,tol,mask)
        target=float(v6[:,idx].min())
        # No new crossings on intrinsic workspace; all margins met at home across gripper travel.
        passed=bool(target>=a.target_margin and (vgrip>=margins).all() and stats['new_penetrations']==0 and stats['new_margin_violations']==0 and q6_stats['new_penetrations']==0 and q6_stats['new_margin_violations']==0 and stats['clear_poses']>0)
        safe = qmask & (v6 >= margins).all(axis=1)
        middle = int(np.argmin(np.abs(q6[:,5]-ev.home[5])))
        interval = None
        if safe[middle] and abs(q6[middle,5]-ev.home[5])<1e-8:
            lo=hi=middle
            while lo>0 and safe[lo-1]: lo-=1
            while hi+1<len(safe) and safe[hi+1]: hi+=1
            interval=np.rad2deg(q6[[lo,hi],5]).tolist()
        r=dict(row,target_min_m=target,gripper_min_slack_m=float((vgrip-margins).min()),grid=stats,q6=q6_stats,home_connected_sampled_q6_interval_deg=interval,closest_grid_pairs=[dict(pair=sorted(k),minimum_m=float(vg[:,j].min())) for j,k in sorted(enumerate(cam),key=lambda x: vg[:,x[0]].min())[:5]],passed=passed)
        finalists.append(r)
        print(f"Y={row['dy_mm']:+.1f} Z={row['dz_mm']:+.1f} tilt={row['tilt_deg']:+.0f}: target {target*1000:.3f} mm; grid {stats['clear_poses']}/{stats['evaluated_poses']}; new penetrations {stats['new_penetrations']}; pass={passed}",flush=True)
    accepted=[r for r in finalists if r['passed']]
    selected=max(accepted,key=lambda r:(r['grid']['clear_poses'],r['target_min_m'])) if accepted else None
    report=dict(candidates=rows,finalists=finalists,selected=selected,target_margin_m=a.target_margin,baseline_target_min_m=float(base_q6[:,idx].min()),planning_safety_validated=False,note='Discrete geometry-only queries. Unresolved mechanical review pairs, simultaneous gripper/arm sweep, camera FOV and hardware attachment not validated. Full q6 target margin; other camera pairs may require configuration restrictions. No automatic acceptance of smaller margin.')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    if selected is not None:
        result=copy.deepcopy(original); result['mounts']['wrist_d435i']=selected['config']
        dest.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    a.output.write_text(json.dumps(report, indent=2, allow_nan=False, default=lambda x: x.item() if isinstance(x, np.generic) else x.tolist()) + '\n')
    best=max(rows,key=lambda r:r['coarse_target_min_m'])
    print(f"Best coarse target (including rejected): {best['coarse_target_min_m']*1000:.3f} mm; selected={selected is not None}\nReport: {a.output}")


if __name__=='__main__':
    main()

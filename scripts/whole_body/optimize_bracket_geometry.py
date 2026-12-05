"""Search independently oriented straight wrist brackets; kinematic queries only."""
import argparse
from collections import Counter
import copy
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .collision_audit import audit
from .collision_distance import CollisionDistance
from .forward_kinematics import ARM_JOINTS, origin_matrix
from .optimize_camera_mount import BRACKET, HOUSING, TARGET, ATTACHMENT, ASSEMBLY, key, check_config, attachment_ok, grid_angles


def rotation_from_z(axis):
    z = np.asarray(axis, dtype=float)
    if z.shape != (3,) or not np.isfinite(z).all() or np.linalg.norm(z) < 1e-12:
        raise ValueError('Expected a finite nonzero direction')
    z = z / np.linalg.norm(z)
    ref = np.eye(3)[np.argmin(np.abs(z))]
    x = ref - z * (ref @ z); x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z, x), z))


def matrix_to_rpy(R):
    pitch = np.arctan2(-R[2, 0], np.hypot(R[0, 0], R[1, 0]))
    if abs(np.cos(pitch)) > 1e-9:
        return np.array([np.arctan2(R[2, 1], R[2, 2]), pitch, np.arctan2(R[1, 0], R[0, 0])])
    return np.array([0., pitch, np.arctan2(-R[0, 1], R[1, 1])])


def pose_matrix(xyz, rpy):
    return origin_matrix(ET.Element('origin', xyz=' '.join(map(str, xyz)), rpy=' '.join(map(str, rpy))))


def design_config(config, anchor, direction, length, width):
    """Camera origin = bracket tip; retain its original orientation in wrist coordinates."""
    if not np.isfinite([length, width]).all() or min(length, width) <= 0:
        raise ValueError('Positive dimensions required')
    anchor = np.asarray(anchor, dtype=float)
    if anchor.shape != (3,) or not np.isfinite(anchor).all():
        raise ValueError('Invalid anchor')
    R = rotation_from_z(direction)
    tip = anchor + length * R[:, 2]
    center = (anchor + tip) / 2
    result = copy.deepcopy(config)
    m = result['mounts']['wrist_d435i']
    Rc = pose_matrix(m['xyz'], m['rpy'])[:3, :3]
    old_volume = m['bracket_width_m']**2 * m['bracket_length_m']
    m.update(xyz=tip.tolist(), bracket_xyz=(Rc.T @ (center-tip)).tolist(), bracket_rpy=matrix_to_rpy(Rc.T @ R).tolist(), bracket_width_m=float(width), bracket_length_m=float(length), bracket_mass_kg=float(m['bracket_mass_kg']*width**2*length/old_volume))
    return result, center, R


def directions():
    # Wrist-3 +Z is the flange/tool0 direction. Search outward (-Y) and distal (+Z).
    for elevation, azimuth in itertools.product((0, 20, 40, 60, 75), (-25, 0, 25)):
        e, a = np.deg2rad([elevation, azimuth])
        yield np.array([np.cos(e)*np.sin(a), -np.cos(e)*np.cos(a), np.sin(e)])


def geometry_variant(path, inventory, width, length):
    """Compile fresh size-specific model with absolute mesh paths; no asset writes."""
    import mujoco
    tree = ET.parse(path); root = tree.getroot()
    compiler = root.find('compiler')
    if root.findall('.//include') or (compiler is not None and any(k in compiler.attrib for k in ('meshdir','assetdir','texturedir'))):
        raise ValueError('Expected standalone generated MJCF with direct asset paths')
    for asset in root.findall('asset/*'):
        if 'file' in asset.attrib:
            asset.set('file', str((path.parent / asset.get('file')).resolve()))
    inv = copy.deepcopy(inventory)
    record = next(g for g in inv['geometries'] if g['id'] == BRACKET)
    body = root.find(".//body[@name='ur_arm_wrist_3_link']")
    def frame_geoms(node):
        for child in node:
            if child.tag == 'geom':
                yield child
            elif child.tag == 'frame':
                yield from frame_geoms(child)
    matches = [g for g in frame_geoms(body) if g.get('type') == 'box' and int(g.get('group','0')) == record['group'] and np.allclose(np.fromstring(g.get('size',''),sep=' '),record['shape'],atol=1e-9,rtol=0)]
    if len(matches) != 1:
        raise ValueError('Cannot uniquely locate wrist bracket in source XML')
    matches[0].set('name','candidate_wrist_bracket')
    size = [width/2,width/2,length/2]
    matches[0].set('size',' '.join(map(str,size)))
    record.update(name='candidate_wrist_bracket',shape=size)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    return model, inv


class Evaluator:
    def __init__(self, model, path, inventory, cutoff):
        import mujoco
        from ..record_mujoco_orbit import initialize_robot
        from ..mujoco_controller import home_position
        self.m, self.d = model, mujoco.MjData(model)
        self.backend = CollisionDistance(model,path,inventory,cutoff)
        initialize_robot(model,self.d)
        self.home = home_position(model)
        arm = [model.joint(n).id for n in ARM_JOINTS]
        grip = model.joint('robotiq_85_left_knuckle_joint').id
        self.lo,self.hi = model.jnt_range[arm].T.copy()
        self.grip = model.jnt_range[grip].copy()
        self.qadr = model.jnt_qposadr[arm+[grip]]
        self.mimic = []
        for i in range(model.neq):
            if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT or int(model.eq_obj2id[i]) != grip or np.any(model.eq_data[i,2:5] != 0):
                raise ValueError('Unexpected equality mapping')
            addr = int(model.jnt_qposadr[int(model.eq_obj1id[i])])
            if abs(model.qpos0[addr]) > 1e-12 or abs(model.qpos0[self.qadr[-1]]) > 1e-12:
                raise ValueError('Unexpected mimic reference')
            self.mimic.append((addr,model.eq_data[i,:2].copy()))
        if len(self.mimic) != 5:
            raise ValueError('Expected five mimic joints')
        self.b,self.h = [self.backend.geometry_ids[k] for k in (BRACKET,HOUSING)]
        self.housing_pos = model.geom_pos[self.h].copy()
        if any(model.geom_bodyid[i] != model.body('ur_arm_wrist_3_link').id for i in (self.b,self.h)):
            raise ValueError('Unexpected camera body mapping')
        self.pairs = {key(p):p for p in self.backend.pairs}

    def apply(self, config, candidate, center, R):
        import mujoco
        old,new = (np.asarray(c['mounts']['wrist_d435i']['xyz']) for c in (config,candidate))
        self.m.geom_sameframe[[self.b, self.h]] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE
        self.m.geom_pos[self.b] = center
        mujoco.mju_mat2Quat(self.m.geom_quat[self.b],np.ascontiguousarray(R).ravel())
        self.m.geom_pos[self.h] = self.housing_pos + new-old

    def values(self, poses, pairs):
        import mujoco
        values = np.empty((len(poses),len(pairs)))
        for i,q in enumerate(poses):
            self.d.qpos[self.qadr] = q
            for addr,c in self.mimic:
                self.d.qpos[addr] = c[0]+c[1]*q[-1]
            # Explicit distance queries do not use the contact broadphase.
            mujoco.mj_kinematics(self.m,self.d)
            values[i] = [self.backend.query(self.d,*sorted(p)).distance for p in pairs]
        return values


def poses_for(ev, n, grid, grip):
    q6 = np.repeat(ev.home[None,:],n,axis=0)
    q6[:,5] = np.linspace(ev.lo[5],ev.hi[5],n)
    a = grid_angles(ev.lo,ev.hi,ev.home,grid)
    qs = np.repeat(ev.home[None,:],len(a),axis=0); qs[:,4:6] = a
    gs = np.repeat(ev.home[None,:],grip,axis=0); gs[:,-1] = np.linspace(*ev.grip,grip)
    return q6, qs, gs


def compare_workspace(values, baseline, margins, intrinsic, tol):
    values,baseline,margins,intrinsic = map(np.asarray,(values,baseline,margins,intrinsic))
    if values.shape != baseline.shape or values.ndim != 2 or margins.shape != (values.shape[1],) or intrinsic.shape != (len(values),):
        raise ValueError('Invalid workspace arrays')
    if not np.isfinite(values).all() or not np.isfinite(baseline).all():
        raise ValueError('Nonfinite clearance')
    intrinsic = intrinsic.astype(bool)
    safe = (values >= margins).all(axis=1) & intrinsic
    old_safe = (baseline >= margins).all(axis=1) & intrinsic
    no_pen = (values >= -tol).all(axis=1) & intrinsic
    old_no_pen = (baseline >= -tol).all(axis=1) & intrinsic
    new_pen = (baseline >= -tol) & (values < -tol) & intrinsic[:,None]
    new_margin = (baseline >= margins) & (values < margins) & intrinsic[:,None]
    return dict(intrinsic_clear_poses=int(intrinsic.sum()),margin_clear_poses=int(safe.sum()),baseline_margin_clear_poses=int(old_safe.sum()),penetration_free_poses=int(no_pen.sum()),baseline_penetration_free_poses=int(old_no_pen.sum()),lost_margin_clear_poses=int((old_safe & ~safe).sum()),lost_penetration_free_poses=int((old_no_pen & ~no_pen).sum()),new_penetration_events=int(new_pen.sum()),new_margin_events=int(new_margin.sum()))


CHASSIS_FLOOR = frozenset(('chassis_link:0', 'world:floor'))


def pair_margins(pairs, old, chassis_floor_margin=None):
    """Only the chassis/floor pair can receive this explicit override."""
    if chassis_floor_margin is not None and (not np.isfinite(chassis_floor_margin) or chassis_floor_margin <= 0):
        raise ValueError('Chassis-floor margin must be positive and finite')
    return np.array([chassis_floor_margin if k == CHASSIS_FLOOR and chassis_floor_margin is not None else old[k]['margin_m'] for k in pairs], dtype=float)


def fixed_thresholds(baseline, target_margin, fixed_margin=None):
    """Default preserves old rule; explicit fixed margin replaces gap preservation."""
    if fixed_margin is not None:
        if not np.isfinite(fixed_margin) or fixed_margin <= 0:
            raise ValueError('Fixed-assembly margin must be positive and finite')
        return np.full_like(np.asarray(baseline, dtype=float), fixed_margin)
    return np.maximum(np.minimum(baseline, target_margin), 0.)


def blockers(pairs, values, thresholds, tolerance=0.):
    return [dict(pair=sorted(k), distance_m=float(d), required_m=float(t)) for k,d,t in zip(pairs,values,thresholds) if d < t-tolerance]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf','physics','visual','config','previous','output'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--shortlist',type=int,default=8)
    p.add_argument('--coarse-q6',type=int,default=73)
    p.add_argument('--fine-q6',type=int,default=721)
    p.add_argument('--coarse-grid',type=int,default=11)
    p.add_argument('--grid',type=int,default=61)
    p.add_argument('--gripper-samples',type=int,default=201)
    p.add_argument('--chassis-floor-margin', type=float, default=None, help='Pair-specific positive clearance in meters; default: original report margin')
    p.add_argument('--fixed-camera-margin', type=float, default=None, help='Positive minimum gap for non-interface fixed camera pairs, meters; default: preserve baseline up to target margin')
    a = p.parse_args()
    for margin in (a.chassis_floor_margin, a.fixed_camera_margin):
        if margin is not None and (not np.isfinite(margin) or margin <= 0):
            p.error('Explicit margins must be positive finite meters')
    if a.shortlist < 1 or a.gripper_samples < 2 or any(n<3 or n%2!=1 for n in (a.coarse_q6,a.fine_q6,a.coarse_grid,a.grid)):
        p.error('Positive shortlist, >=2 gripper samples, odd sweep/grid counts >=3')
    dest = a.output.with_suffix('.candidate.json')
    sources = {getattr(a,n).resolve() for n in ('urdf','physics','visual','config','previous')}
    if a.output.resolve() in sources or dest.resolve() in sources or dest.exists():
        p.error('Choose a fresh output; never overwrite source or candidate config')
    import mujoco
    config,previous = [json.loads(getattr(a,n).read_text()) for n in ('config','previous')]
    inv = audit(a.urdf,a.physics,a.visual)
    if not inv['inventory_passed'] or not previous['query_validation_passed'] or not previous['comparison']['consistent']:
        raise ValueError('Validated inventory and distance report required')
    cutoff,tol,cmp = (previous[k] for k in ('cutoff_m','contact_tolerance_m','comparison_tolerance_m'))
    ev = Evaluator(mujoco.MjModel.from_xml_path(str(a.physics.resolve())),a.physics,inv['physics'],cutoff)
    check_config(config,a.urdf,ev.m,ev.b)
    if not np.allclose(ev.home,previous['home_rad'],atol=1e-10,rtol=0):
        raise ValueError('Stale home')
    old = {key(r):r for r in previous['physics']['pairs']}
    if set(old)!=set(ev.pairs):
        raise ValueError('Stale pair inventory')
    checked = [k for k,r in old.items() if r['margin_m'] is not None]
    camera = [k for k in checked if BRACKET in k or HOUSING in k]
    other = [k for k in checked if k not in camera]
    static = [k for k,r in old.items() if r['policy']=='review_fixed_clearance' and (BRACKET in k or HOUSING in k) and k not in (ATTACHMENT,ASSEMBLY)]
    margins = np.array([old[k]['margin_m'] for k in camera])
    if CHASSIS_FLOOR not in other:
        raise ValueError('Expected checked chassis-floor pair')
    other_margins = pair_margins(other, old, a.chassis_floor_margin)
    if np.any(other_margins >= cutoff) or (a.fixed_camera_margin is not None and a.fixed_camera_margin >= cutoff):
        raise ValueError('Margins must be below the query cutoff')
    target_margin = old[TARGET]['margin_m']
    for k in checked+static+[ATTACHMENT,ASSEMBLY]:
        if abs(ev.values([ev.home],[k])[0,0]-old[k]['home']['minimum_or_lower_bound_m'])>cmp:
            raise ValueError(f'Stale home distance: {sorted(k)}')
    # Anchor is the wrist-side endpoint of the existing bracket (in wrist coordinates).
    m = config['mounts']['wrist_d435i']; L = m['bracket_length_m']
    T = pose_matrix(m['xyz'],m['rpy']) @ pose_matrix(m.get('bracket_xyz',[0,0,-L/2]),m.get('bracket_rpy',[0,0,0]))
    anchor0 = T[:3,3]-L/2*T[:3,2]
    # Candidate anchor positions explore the distal side and modest lateral changes.
    anchors = [anchor0+np.array([x,y,z])/1000 for x,y,z in itertools.product((-10,0,10),(0,), (0,10,20,30))]
    coarse, cg, _ = poses_for(ev,a.coarse_q6,a.coarse_grid,2)
    fine, fg, gs = poses_for(ev,a.fine_q6,a.grid,a.gripper_samples)
    intrinsic_c = (ev.values(cg,other)>=other_margins).all(axis=1)
    intrinsic_f = (ev.values(fg,other)>=other_margins).all(axis=1)
    base_c,base_f = ev.values(cg,camera),ev.values(fg,camera)
    base_static = ev.values([ev.home],static)[0]
    static_thresholds = fixed_thresholds(base_static, target_margin, a.fixed_camera_margin)
    base_assembly = ev.values([ev.home],[ASSEMBLY])[0,0]
    base_target = float(ev.values(fine,[TARGET]).min())
    print(f'Baseline target min {base_target*1000:.3f} mm; anchor {anchor0*1000} mm; assembly distance {base_assembly*1000:.3f} mm',flush=True)
    print(f'Intrinsically margin-clear grid poses: coarse={intrinsic_c.sum()}/{len(cg)}, fine={intrinsic_f.sum()}/{len(fg)}',flush=True)
    print(f'Chassis-floor margin: {other_margins[other.index(CHASSIS_FLOOR)]*1000:.3f} mm; fixed camera thresholds: {static_thresholds*1000} mm',flush=True)
    if not intrinsic_c.any() or not intrinsic_f.any():
        raise ValueError('Empty intrinsic workspace mask: diagnose non-camera margins before searching')
    rows=[]; models={}
    for width,length in itertools.product((.015,.020,.025),(.040,.060,.080)):
        mod,variant=geometry_variant(a.physics,inv['physics'],width,length)
        test=Evaluator(mod,a.physics,variant,cutoff)
        models[(width,length)]=test
        for anchor,direction in itertools.product(anchors,list(directions())):
            cand,center,R=design_config(config,anchor,direction,length,width)
            test.apply(config,cand,center,R)
            seat,assembly=test.values([ev.home],[ATTACHMENT,ASSEMBLY])[0]
            row=dict(width_m=width,length_m=length,anchor_wrist_m=anchor.tolist(),direction_wrist=direction.tolist(),seat_m=float(seat),assembly_m=float(assembly),config=cand['mounts']['wrist_d435i'])
            # Both ends must remain attached; this is a geometric proxy only.
            if not attachment_ok(seat) or not min(base_assembly-.010,-.010)<=assembly<=.0005:
                row['stage']='attachment_rejected'; rows.append(row); continue
            stat=test.values([ev.home],static)[0]
            row['blocking_pairs'] = blockers(static,stat,static_thresholds,tol)
            if row['blocking_pairs']:
                row['stage']='fixed_rejected'; rows.append(row); continue
            row['blocking_pairs'] = blockers(camera,test.values([ev.home],camera)[0],margins)
            if row['blocking_pairs']:
                row['stage']='home_rejected'; rows.append(row); continue
            row['coarse_target_min_m']=float(test.values(coarse,[TARGET]).min())
            if row['coarse_target_min_m'] < target_margin:
                row['stage']='target_rejected'; rows.append(row); continue
            row['stage']='screened'; row['coarse_workspace']=compare_workspace(test.values(cg,camera),base_c,margins,intrinsic_c,tol)
            rows.append(row)
        print(f'Bracket {width*1000:.0f} x {length*1000:.0f} mm: screened {sum(r["stage"]=="screened" for r in rows)} viable so far',flush=True)
    eligible=[r for r in rows if r['stage']=='screened']
    eligible.sort(key=lambda r:(r['coarse_workspace']['lost_penetration_free_poses'],r['coarse_workspace']['new_penetration_events'],-r['coarse_workspace']['margin_clear_poses'],-r['coarse_target_min_m'],r['length_m']))
    finalists=[]
    for r in eligible[:a.shortlist]:
        width,length=r['width_m'],r['length_m']; test=models[(width,length)]
        cand,center,R=design_config(config,r['anchor_wrist_m'],r['direction_wrist'],length,width)
        test.apply(config,cand,center,R)
        target=float(test.values(fine,[TARGET]).min()); grip=test.values(gs,camera); q6=test.values(fine,camera)
        v=test.values(fg,camera); comp=compare_workspace(v,base_f,margins,intrinsic_f,tol)
        # Require no new penetrations or margin crossings in checked, intrinsically clear grid states.
        # Also require the complete home-arm gripper sweep and wrist-3 sweep to meet every camera margin.
        passed=bool(target>=target_margin and (grip>=margins).all() and (q6>=margins).all() and comp['intrinsic_clear_poses']>0 and comp['margin_clear_poses']>0 and comp['new_penetration_events']==0 and comp['new_margin_events']==0)
        out=dict(r,verified_target_min_m=target,gripper_min_margin_slack_m=float((grip-margins).min()),q6_min_margin_slack_m=float((q6-margins).min()),workspace=comp,sampled_candidate_passed=passed,closest_grid_pairs=[dict(pair=sorted(k),minimum_m=float(v[:,j].min()),baseline_minimum_m=float(base_f[:,j].min())) for j,k in enumerate(camera)])
        finalists.append(out)
        print(f'Finalist {width*1000:.0f} x {length*1000:.0f} mm: target={target*1000:.3f} mm; clear grid={comp["margin_clear_poses"]}; new penetrations={comp["new_penetration_events"]}; pass={passed}',flush=True)
    accepted=[r for r in finalists if r['sampled_candidate_passed']]
    selected=max(accepted,key=lambda r:(r['workspace']['margin_clear_poses'],r['verified_target_min_m'],-r['length_m'])) if accepted else None
    rejection_pairs = {stage: Counter(' <-> '.join(b['pair']) for r in rows if r['stage']==stage for b in r.get('blocking_pairs', [])) for stage in ('fixed_rejected','home_rejected')}
    target_screened=[r for r in rows if 'coarse_target_min_m' in r]
    best_target=max(target_screened,key=lambda r:r['coarse_target_min_m']) if target_screened else None
    report=dict(best_preliminary_target=best_target,baseline_target_min_m=base_target,baseline_anchor_wrist_m=anchor0.tolist(),target_margin_m=target_margin,candidate_count=len(rows),stage_counts=dict(Counter(r['stage'] for r in rows)),coarse_intrinsic_clear_poses=int(intrinsic_c.sum()),fine_intrinsic_clear_poses=int(intrinsic_f.sum()),screening_pass_count=len(eligible),finalists=finalists,candidates=rows,selected=selected,planning_safety_validated=False,note='Straight box bracket discrete search. Attachment overlap only a proxy. Unresolved review pairs not used for intrinsic grid mask; no continuous, dynamics, hardware, visual/FOV or regenerated model validation. Camera orientation unchanged. Inertia unchanged in query-only models; candidate JSON scales mass at constant assumed density.')
    report['clearance_policy'] = dict(chassis_floor_margin_m=float(other_margins[other.index(CHASSIS_FLOOR)]), fixed_camera_margin_override_m=a.fixed_camera_margin, fixed_camera_thresholds=[dict(pair=sorted(k),margin_m=float(t)) for k,t in zip(static,static_thresholds)], moving_camera_margin_unchanged=True)
    report['rejection_pair_counts'] = {stage:dict(counts) for stage,counts in rejection_pairs.items()}
    for stage,counts in rejection_pairs.items():
        print(f'{stage} blockers: {counts.most_common(5)}')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    if selected is not None:
        result=copy.deepcopy(config); result['mounts']['wrist_d435i']=selected['config']; dest.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n'); report['candidate_config']=str(dest)
    a.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(f'Stages: {report["stage_counts"]}')
    if best_target is not None:
        print(f'Best preliminary target: {best_target["coarse_target_min_m"]*1000:.3f} mm')
    print(f'Selected: {selected is not None}\nReport: {a.output}')


if __name__=='__main__':
    main()

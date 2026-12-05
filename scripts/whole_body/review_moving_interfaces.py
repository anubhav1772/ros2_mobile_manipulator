"""Targeted, read-only kinematic sweep of remaining V2 mechanical interfaces.
Never approves an exemption or changes physics filters.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from .collision_audit import audit
from .collision_distance import CollisionDistance
from .collision_policy import CollisionPolicy

ARM_LINKS = ['ur_arm_base_link_inertia', 'ur_arm_shoulder_link', 'ur_arm_upper_arm_link', 'ur_arm_forearm_link', 'ur_arm_wrist_1_link', 'ur_arm_wrist_2_link', 'ur_arm_wrist_3_link']
ARM_JOINTS = ['ur_arm_shoulder_pan_joint', 'ur_arm_shoulder_lift_joint', 'ur_arm_elbow_joint', 'ur_arm_wrist_1_joint', 'ur_arm_wrist_2_joint', 'ur_arm_wrist_3_joint']
GRIP = 'robotiq_85_left_knuckle_joint'

def link(g):
    return g.rsplit(':', 1)[0]


def select_family(pair):
    a, b = map(link, pair)
    if a in ARM_LINKS and b in ARM_LINKS and abs(ARM_LINKS.index(a)-ARM_LINKS.index(b)) == 1:
        return ARM_JOINTS[min(ARM_LINKS.index(a), ARM_LINKS.index(b))]
    if a.startswith('robotiq_85_') and b.startswith('robotiq_85_'):
        return GRIP
    if 'chassis_link' in (a, b) and any(x.endswith('_wheel_link') for x in (a,b)):
        return next(x for x in (a,b) if x.endswith('_wheel_link'))[:-5]
    return None


def axis(model, joint, count, continuous=False):
    import mujoco
    j = model.joint(joint).id
    if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
        raise ValueError(f'Expected hinge: {joint}')
    if model.jnt_limited[j]:
        lo, hi = model.jnt_range[j]
    elif continuous:
        lo, hi = -np.pi, np.pi
    else:
        raise ValueError(f'Unexpected unlimited joint: {joint}')
    if not np.isfinite([lo,hi]).all() or lo >= hi:
        raise ValueError(f'Invalid range: {joint}')
    return int(model.jnt_qposadr[j]), np.linspace(lo,hi,count)


def sweep(model, data, backend, decisions, initial, family, samples):
    import mujoco
    from itertools import product
    is_wheel = family.endswith('_wheel')
    adr, angles = axis(model, family, samples if not is_wheel else 73, continuous=is_wheel)
    axes = [(adr, angles)]
    labels = [family]
    if family.startswith('front_') and is_wheel:
        rocker_id = mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,'front_rocker')
        if rocker_id >= 0:
            axes.append(axis(model,'front_rocker',17)); labels.append('front_rocker')
    mimic = []
    if family == GRIP:
        grip_id = model.joint(GRIP).id
        for i in range(model.neq):
            if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT or int(model.eq_obj2id[i]) != grip_id:
                raise ValueError('Unexpected equality constraint')
            target = int(model.eq_obj1id[i]); a = int(model.jnt_qposadr[target]); coeff = model.eq_data[i,:5].copy()
            if model.jnt_type[target] != mujoco.mjtJoint.mjJNT_HINGE or np.any(coeff[2:] != 0):
                raise ValueError('Expected linear hinge mimic')
            mimic.append((a,coeff))
        if len(mimic) != 5: raise ValueError('Expected five gripper mimic constraints')
        # Match the original audited planning range, not a new operational limit.
        lo,hi = max(0.,float(angles[0])),min(.8,float(angles[-1]))
        if lo >= hi: raise ValueError('No valid gripper range')
        axes[0] = (adr,np.linspace(lo,hi,samples))
    values = []; poses = []
    for angles in product(*(a[1] for a in axes)):
        data.qpos[:] = initial; data.qvel[:] = 0
        for (address,_),angle in zip(axes,angles): data.qpos[address] = angle
        for a,coef in mimic:
            data.qpos[a] = model.qpos0[a] + coef[0] + coef[1]*(data.qpos[adr]-model.qpos0[adr])
        mujoco.mj_forward(model,data)
        values.append([backend.query(data,*d.pair).distance for d in decisions]); poses.append(data.qpos.copy())
    values=np.asarray(values); poses=np.asarray(poses); rows=[]
    for j,d in enumerate(decisions):
        v=values[:,j]; i=int(np.argmin(v)); margin=d.margin_m
        rows.append(dict(pair=list(d.pair),category=d.category,margin_m=margin,minimum_or_lower_bound_m=float(v[i]),maximum_or_lower_bound_m=float(v.max()),minimum_capped=bool(v[i]>=backend.cutoff),maximum_capped=bool(v.max()>=backend.cutoff),minimum_qpos=poses[i].tolist(),penetrating_samples=int(np.sum(v < 0)),below_margin_samples=None if margin is None else int(np.sum(v < margin)),samples=len(v)))
    return dict(family=family,swept_joints=labels,front_rocker_present=('front_rocker' in labels) if family.startswith('front_') and is_wheel else None,poses=len(poses),pairs=rows)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('urdf','physics','visual','policy','previous','output'): p.add_argument('--'+k,type=Path,required=True)
    p.add_argument('--samples',type=int,default=721)
    args=p.parse_args()
    if args.samples<3 or args.output.exists() or args.output.resolve() in {getattr(args,k).resolve() for k in ('urdf','physics','visual','policy','previous')}: p.error('Use at least 3 samples and a fresh output path')
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    prior=json.loads(args.previous.read_text())
    for k in ('urdf','physics','visual'):
        if hashlib.sha256(getattr(args,k).read_bytes()).hexdigest()!=prior['inputs'][k]['sha256']: raise ValueError(f'{k}: differs from reviewed asset')
    inv=audit(args.urdf,args.physics,args.visual)
    if not inv['inventory_passed']: raise ValueError('Inventory audit failed')
    policy=CollisionPolicy.load(args.policy,inv['physics']['pairs']); model=mujoco.MjModel.from_xml_path(str(args.physics.resolve())); data=mujoco.MjData(model)
    backend=CollisionDistance(model,args.physics,inv['physics'],.1); initialize_robot(model,data); initial=data.qpos.copy()
    pending=[d for d in policy.decisions.values() if d.category=='unresolved']
    if not pending or any(d.proposal!='mechanical_overlap' or select_family(d.pair) is None for d in pending): raise ValueError('Unexpected unresolved pairs; inspect policy')
    families={}
    # Sweep pending interfaces and the narrow adjacent/gripper constraints added by the review.
    for d in policy.decisions.values():
        f=select_family(d.pair)
        if d.category=='unresolved' or (d.category=='clearance' and d.source_policy.startswith('review_') and d.margin_m<.01 and f):
            families.setdefault(f,[]).append(d)
    results=[]
    for family,decisions in sorted(families.items()):
        r=sweep(model,data,backend,decisions,initial,family,args.samples); results.append(r)
        print(f'{family}: {r["poses"]} poses',flush=True)
        for row in r['pairs']:
            print('  '+' <-> '.join(row['pair'])+f": [{1000*row['minimum_or_lower_bound_m']:.3f}, {1000*row['maximum_or_lower_bound_m']:.3f}] mm; below margin={row['below_margin_samples']}",flush=True)
    violations=[r for f in results for r in f['pairs'] if r['below_margin_samples']]
    out=dict(unresolved_count=len(pending),clearance_sweep_violations=len(violations),sweeps=results,planning_safety_validated=False,note='Physics model only; sampled relative joint motion, other coordinates fixed at home. Capped distances are lower bounds. No exemptions approved; visual/interface review still required. No dynamics or continuous safety validation.')
    args.output.parent.mkdir(parents=True,exist_ok=True); args.output.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n'); print(f'Clearance pairs with sampled violations: {len(violations)}; pending exemptions: {len(pending)}'); print(f'Report: {args.output}')

if __name__=='__main__': main()

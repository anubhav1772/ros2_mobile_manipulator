"""Physical V2 clearance regression; sampled monitoring and latched braking."""
import argparse
from contextlib import nullcontext
from dataclasses import asdict
import json
from pathlib import Path
import time
import numpy as np
from .dynamic_collision_constraints import RobustSettings, stopping_distance
from .dynamic_distance_jacobian import DynamicDistanceOracle
from .dynamic_collision_controller import DynamicCollisionController
from .dynamic_cartesian_controller import CartesianSettings, DynamicCartesianController
from .dynamic_actuator_tracking import DynamicActuatorRuntime
from .secondary_objectives import SecondarySettings
from .forward_kinematics import RobotKinematics
from .pose_error import pose_error
from .validate_dynamic_cartesian import json_default, native_jacobian_error
from .safety_supervisor import slow
from .demo_collision_aware_ik import scene_paths
from .ik_weights import PRESETS


CASES=('horizontal','combined','self','wall')
SELF_OFFSET=np.random.default_rng(42).uniform([-.45,-.45,-.65],[.45,.45,-.1],size=(6,3))[5]


class ClearanceAudit:
    def __init__(self,cfg):
        self.cfg=cfg; self.minimum=np.inf; self.minimum_obstacle=np.inf; self.minimum_self=np.inf
        self.worst=None; self.count=0; self.violations=0; self.penetrations=0
        self.obstacle_violations=0; self.self_violations=0; self.previous={}; self.previous_time=None
        self.initial=None

    def update(self,rows,now):
        if not rows:
            raise ValueError('No clearance rows')
        self.count+=1
        current={r.pair:r for r in rows}
        worst=min(rows,key=lambda r:r.gap)
        if self.initial is None:
            self.initial=float(worst.gap)
        if worst.gap<self.minimum:
            self.minimum=float(worst.gap); self.worst=worst.pair
        obstacle=[r for r in rows if 'world:planning_obstacle' in r.pair]
        self_rows=[r for r in rows if not any(k.startswith('world:') for k in r.pair)]
        self.minimum_obstacle=min(self.minimum_obstacle,min((r.gap for r in obstacle),default=np.inf))
        self.minimum_self=min(self.minimum_self,min((r.gap for r in self_rows),default=np.inf))
        bad=[r for r in rows if r.gap < -self.cfg.tolerance_m or r.distance<=1e-9]
        self.violations+=int(bool(bad)); self.penetrations+=sum(r.distance<0 for r in rows)
        self.obstacle_violations+=int(any(r in obstacle for r in bad))
        self.self_violations+=int(any(r in self_rows for r in bad))
        # Empirical approach estimate between samples; conservative trigger, not a proof.
        guard=None
        if self.previous_time is not None and now>self.previous_time:
            dt=now-self.previous_time
            for r in rows:
                old=self.previous.get(r.pair)
                if old is None or old.capped or r.capped or r.gap>self.cfg.activation_m:
                    continue
                closing=(old.distance-r.distance)/dt
                if closing>.005 and r.gap<=stopping_distance(closing,self.cfg.delay_s,self.cfg.clearance_decel_m_s2):
                    guard=f'braking_guard:{r.pair}'; break
        self.previous=current; self.previous_time=now
        if bad:
            return f'measured_clearance_violation:{worst.pair}'
        return guard

    def report(self):
        finite=lambda x:float(x) if np.isfinite(x) else None
        return dict(initial_gap_m=self.initial,minimum_gap_or_lower_bound_m=finite(self.minimum),minimum_obstacle_gap_m=finite(self.minimum_obstacle),minimum_self_gap_m=finite(self.minimum_self),worst_pair=self.worst,sampled_states=self.count,violating_states=self.violations,penetrating_pair_samples=self.penetrations,obstacle_violating_states=self.obstacle_violations,self_violating_states=self.self_violations,passed=self.count>0 and not self.violations and not self.penetrations)


def build(urdf,physics,visual,variant,policy_path,cfg):
    import mujoco
    from .collision_audit import audit
    from .collision_distance import CollisionDistance
    from .collision_policy import CollisionPolicy
    inventory=audit(urdf,physics,visual)
    if not inventory['inventory_passed']:
        raise ValueError('Static collision inventory audit failed')
    path=physics if variant=='physics' else visual
    model=mujoco.MjModel.from_xml_path(str(Path(path).resolve()))
    model.opt.timestep=.0005
    backend=CollisionDistance(model,path,inventory[variant],cfg.cutoff_m)
    policy=CollisionPolicy.load(policy_path,backend.pairs)
    policy.require_resolved()
    return model,backend,policy


def run_case(model,backend,policy,robot,offset,settings,cfg,duration=15.,enabled=True,viewer_enabled=False,initial_arm=None,broadphase=False,verify_broadphase=False):
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    from ..track_arm import unexpected_contacts
    from ..simulate_mjcf import compute_mimic_errors
    data=mujoco.MjData(model); initialize_robot(model,data)
    runtime=DynamicActuatorRuntime(model,data)
    if initial_arm is not None:
        q=np.asarray(initial_arm,dtype=float)
        if q.shape!=(6,) or not np.isfinite(q).all() or np.any(q<robot.joint_limits[:,0]) or np.any(q>robot.joint_limits[:,1]) or np.any(runtime.limited[:6]&((q<runtime.lower[:6])|(q>runtime.upper[:6]))):
            raise ValueError('Initial arm outside effective joint limits')
        data.qpos[runtime.arm.qpos_ids[:6]]=q; mujoco.mj_forward(model,data)
    oracle=DynamicDistanceOracle(backend,policy,data,cfg.activation_m,broadphase,verify_broadphase)
    audit=ClearanceAudit(cfg)
    dt=model.opt.timestep; stride=round(settings.dt/dt); monitor=round(cfg.monitor_dt/dt)
    if stride<1 or monitor<1 or not np.isclose(stride*dt,settings.dt,atol=1e-12,rtol=0) or not np.isclose(monitor*dt,cfg.monitor_dt,atol=1e-12,rtol=0):
        raise ValueError('Controller and monitoring periods must be integer multiples of physics dt')
    if not np.isfinite(duration) or duration<=.5:
        raise ValueError('Invalid duration')
    st=runtime.state(); home=st['q'].copy()
    audit.update(oracle.sample(),float(data.time)); pairs=set(unexpected_contacts(model,data))
    def early(reason):
        return dict(passed=False,status=reason,clearance=audit.report(),unexpected_contacts=sorted(pairs),motion_started=False),{}
    if not audit.report()['passed'] or pairs:
        return early('initial_clearance_or_contact')
    for i in range(round(1./dt)):
        runtime.step(np.zeros(3),home,np.zeros(7)); st=runtime.state()
        pairs.update(unexpected_contacts(model,data))
        if (i+1)%monitor==0 or i==round(1./dt)-1 or pairs:
            audit.update(oracle.sample(),float(data.time))
        if pairs or not audit.report()['passed'] or st['tilt']>np.deg2rad(5.):
            return early('settle_clearance_contact_or_tilt')
    cart=DynamicCartesianController(runtime,robot,settings)
    controller=DynamicCollisionController(cart,oracle,cfg,enabled)
    target=cart.kin.pose().copy(); target[:3,3]+=np.asarray(offset,dtype=float)
    jac=native_jacobian_error(cart.kin,st)
    fd=oracle.finite_difference(cart.kin.basis(st))
    if jac>1e-5 or not fd['passed']:
        row,_=early('native_jacobian_review'); row.update(tcp_jacobian_error=jac,distance_jacobian_fd=fd); return row,{}
    sup=controller.supervisor
    start=float(data.time); peak_active=0; peak_error=np.zeros(9); peak_violation=0.; peak_joint=0.; peak_tilt=0.; peak_mimic=0.; peak_actual_speed=np.zeros(4)
    envelope_exceedances=0; tracking_steps=0; brake_start_pose=None; brake_start_q=None
    brake_base_travel=0.; brake_arm_excursion=np.zeros(6); last_brake_base=None
    trace={k:[] for k in ('time_s','tcp','error','command','actual','q','q_ref','minimum_gap_m','minimum_obstacle_gap_m','active_rows','mode','qp_latency_s')}
    status='duration_exhausted'; dwell=0; latencies=[]; details=[]; total_steps=0
    if viewer_enabled:
        import mujoco.viewer
        context=mujoco.viewer.launch_passive(model,data)
    else:
        context=nullcontext(None)
    def request_brake(reason):
        nonlocal brake_start_pose,brake_start_q,last_brake_base
        if sup.mode=='tracking':
            sup.brake(st,float(data.time),reason,cart.limits)
            brake_start_pose=st['base_pose'].copy(); last_brake_base=brake_start_pose.copy(); brake_start_q=st['q'][:6].copy()
    with context as viewer:
        if viewer is not None:
            with viewer.lock():
                viewer.opt.geomgroup[:]=0; viewer.opt.geomgroup[1:3]=1
                viewer.user_scn.ngeom=1
                mujoco.mjv_initGeom(viewer.user_scn.geoms[0],mujoco.mjtGeom.mjGEOM_SPHERE,np.full(3,.025),target[:3,3].copy(),np.eye(3).ravel(),np.array([.1,.9,.2,.8],dtype=np.float32))
        wall=time.monotonic()
        while sup.mode not in ('hold','fault'):
            if viewer is not None and not viewer.is_running():
                status='viewer_closed'; break
            if sup.mode=='tracking' and float(data.time)-start>=duration:
                request_brake('duration_exhausted')
            cmd=None; latency=0.; active=0; u=np.zeros(9)
            if sup.mode=='tracking':
                clock=time.perf_counter()
                try:
                    cmd,details=controller.command(st,target)
                    active=len(details); peak_active=max(peak_active,active)
                    if cmd.velocity is None:
                        request_brake('qp:'+cmd.status)
                    else:
                        u=cmd.velocity.copy(); peak_violation=max(peak_violation,float(cmd.max_violation))
                except (ValueError,RuntimeError) as exc:
                    request_brake('constraint_error:'+str(exc))
                latency=time.perf_counter()-clock; latencies.append(latency)
            # Each physics step uses actual torques. The brake bypasses command slew
            # limits intentionally; a stop request is not a proof of bounded deceleration.
            for j in range(stride):
                tracking=sup.mode=='tracking'
                if tracking:
                    cart.execute_substep(cmd,(j+1)*dt)
                else:
                    u=np.zeros(9); controller.brake_step()
                st=runtime.state(); total_steps+=1
                actual=np.r_[st['base_twist'],st['dq'][:6]]
                if tracking:
                    err=np.abs(actual-u); peak_error=np.maximum(peak_error,err); tracking_steps+=1
                    envelope_exceedances+=int(np.any(err>np.asarray(cfg.velocity_error)+1e-9))
                else:
                    brake_base_travel+=float(np.linalg.norm(st['base_pose'][:2]-last_brake_base[:2])); last_brake_base=st['base_pose'].copy()
                    brake_arm_excursion=np.maximum(brake_arm_excursion,np.abs(st['q'][:6]-brake_start_q))
                peak_joint=max(peak_joint,float(np.max(np.maximum(0.,np.maximum(cart.limits[:,0]-st['q'][:6],st['q'][:6]-cart.limits[:,1])))))
                peak_tilt=max(peak_tilt,float(st['tilt']))
                peak_mimic=max(peak_mimic,float(max(map(abs,compute_mimic_errors(model,data).values()),default=0.)))
                peak_actual_speed=np.maximum(peak_actual_speed,[np.linalg.norm(actual[:2]),abs(actual[2]),np.max(np.abs(actual[3:])),np.max(np.abs(st['wheels']))])
                pairs.update(unexpected_contacts(model,data))
                if total_steps%monitor==0 or j==stride-1 or pairs:
                    trigger=audit.update(oracle.sample(),float(data.time))
                    if trigger and (enabled or trigger.startswith('measured_clearance_violation')):
                        request_brake(trigger)
                if pairs or peak_joint>.001 or peak_tilt>np.deg2rad(5.) or peak_mimic>.005:
                    # Abort simulation on contact/state fault; don't call it controlled stopping.
                    status='contact_or_state_fault'; sup.mode='fault'; break
                if sup.mode=='braking':
                    sup.update(st,dt,float(data.time),cfg.brake_timeout_s)
                    if sup.mode in ('hold','fault'):
                        break
            err=pose_error(cart.kin.pose(),target)
            values=(float(data.time)-start,cart.kin.pose(),err,u,np.r_[st['base_twist'],st['dq'][:6]],st['q'],runtime.arm.target_pos.copy(),audit.minimum,audit.minimum_obstacle if np.isfinite(audit.minimum_obstacle) else np.nan,active,sup.mode,latency)
            for k,v in zip(trace,values): trace[k].append(v)
            if viewer is not None:
                viewer.sync(); time.sleep(max(0.,float(data.time)-start-(time.monotonic()-wall)))
            if sup.mode=='tracking':
                close=np.linalg.norm(err[:3])<.01 and np.linalg.norm(err[3:])<np.deg2rad(2.)
                dwell=dwell+1 if close and slow(st) else 0
                if dwell*settings.dt>=.5:
                    # Physical brake/hold even for successful targets; reassess final pose.
                    request_brake('target_reached')
    if viewer_enabled: time.sleep(1.)
    if sup.mode=='hold':
        status='converged' if sup.reason=='target_reached' else 'stopped'
    elif sup.mode=='fault' and status!='contact_or_state_fault': status='brake_timeout'
    audit.update(oracle.sample(),float(data.time))
    err=pose_error(cart.kin.pose(),target)
    clearance=audit.report(); envelope_ok=envelope_exceedances==0
    final_close=bool(np.linalg.norm(err[:3])<.01 and np.linalg.norm(err[3:])<np.deg2rad(2.))
    expected_stop=bool(sup.reason and (sup.reason in ('target_reached','duration_exhausted') or sup.reason.startswith('braking_guard:') or (sup.reason.startswith('qp:') and 'infeasible' in sup.reason.lower())))
    checks=dict(expected_stop=expected_stop,sampled_clearance=clearance['passed'],no_unexpected_contacts=not pairs,state_limits=peak_joint<=.001 and peak_tilt<np.deg2rad(5.) and peak_mimic<.005,qp_feasibility=peak_violation<=1e-7,physical_stop=sup.mode=='hold',native_jacobian=jac<=1e-5 and fd['passed'])
    latency=np.asarray(latencies)
    report=dict(passed=all(checks.values()),status=status,stop_reason=sup.reason,checks=checks,task_converged=status=='converged' and final_close,elapsed_s=float(data.time)-start,clearance=clearance,peak_active_pairs=peak_active,final_position_error_m=float(np.linalg.norm(err[:3])),final_orientation_error_deg=float(np.rad2deg(np.linalg.norm(err[3:]))),tcp_jacobian_error=jac,distance_jacobian_fd=fd,peak_velocity_tracking_error=peak_error,tracking_error_envelope_satisfied=envelope_ok,tracking_error_exceedance_fraction=envelope_exceedances/max(1,tracking_steps),tracking_samples=tracking_steps,peak_qp_violation=peak_violation,peak_actual_speed=peak_actual_speed,peak_joint_violation_rad=peak_joint,peak_tilt_deg=float(np.rad2deg(peak_tilt)),peak_mimic_rad=peak_mimic,unexpected_contacts=sorted(pairs),braking=dict(hold_reached=sup.mode=='hold',duration_s=None if sup.start is None else float(data.time)-sup.start,base_travel_m=brake_base_travel,arm_excursion_rad=brake_arm_excursion),qp_latency=dict(mean_ms=float(1000*np.mean(latency)),p95_ms=float(1000*np.percentile(latency,95)),max_ms=float(1000*np.max(latency)),deadline_miss_fraction=float(np.mean(latency>settings.dt))) if len(latency) else None,hard_realtime_validated=False,continuous_safety_validated=False)
    report["distance_query_stats"] = dict(oracle.stats)
    # NPZ uses NaN to represent no obstacle; strict JSON uses None.
    return report,{k:np.asarray(v) for k,v in trace.items()}


def wall_box(model,backend):
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    data=mujoco.MjData(model); initialize_robot(model,data)
    ids=[i for i in backend.geometry_ids.values() if model.geom_bodyid[i]!=0]
    edge=max(float(data.geom_xpos[i,0]+model.geom_rbound[i]) for i in ids)
    return [edge+.20,0.,1.25,.05,2.,1.25]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('urdf','physics','visual','policy','output'): p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--config',type=Path,default=Path('configs/dynamic_collision_controller.yaml'))
    p.add_argument('--variant',choices=('physics','visual'),default='physics')
    p.add_argument('--case',choices=('all',*CASES),default='horizontal')
    p.add_argument('--offset',nargs=3,type=float); p.add_argument('--box',nargs=6,type=float)
    p.add_argument('--initial-arm',nargs=6,type=float)
    p.add_argument('--preset',choices=PRESETS); p.add_argument('--backend',choices=('osqp','scipy'),default='osqp')
    p.add_argument('--duration',type=float,default=15.); p.add_argument('--max-base-speed',type=float,default=.12)
    p.add_argument('--max-yaw-speed',type=float,default=.2); p.add_argument('--max-arm-speed',type=float,default=.25)
    p.add_argument('--posture-weight',type=float,default=0.); p.add_argument('--manipulability-weight',type=float,default=0.)
    p.add_argument('--compare',action='store_true',help='Rate-limited ordinary QP comparator, monitored; brakes on sampled margin violation')
    p.add_argument('--viewer',action='store_true')
    p.add_argument('--broadphase',action='store_true',help='Conservative sphere filtering and exact same-pose distance reuse')
    p.add_argument('--verify-broadphase',action='store_true',help='Additionally verify each filtered pair with the native query; use only for correctness checks')
    args=p.parse_args(); cfg=RobustSettings.load(args.config); robot=RobotKinematics(args.urdf)
    if args.offset is not None and (args.case=='all' or not np.isfinite(args.offset).all()): p.error('Custom offset requires one case and finite values')
    if args.viewer and args.compare: p.error('Use headless comparator, visualize aware separately')
    args.output.mkdir(parents=True,exist_ok=True); results={}
    for case in CASES if args.case=='all' else (args.case,):
        settings=CartesianSettings(max_base_speed=args.max_base_speed,max_yaw_speed=args.max_yaw_speed,max_arm_speed=args.max_arm_speed,preset=args.preset or ('arm-preferred' if case=='self' else 'balanced'),backend=args.backend,secondary=SecondarySettings(posture_weight=args.posture_weight,manipulability_weight=args.manipulability_weight))
        base_model,base_backend,_=build(args.urdf,args.physics,args.visual,args.variant,args.policy,cfg)
        box=(args.box or wall_box(base_model,base_backend)) if case=='wall' else args.box
        offsets={'horizontal':[.10,.03,0.],'combined':[.15,.05,-.08],'self':SELF_OFFSET,'wall':[0.,0.,0.]}
        if case=='wall':
            import mujoco
            from ..record_mujoco_orbit import initialize_robot
            data=mujoco.MjData(base_model); initialize_robot(base_model,data)
            runtime=DynamicActuatorRuntime(base_model,data); cart=DynamicCartesianController(runtime,robot,settings)
            offsets['wall']=[box[0]+box[3]+.15-cart.kin.pose()[0,3],0.,0.]
        offset=args.offset if args.offset is not None else offsets[case]
        with scene_paths(args.physics,args.visual,box) as (physics,visual):
            model,backend,policy=build(args.urdf,physics,visual,args.variant,args.policy,cfg)
            modes=(False,True) if args.compare else (True,)
            rows={}
            for enabled in modes:
                label='aware' if enabled else 'ordinary'
                row,trace=run_case(model,backend,policy,robot,offset,settings,cfg,args.duration,enabled,args.viewer,args.initial_arm,args.broadphase,args.verify_broadphase)
                rows[label]=row
                if trace: np.savez_compressed(args.output/f'{case}_{label}.npz',**trace)
                print(f"{case}/{label}: status={row['status']}; task={row.get('task_converged')}; clearance={row['clearance']}; stop={row.get('stop_reason')}; envelope={row.get('tracking_error_envelope_satisfied')}",flush=True)
                print(f"  distance queries={row.get('distance_query_stats')}",flush=True)
                print(f"  FD={row.get('distance_jacobian_fd')}; peak active={row.get('peak_active_pairs')}; latency={row.get('qp_latency')}; failed checks={[k for k,v in row.get('checks',{}).items() if not v]}",flush=True)
            a=rows['aware']; ordinary=rows.get('ordinary'); challenge_key='obstacle_violating_states' if case=='wall' else 'self_violating_states'
            challenged=bool(ordinary and ordinary['clearance'].get(challenge_key,0)>0)
            engaged=bool(a.get('peak_active_pairs',0)>0 and (case!='wall' or (a['clearance']['minimum_obstacle_gap_m'] is not None and a['clearance']['minimum_obstacle_gap_m']<=cfg.activation_m)))
            safe=bool(a.get('passed',False)); moved=bool(a.get('tracking_samples',0)>0)
            # Challenge result is REVIEW if comparator never challenged the policy.
            outcome=safe and moved and (a.get('task_converged',False) if case in ('horizontal','combined') else engaged and (challenged if args.compare else False))
            assumptions=bool(a.get('tracking_error_envelope_satisfied',False))
            results[case]=dict(offset_m=list(offset),box=box,baseline_challenged=challenged,collision_engaged=engaged,sampled_regression_passed=bool(outcome),tracking_envelope_satisfied=assumptions,passed=bool(outcome and assumptions),**rows)
            print(f"{case}: sampled={'PASS' if outcome else 'REVIEW'}; envelope={'PASS' if assumptions else 'REVIEW'}; baseline_challenged={challenged}",flush=True)
        report=dict(config=asdict(cfg),variant=args.variant,broadphase=bool(args.broadphase or args.verify_broadphase),verify_broadphase=args.verify_broadphase,cases=results,passed=all(r['passed'] for r in results.values()),continuous_safety_validated=False,hardware_safety_validated=False)
        (args.output/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False,default=json_default)+'\n')
    return 0 if all(r['passed'] for r in results.values()) else 1


if __name__=='__main__':
    raise SystemExit(main())

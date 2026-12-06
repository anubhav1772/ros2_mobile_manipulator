"""Empirical actuator stopping characterization on flat V2 scene (not certified bounds)."""
import argparse
import json
from pathlib import Path
import numpy as np
from .dynamic_actuator_tracking import DynamicActuatorRuntime
from .dynamic_collision_constraints import RobustSettings
from .dynamic_distance_jacobian import DynamicDistanceOracle
from .validate_dynamic_collision import build, ClearanceAudit
from .validate_dynamic_cartesian import json_default
from .safety_supervisor import SafetySupervisor
from .forward_kinematics import RobotKinematics
from .dynamic_cartesian_controller import CartesianSettings, DynamicCartesianController


CASES={
    'forward':np.r_[.12,0.,0.,np.zeros(6)],
    'backward':np.r_[-.12,0.,0.,np.zeros(6)],
    'left':np.r_[0.,.12,0.,np.zeros(6)],
    'right':np.r_[0.,-.12,0.,np.zeros(6)],
    'yaw':np.r_[0.,0.,.2,np.zeros(6)],
    'arm':np.r_[np.zeros(3),.10,.12,-.15,.10,.10,-.10],
    'combined':np.r_[.08,.06,.12,.10,.12,-.15,.10,.10,-.10],
}


def run(model,backend,policy,robot,cfg,command):
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    from ..track_arm import unexpected_contacts
    data=mujoco.MjData(model); initialize_robot(model,data)
    runtime=DynamicActuatorRuntime(model,data)
    oracle=DynamicDistanceOracle(backend,policy,data,cfg.activation_m)
    audit=ClearanceAudit(cfg); dt=model.opt.timestep; monitor=round(cfg.monitor_dt/dt)
    if monitor<1 or not np.isclose(monitor*dt,cfg.monitor_dt,atol=1e-12,rtol=0): raise ValueError('Invalid monitor period')
    st=runtime.state(); home=st['q'].copy(); qref=home.copy(); pairs=set(unexpected_contacts(model,data))
    audit.update(oracle.sample(),float(data.time)); status='completed'; samples=[]; tick=0
    def step(u,ref):
        nonlocal st,tick,status
        runtime.step(u[:3],ref,np.r_[u[3:],0.]); st=runtime.state(); tick+=1
        pairs.update(unexpected_contacts(model,data))
        if tick%monitor==0 or pairs:
            audit.update(oracle.sample(),float(data.time))
        samples.append(np.r_[float(data.time),u,st['base_twist'],st['dq'][:6],st['base_pose'],st['q']])
        if pairs or not audit.report()['passed'] or st['tilt']>np.deg2rad(5.): status='clearance_contact_or_tilt'
    if pairs or not audit.report()['passed']: status='initial_clearance_or_contact'
    if status=='completed':
        for _ in range(round(1./dt)):
            step(np.zeros(9),home)
            if status!='completed': break
    if status=='completed':
        for i in range(round(1.5/dt)):
            t=i*dt; s=min(1.,t/.75); factor=s*s*(3-2*s); u=command*factor
            qref=qref+dt*np.r_[u[3:],0.]
            step(u,qref)
            if status!='completed': break
    sup=SafetySupervisor(); brake_data=None
    if status=='completed':
        cart=DynamicCartesianController(runtime,robot,CartesianSettings())
        t0=float(data.time); b0=st['base_pose'].copy(); q0=st['q'][:6].copy(); v0=np.r_[st['base_twist'],st['dq'][:6]]
        sup.brake(st,t0,'calibration',cart.limits)
        previous=b0.copy(); path=0.; excursion=np.zeros(6); yaw_excursion=0.; base_excursion=0.; max_tcp=0.; p0=cart.kin.pose()[:3,3].copy()
        while sup.mode=='braking' and status=='completed':
            step(np.zeros(9),sup.hold)
            path+=float(np.linalg.norm(st['base_pose'][:2]-previous[:2])); previous=st['base_pose'].copy()
            base_excursion=max(base_excursion,float(np.linalg.norm(previous[:2]-b0[:2])))
            yaw_excursion=max(yaw_excursion,abs(float(np.arctan2(np.sin(previous[2]-b0[2]),np.cos(previous[2]-b0[2])))))
            excursion=np.maximum(excursion,np.abs(st['q'][:6]-q0)); max_tcp=max(max_tcp,float(np.linalg.norm(cart.kin.pose()[:3,3]-p0)))
            sup.update(st,dt,float(data.time),cfg.brake_timeout_s)
        brake_data=dict(initial_velocity=v0,stop_duration_including_dwell_s=float(data.time)-t0,base_path_m=path,max_base_excursion_m=base_excursion,max_yaw_excursion_rad=yaw_excursion,max_arm_excursion_rad=excursion,max_tcp_excursion_m=max_tcp,hold_reached=sup.mode=='hold')
        if sup.mode!='hold' and status=='completed': status='brake_timeout'
    audit.update(oracle.sample(),float(data.time)); clearance=audit.report()
    passed=bool(status=='completed' and brake_data and brake_data['hold_reached'] and clearance['passed'] and not pairs)
    return dict(status=status,passed=passed,command=command,braking=brake_data,clearance=clearance,unexpected_contacts=sorted(pairs)),np.asarray(samples)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('urdf','physics','visual','policy','output'): p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--config',type=Path,default=Path('configs/dynamic_collision_controller.yaml'))
    p.add_argument('--variant',choices=('physics','visual'),default='physics'); p.add_argument('--case',choices=('all',*CASES),default='all')
    args=p.parse_args(); cfg=RobustSettings.load(args.config); robot=RobotKinematics(args.urdf)
    model,backend,policy=build(args.urdf,args.physics,args.visual,args.variant,args.policy,cfg)
    args.output.mkdir(parents=True,exist_ok=True); results={}
    for name in CASES if args.case=='all' else (args.case,):
        row,trace=run(model,backend,policy,robot,cfg,CASES[name]); results[name]=row
        np.savez_compressed(args.output/f'{name}.npz',trace=trace)
        print(f'{name}: {"PASS" if row["passed"] else "REVIEW"}; braking={row["braking"]}; clearance={row["clearance"]}',flush=True)
        report=dict(config=vars(cfg),cases=results,passed=all(r['passed'] for r in results.values()),certified_bounds=False)
        (args.output/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False,default=json_default)+'\n')
    return 0 if all(r['passed'] for r in results.values()) else 1


if __name__=='__main__': raise SystemExit(main())

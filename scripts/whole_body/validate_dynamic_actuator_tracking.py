"""Simultaneous base/arm actuator tracking regression on the actuated V2 model."""
import argparse
import json
from pathlib import Path
from contextlib import nullcontext
import time
import numpy as np
from .dynamic_actuator_tracking import CASES, DynamicActuatorRuntime, reference


def json_default(value):
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(f'Object of type {type(value).__name__} is not JSON serializable')

def run_case(model, case, viewer_enabled=False):
    import mujoco
    from ..mujoco_controller import home_position
    from ..record_mujoco_orbit import initialize_robot
    from ..simulate_mjcf import compute_mimic_errors
    from ..track_arm import unexpected_contacts
    from ..track_gripper import configure_viewer
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    runtime = DynamicActuatorRuntime(model, data)
    home = home_position(model)
    dt = model.opt.timestep
    steps = round(6. / dt)
    stride = max(1, round(.02 / dt))
    # Kinematic native contact preflight (stationary base, no policy guarantee).
    probe = mujoco.MjData(model)
    initialize_robot(model, probe)
    preflight_pairs = set()
    for t in np.linspace(0., 6., 151):
        _, q, _ = reference(t, home, case)
        probe.qpos[runtime.arm.qpos_ids[:6]] = q[:6]
        mujoco.mj_forward(model, probe)
        preflight_pairs.update(unexpected_contacts(model, probe))
    if preflight_pairs:
        return dict(passed=False, completed=False, preflight_contact_pairs=sorted(preflight_pairs), checks=dict(reference_contact_preflight=False)), {}
    trace = {k: [] for k in ('time_s', 'base_pose', 'base_twist_ref', 'base_twist_actual', 'q_ref', 'q_actual', 'dq_ref', 'dq_actual', 'wheel_ref', 'wheel_actual', 'arm_torque', 'wheel_torque', 'wheel_load', 'slip')}
    peak_q = np.zeros(7)
    peak_joint_violation = peak_tilt = peak_mimic = 0.
    peak_arm_speed, peak_wheel_speed = np.zeros(6), np.zeros(4)
    arm_sat, wheel_sat, control_steps = np.zeros(7), np.zeros(4), 0
    pairs = set()
    completed = False
    status = 'completed'
    if viewer_enabled:
        from mujoco import viewer as mj_viewer
        context = mj_viewer.launch_passive(model, data)
    else:
        context = nullcontext(None)
    with context as viewer:
        if viewer is not None:
            configure_viewer(model, viewer)
        wall = time.monotonic()
        # Settle with both actuator systems enabled; never reset measured state afterwards.
        for i in range(round(1./dt)):
            runtime.step(np.zeros(3), home, np.zeros(7))
            runtime.state()
            pairs.update(unexpected_contacts(model, data))
            if pairs:
                status = 'unexpected_contact_during_settle'
                break
            if viewer is not None and i % stride == 0:
                if not viewer.is_running():
                    status = 'viewer_closed'
                    break
                viewer.sync()
                time.sleep(max(0., data.time-(time.monotonic()-wall)))
        t0 = data.time
        for i in range(steps) if status == 'completed' else range(0):
            if viewer is not None and not viewer.is_running():
                status = 'viewer_closed'
                break
            # Command at physics timestep; analytic reference sampled at actual simulation time.
            t = i*dt
            twist, q_ref, dq_ref = reference(t, home, case)
            wheel_ref, wheel_tau, load, slip, _ = runtime.step(twist, q_ref, dq_ref)
            st = runtime.state()
            q, dq = st['q'], st['dq']
            peak_q = np.maximum(peak_q, np.abs(q-q_ref))
            peak_arm_speed = np.maximum(peak_arm_speed, np.abs(dq[:6]))
            peak_wheel_speed = np.maximum(peak_wheel_speed, np.abs(st['wheels']))
            arm_tau = data.ctrl[runtime.arm.actuator_ids]
            wheel_bounds = model.actuator_ctrlrange[runtime.drive.aids]
            arm_sat += (arm_tau <= runtime.arm.ctrl_min+1e-9) | (arm_tau >= runtime.arm.ctrl_max-1e-9)
            wheel_sat += (wheel_tau <= wheel_bounds[:,0]+1e-9) | (wheel_tau >= wheel_bounds[:,1]-1e-9)
            control_steps += 1
            peak_joint_violation = max(peak_joint_violation, float(np.max(np.where(runtime.limited, np.maximum(0., np.maximum(runtime.lower-q, q-runtime.upper)), 0.))))
            peak_tilt = max(peak_tilt, st['tilt'])
            peak_mimic = max(peak_mimic, float(max(map(abs, compute_mimic_errors(model, data).values()), default=0.)))
            pairs.update(unexpected_contacts(model, data))
            if i % stride == 0 or i == steps-1 or pairs:
                values = (data.time-t0, st['base_pose'], twist, st['base_twist'], q_ref, q, dq_ref, dq, wheel_ref, st['wheels'], data.ctrl[runtime.arm.actuator_ids].copy(), wheel_tau, load, slip)
                for key, value in zip(trace, values):
                    trace[key].append(value)
                if viewer is not None:
                    viewer.sync()
                    time.sleep(max(0., data.time-(time.monotonic()-wall)))
            if pairs:
                status = 'unexpected_contact'
                break
            if peak_tilt > np.deg2rad(5.):
                status = 'excessive_base_tilt'
                break
        else:
            completed = status == 'completed'
    if viewer_enabled:
        time.sleep(1.)
    trace = {k: np.asarray(v) for k, v in trace.items()}
    if not len(trace['time_s']):
        return dict(passed=False, completed=False, status=status, unexpected_contact_pairs=sorted(pairs), checks=dict(completed=False)), trace
    q_error = trace['q_actual']-trace['q_ref']
    dq_error = trace['dq_actual']-trace['dq_ref']
    base_error = trace['base_twist_actual']-trace['base_twist_ref']
    wheel_error = trace['wheel_actual']-trace['wheel_ref']
    # Plateau isolates steady drive tracking; full trace retained for transient metrics.
    hold = (trace['time_s'] >= 2.) & (trace['time_s'] <= 4.)
    base_rmse = np.sqrt(np.mean(base_error[hold]**2, axis=0)) if np.any(hold) else None
    wheel_rmse = float(np.sqrt(np.mean(wheel_error[hold]**2))) if np.any(hold) else None
    final = np.abs(trace['q_actual'][-1]-home)

    checks = dict(
        completed=completed,
        reference_contact_preflight=True,
        no_unexpected_contacts=not pairs,
        arm_peak_error=bool(np.max(peak_q[:6]) < .05),
        arm_final_error=bool(np.max(final[:6]) < .02),
        arm_final_speed=bool(np.max(np.abs(trace['dq_actual'][-1, :6])) < .03),
        base_linear_tracking=bool(base_rmse is not None and np.max(base_rmse[:2]) < .07),
        base_yaw_tracking=bool(base_rmse is not None and base_rmse[2] < .10),
        wheel_tracking=bool(wheel_rmse is not None and wheel_rmse < .6),
        base_stopped=bool(np.max(np.abs(trace['base_twist_actual'][-1])) < .05),
        joint_range=peak_joint_violation < .001,
        base_tilt=peak_tilt < np.deg2rad(5.),
        gripper_tracking=bool(peak_q[-1] < .005),
        mimic=peak_mimic < .005
    )

    checks = {key: bool(value) for key, value in checks.items()}

    row = dict(passed=all(checks.values()), completed=completed, status=status, checks=checks, peak_arm_error_rad=peak_q[:6].tolist(), arm_position_rmse_rad=np.sqrt(np.mean(q_error[:,:6]**2,axis=0)).tolist(), arm_velocity_rmse_rad_s=np.sqrt(np.mean(dq_error[:,:6]**2,axis=0)).tolist(), final_arm_error_rad=final[:6].tolist(), base_twist_rmse_hold=None if base_rmse is None else base_rmse.tolist(), base_twist_rmse_all=np.sqrt(np.mean(base_error**2,axis=0)).tolist(), wheel_rmse_hold_rad_s=wheel_rmse, peak_actual_wheel_speed_rad_s=peak_wheel_speed.tolist(), peak_actual_arm_speed_rad_s=peak_arm_speed.tolist(), arm_torque_saturation_fraction=(arm_sat/max(1,control_steps)).tolist(), wheel_torque_saturation_fraction=(wheel_sat/max(1,control_steps)).tolist(), peak_joint_violation_rad=peak_joint_violation, peak_tilt_deg=float(np.rad2deg(peak_tilt)), peak_mimic_error_rad=peak_mimic, unexpected_contact_pairs=sorted(pairs), sampled_trace_states=len(trace['time_s']))
    return row, trace


def main():
    import mujoco
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--case', choices=('all', *CASES), default='all')
    p.add_argument('--timestep', type=float, default=.0005)
    p.add_argument('--output', type=Path, required=True, help='Output directory')
    p.add_argument('--viewer', action='store_true')
    args = p.parse_args()
    if not np.isfinite(args.timestep) or not 0 < args.timestep <= .0005:
        p.error('Use timestep <= 0.0005 s')
    model = mujoco.MjModel.from_xml_path(str(args.model))
    model.opt.timestep = args.timestep
    if model.nu != 11:
        p.error('Expected actuated V2 model with 11 actuators')
    args.output.mkdir(parents=True, exist_ok=True)
    results = {}
    for case in CASES if args.case == 'all' else (args.case,):
        result, trace = run_case(model, case, args.viewer)
        results[case] = result
        if trace:
            np.savez_compressed(args.output/f'{case}.npz', **trace)
        print(f'{case}: {"PASS" if result["passed"] else "FAIL"}; status={result.get("status", "preflight")}; failed checks={[k for k,v in result["checks"].items() if not v]}', flush=True)
        print(f'  peak arm error={result.get("peak_arm_error_rad")}; base twist RMSE={result.get("base_twist_rmse_hold")}; wheel RMSE={result.get("wheel_rmse_hold_rad_s")}', flush=True)
        report = dict(model=str(args.model), timestep_s=args.timestep, cases=results, passed=all(r['passed'] for r in results.values()))
        (args.output/'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=json_default)+'\n')
    return 0 if all(r['passed'] for r in results.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())

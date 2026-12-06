"""Native closed-loop Cartesian regression; actual actuator execution, no collision policy yet."""
import argparse
from contextlib import nullcontext
from dataclasses import asdict
from collections import Counter
import json
from pathlib import Path
import time
import numpy as np
from .dynamic_actuator_tracking import DynamicActuatorRuntime
from .dynamic_cartesian_controller import CartesianSettings, DynamicCartesianController
from .forward_kinematics import RobotKinematics
from .pose_error import pose_error
from .ik_weights import PRESETS
from .secondary_objectives import SecondarySettings, NOMINAL_ARM, arm_metrics

CASES = {'stationary': (0., 0., 0.), 'horizontal': (.15, .05, 0.), 'vertical': (0., 0., -.08), 'combined': (.20, .08, -.10)}


def json_default(value):
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(f'Object of type {type(value).__name__} is not JSON serializable')


def native_jacobian_error(kin, state, eps=1e-6):
    """Central difference in native coordinates, without touching live data."""
    mj, model, data = kin.mj, kin.model, kin.data
    probe = mj.MjData(model)
    B, J = kin.basis(state), kin.jacobian(state)
    fd = np.empty_like(J)
    for j in range(9):
        poses = []
        for sign in (-1., 1.):
            probe.qpos[:] = data.qpos
            mj.mj_integratePos(model, probe.qpos, B[:, j], sign*eps)
            mj.mj_forward(model, probe)
            poses.append(kin.pose(probe))
        fd[:, j] = pose_error(poses[0], poses[1])/(2*eps)
    return float(np.max(np.abs(J-fd)))


def run_case(model, robot, offset, settings, duration=15., viewer_enabled=False, whole_body=True, initial_arm=None, rotation_deg=None, min_duration=0.):
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    from ..track_arm import unexpected_contacts
    from ..simulate_mjcf import compute_mimic_errors
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    runtime = DynamicActuatorRuntime(model, data)
    if initial_arm is not None:
        initial_arm = np.asarray(initial_arm, dtype=float)
        if initial_arm.shape != (6,) or not np.isfinite(initial_arm).all() or np.any(initial_arm < robot.joint_limits[:, 0]) or np.any(initial_arm > robot.joint_limits[:, 1]):
            raise ValueError('Initial arm outside URDF limits')
        # Initialization only, before first physics step.
        data.qpos[runtime.arm.qpos_ids[:6]] = initial_arm
        mujoco.mj_forward(model, data)
    dt = model.opt.timestep
    stride = round(settings.dt/dt)
    if stride < 1 or not np.isclose(stride*dt, settings.dt, atol=1e-12, rtol=0):
        raise ValueError('QP period must be integer multiple of physics timestep')
    if not np.isfinite(min_duration) or not 0 <= min_duration < duration:
        raise ValueError('Minimum duration must be nonnegative and less than duration')
    if not np.isfinite(duration) or duration <= .5:
        raise ValueError('Duration must be > 0.5 s')
    home = runtime.state()['q']
    pairs = set(unexpected_contacts(model, data))
    if pairs:
        return dict(passed=False, status='initial_contact', unexpected_contact_pairs=sorted(pairs)), {}
    # Settle physical dynamics before defining the world-frame target.
    for _ in range(round(1./dt)):
        runtime.step(np.zeros(3), home, np.zeros(7))
        st = runtime.state()
        pairs.update(unexpected_contacts(model, data))
        if pairs or st['tilt'] > np.deg2rad(5.):
            return dict(passed=False, status='settle_contact_or_tilt', unexpected_contact_pairs=sorted(pairs)), {}
    controller = DynamicCartesianController(runtime, robot, settings)
    st = runtime.state()
    initial = controller.kin.pose()
    target = initial.copy()
    target[:3, 3] += np.asarray(offset, dtype=float)
    if rotation_deg is not None:
        from scipy.spatial.transform import Rotation
        target[:3, :3] = Rotation.from_rotvec(np.deg2rad(rotation_deg)).as_matrix() @ target[:3, :3]
    jac_error = native_jacobian_error(controller.kin, st)
    if jac_error > 1e-5:
        return dict(passed=False, status='native_jacobian_mismatch', jacobian_error=jac_error), {}
    trace = {k: [] for k in ('time_s', 'tcp_pose', 'error', 'command', 'actual_velocity', 'q_ref', 'q', 'wheel_actual', 'wheel_ref', 'base_pose', 'qp_latency_s', 'reference_correction_rad', 'posture_error_rad', 'log_manipulability', 'arm_sigma_min', 'primary_twist_change', 'secondary_status')}
    def metrics(q):
        m, sigma = arm_metrics(robot, q, settings.orientation_length, settings.secondary.epsilon)
        return float(np.linalg.norm(q-np.asarray(settings.secondary.nominal))), m, sigma
    initial_secondary = metrics(st['q'][:6])
    secondary_counts = Counter()
    peak_primary_change = 0.
    peak_tracking = np.zeros(9)
    sum_tracking = np.zeros(9)
    peak_q_error = peak_joint_violation = peak_tilt = peak_mimic = 0.
    peak_wheel = peak_arm_speed = peak_base_speed = peak_yaw_speed = peak_violation = 0.
    peak_command = np.zeros(4)
    sat_arm, sat_wheel = np.zeros(7), np.zeros(4)
    count = dwell = 0
    status = 'maximum_duration_reached'
    t0 = float(data.time)
    wall = time.monotonic()
    if viewer_enabled:
        from mujoco import viewer as mj_viewer
        context = mj_viewer.launch_passive(model, data)
    else:
        context = nullcontext(None)
    with context as viewer:
        if viewer is not None:
            with viewer.lock():
                viewer.opt.geomgroup[:] = 0
                viewer.opt.geomgroup[1:3] = 1
                viewer.cam.lookat[:] = target[:3, 3]
                viewer.user_scn.ngeom = 1
                mujoco.mjv_initGeom(viewer.user_scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, .025), target[:3, 3].copy(), np.eye(3).ravel(), np.array([.1, .9, .2, .8], dtype=np.float32))
        for _ in range(int(np.floor(duration/settings.dt))):
            if viewer is not None and not viewer.is_running():
                status = 'viewer_closed'; break
            start = time.perf_counter()
            command = controller.command(st, target, whole_body)
            latency = time.perf_counter()-start
            if command.velocity is None:
                status = 'qp_'+command.status; break
            u = command.velocity
            secondary_counts[command.secondary_status] += 1
            peak_primary_change = max(peak_primary_change, command.primary_twist_change)
            peak_violation = max(peak_violation, command.max_violation)
            peak_command = np.maximum(peak_command, [np.linalg.norm(u[:2]), abs(u[2]), np.max(np.abs(u[3:])), np.max(np.abs(runtime.drive.kin.inverse(u[:3])))])
            halted = False
            for j in range(stride):
                controller.execute_substep(command, (j+1)*dt)
                st = runtime.state()
                actual = np.r_[st['base_twist'], st['dq'][:6]]
                err = actual-u
                peak_tracking = np.maximum(peak_tracking, np.abs(err))
                sum_tracking += err**2
                count += 1
                peak_q_error = max(peak_q_error, float(np.max(np.abs(st['q'][:6]-controller.q_ref[:6]))))
                peak_joint_violation = max(peak_joint_violation, float(np.max(np.maximum(0., np.maximum(controller.limits[:, 0]-st['q'][:6], st['q'][:6]-controller.limits[:, 1])))))
                peak_tilt = max(peak_tilt, st['tilt'])
                peak_mimic = max(peak_mimic, float(max(map(abs, compute_mimic_errors(model, data).values()), default=0.)))
                peak_wheel = max(peak_wheel, float(np.max(np.abs(st['wheels']))))
                peak_arm_speed = max(peak_arm_speed, float(np.max(np.abs(st['dq'][:6]))))
                peak_base_speed = max(peak_base_speed, float(np.linalg.norm(st['base_twist'][:2])))
                peak_yaw_speed = max(peak_yaw_speed, abs(float(st['base_twist'][2])))
                arm_tau, wheel_tau = data.ctrl[runtime.arm.actuator_ids], data.ctrl[runtime.drive.aids]
                wb = model.actuator_ctrlrange[runtime.drive.aids]
                sat_arm += (arm_tau <= runtime.arm.ctrl_min+1e-9) | (arm_tau >= runtime.arm.ctrl_max-1e-9)
                sat_wheel += (wheel_tau <= wb[:, 0]+1e-9) | (wheel_tau >= wb[:, 1]-1e-9)
                pairs.update(unexpected_contacts(model, data))
                if pairs or peak_tilt > np.deg2rad(5.) or peak_joint_violation > .001:
                    status = 'unexpected_contact' if pairs else 'state_limit_violation'
                    halted = True; break
            T = controller.kin.pose()
            error = pose_error(T, target)
            values = (float(data.time)-t0, T, error, u, np.r_[st['base_twist'], st['dq'][:6]], controller.q_ref.copy(), st['q'], st['wheels'], runtime.drive.kin.inverse(u[:3]), st['base_pose'], latency, command.reference_correction, *metrics(st['q'][:6]), command.primary_twist_change, command.secondary_status)
            for key, value in zip(trace, values):
                trace[key].append(value)
            if viewer is not None:
                viewer.sync()
                time.sleep(max(0., float(data.time)-t0-(time.monotonic()-wall)))
            if halted:
                break
            close = np.linalg.norm(error[:3]) < .01 and np.linalg.norm(error[3:]) < np.deg2rad(2.)
            slow = np.linalg.norm(st['base_twist'][:2]) < .025 and abs(st['base_twist'][2]) < .05 and np.max(np.abs(st['dq'][:6])) < .03
            dwell = dwell+1 if close and slow else 0
            if dwell*settings.dt >= .5 and float(data.time)-t0 >= min_duration:
                status = 'converged'; break
    if viewer_enabled:
        time.sleep(1.)
    trace = {key: np.asarray(value) for key, value in trace.items()}
    final = pose_error(controller.kin.pose(), target)
    checks = dict(converged=status == 'converged', tcp_position=float(np.linalg.norm(final[:3])) < .01, tcp_orientation=float(np.linalg.norm(final[3:])) < np.deg2rad(2.), no_unexpected_contacts=not pairs, joint_range=peak_joint_violation < .001, base_tilt=peak_tilt < np.deg2rad(5.), mimic=peak_mimic < .005, qp_feasibility=peak_violation <= 1e-7, command_limits=bool(np.all(peak_command <= np.array([settings.max_base_speed, settings.max_yaw_speed, settings.max_arm_speed, runtime.drive.max_wheel_speed])+1e-7)), native_jacobian=jac_error <= 1e-5)
    latency = trace['qp_latency_s']
    latency_stats = dict(mean_ms=float(1000*np.mean(latency)), p95_ms=float(1000*np.percentile(latency, 95)), max_ms=float(1000*np.max(latency)), deadline_miss_fraction=float(np.mean(latency>settings.dt))) if len(latency) else None
    report = dict(passed=all(checks.values()), status=status, checks=checks, elapsed_s=float(data.time)-t0, initial_tcp=initial, target_tcp=target, final_tcp=controller.kin.pose(), final_position_error_m=float(np.linalg.norm(final[:3])), final_orientation_error_deg=float(np.rad2deg(np.linalg.norm(final[3:]))), jacobian_max_fd_error=jac_error, peak_command_limits=dict(zip(('base_m_s', 'yaw_rad_s', 'arm_rad_s', 'wheel_rad_s'), peak_command)), peak_velocity_tracking_error=peak_tracking, velocity_tracking_rmse=np.sqrt(sum_tracking/max(1,count)), peak_arm_reference_error_rad=peak_q_error, peak_actual_arm_speed_rad_s=peak_arm_speed, peak_actual_wheel_speed_rad_s=peak_wheel, peak_actual_base_speed_m_s=peak_base_speed, peak_actual_yaw_speed_rad_s=peak_yaw_speed, peak_joint_violation_rad=peak_joint_violation, peak_tilt_deg=float(np.rad2deg(peak_tilt)), peak_mimic_error_rad=peak_mimic, max_qp_violation=peak_violation, qp_latency=latency_stats, arm_torque_saturation_fraction=sat_arm/max(1,count), wheel_torque_saturation_fraction=sat_wheel/max(1,count), unexpected_contact_pairs=sorted(pairs), physics_steps=count)
    final_secondary = metrics(st['q'][:6])
    labels = ('posture_error_rad', 'log_manipulability', 'arm_sigma_min')
    report['secondary'] = dict(initial=dict(zip(labels, initial_secondary)), final=dict(zip(labels, final_secondary)), statuses=dict(secondary_counts), peak_primary_twist_change=peak_primary_change)
    if settings.secondary.enabled:
        checks['secondary_refined'] = secondary_counts['refined'] > 0
        checks['primary_twist_preserved'] = peak_primary_change <= 1e-7
        report['passed'] = all(checks.values())
    return report, trace


def main():
    import mujoco
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--case', choices=('all', *CASES), default='all')
    p.add_argument('--offset', nargs=3, type=float, help='Override case with custom world-frame displacement')
    p.add_argument('--rotation-deg', nargs=3, type=float, help='World-frame rotation vector, degrees')
    p.add_argument('--initial-arm', nargs=6, type=float)
    p.add_argument('--mode', choices=('whole-body', 'arm'), default='whole-body')
    p.add_argument('--preset', choices=PRESETS, default='balanced')
    p.add_argument('--backend', choices=('osqp', 'scipy'), default='osqp')
    p.add_argument('--duration', type=float, default=15.)
    p.add_argument('--timestep', type=float, default=.0005)
    p.add_argument('--control-dt', type=float, default=.02)
    p.add_argument('--gain', type=float, default=2.)
    p.add_argument('--max-base-speed', type=float, default=.25)
    p.add_argument('--max-yaw-speed', type=float, default=.4)
    p.add_argument('--max-arm-speed', type=float, default=.5)
    p.add_argument('--reference-lead', type=float, default=.06)
    p.add_argument('--viewer', action='store_true')
    p.add_argument('--posture-weight', type=float, default=0.)
    p.add_argument('--manipulability-weight', type=float, default=0.)
    p.add_argument('--nominal-arm', type=float, nargs=6, default=NOMINAL_ARM)
    p.add_argument('--min-duration', type=float, default=0., help='Minimum execution time before convergence')
    args = p.parse_args()
    if not np.isfinite(args.timestep) or not 0 < args.timestep <= .0005 or (args.offset is not None and not np.isfinite(args.offset).all()) or (args.rotation_deg is not None and not np.isfinite(args.rotation_deg).all()):
        p.error('Invalid physics timestep or target')
    model = mujoco.MjModel.from_xml_path(str(args.model))
    model.opt.timestep = args.timestep
    if model.nu != 11:
        p.error('Expected actuated V2 model')
    robot = RobotKinematics(args.urdf)
    secondary = SecondarySettings(posture_weight=args.posture_weight, manipulability_weight=args.manipulability_weight, nominal=tuple(args.nominal_arm))
    settings = CartesianSettings(dt=args.control_dt, gain=args.gain, max_base_speed=args.max_base_speed, max_yaw_speed=args.max_yaw_speed, max_arm_speed=args.max_arm_speed, reference_lead=args.reference_lead, preset=args.preset, backend=args.backend, secondary=secondary)
    cases = {'custom': args.offset} if args.offset is not None else CASES if args.case == 'all' else {args.case: CASES[args.case]}
    args.output.mkdir(parents=True, exist_ok=True)
    results = {}
    for name, offset in cases.items():
        result, trace = run_case(model, robot, offset, settings, args.duration, args.viewer, args.mode == 'whole-body', args.initial_arm, args.rotation_deg, args.min_duration)
        results[name] = result
        if trace:
            np.savez_compressed(args.output/f'{name}.npz', **trace)
        print(f'{name}: {"PASS" if result["passed"] else "FAIL"}; status={result["status"]}; position={result.get("final_position_error_m")} m; orientation={result.get("final_orientation_error_deg")} deg', flush=True)
        print(f'  failed checks={[k for k,v in result.get("checks", {}).items() if not v]}; QP latency={result.get("qp_latency")}; peak tracking error={result.get("peak_velocity_tracking_error")}', flush=True)
        print(f'  secondary={result.get("secondary")}', flush=True)
        report = dict(model=str(args.model), settings=asdict(settings), timestep_s=args.timestep, cases=results, passed=all(r['passed'] for r in results.values()), collision_policy_enforced=False)
        (args.output/'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=json_default)+'\n')
    return 0 if all(r['passed'] for r in results.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())

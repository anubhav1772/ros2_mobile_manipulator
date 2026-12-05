"""Independent flat-floor drive tests; encoder-only odometry versus ground truth."""
import argparse
import json
from pathlib import Path
import mujoco
import numpy as np
from .controller import MecanumController
from .odometry import MecanumOdometry, integrate_se2, wrap_angle
from ..mujoco_controller import JointPDController, home_position
from ..record_mujoco_orbit import initialize_robot
from ..simulate_mjcf import compute_mimic_errors
from ..track_arm import unexpected_contacts

CASES = {'stationary': [0, 0, 0], 'forward': [.3, 0, 0], 'backward': [-.3, 0, 0], 'left': [0, .3, 0], 'right': [0, -.3, 0], 'yaw_ccw': [0, 0, .5], 'yaw_cw': [0, 0, -.5], 'combined': [.2, .15, .3]}


def ground_truth(model, data):
    root = data.joint('root_joint').qpos
    w, x, y, z = root[3:7]
    yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return np.array([root[0], root[1], yaw])


def case(model, name):
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    drive = MecanumController(model)
    arm = JointPDController(model, gravity_compensation=True)
    home = home_position(model)
    arm.set_target(home)
    dt = model.opt.timestep
    # Settle under the new contact model before resetting odometry.
    for _ in range(round(1./dt)):
        drive.step(data, np.zeros(3), arm)
    mujoco.mj_forward(model, data)
    start = ground_truth(model, data)
    odom = MecanumOdometry(drive.kin)
    odom.reset(drive.wheel_positions(data), start)
    desired = np.asarray(CASES[name], dtype=float)
    cmd_pose = start.copy()
    max_arm = max_tilt = max_mimic = max_odom_xy = max_odom_yaw = max_power = 0.
    pairs = set()
    targets, actuals, gt_twists, slips, loads = [], [], [], [], []
    saturated, steps = 0, round(6./dt)
    sample_stride = max(1, round(.02/dt))
    base_bid = model.body('base_link').id
    trace = []
    for i in range(steps):
        t = i*dt
        # Smooth rise 0-1 s, hold 1-4 s, ramp down 4-5 s, stop 5-6 s.
        u = min(1., max(0., t), max(0., 5.-t))
        factor = u*u*(3.-2.*u)
        cmd = desired * factor
        target, torque, load, slip, power = drive.step(data, cmd, arm)
        pose, twist = odom.update(drive.wheel_positions(data), dt)
        cmd_pose = integrate_se2(cmd_pose, drive.kin.forward(target)*dt)
        truth = ground_truth(model, data)
        xy = float(np.linalg.norm(pose[:2]-truth[:2]))
        yaw_error = abs(float(wrap_angle(pose[2]-truth[2])))
        max_odom_xy, max_odom_yaw = max(max_odom_xy, xy), max(max_odom_yaw, yaw_error)
        max_power = max(max_power, float(power))
        lim = model.actuator_ctrlrange[drive.aids]
        saturated += int(np.any((torque <= lim[:, 0]+1e-9) | (torque >= lim[:, 1]-1e-9)))
        q, _ = arm.get_joint_state(data)
        max_arm = max(max_arm, float(np.max(np.abs(q[:6]-home[:6]))))
        max_mimic = max(max_mimic, float(max(map(abs, compute_mimic_errors(model, data).values()), default=0.)))
        # Refresh kinematics and collision diagnostics for the integrated state.
        mujoco.mj_forward(model, data)
        max_tilt = max(max_tilt, float(np.rad2deg(np.arccos(np.clip(data.xmat[base_bid].reshape(3,3)[2,2], -1, 1)))))
        pairs.update(unexpected_contacts(model, data))
        if 2. <= t < 4. and i % sample_stride == 0:
            vel = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, base_bid, vel, 0)
            cy, sy = np.cos(truth[2]), np.sin(truth[2])
            # mj_objectVelocity linear component is at body frame origin for xbody;
            # use free-joint world translation rates for base origin instead.
            v = data.joint('root_joint').qvel[:3]
            gt_twists.append([cy*v[0]+sy*v[1], -sy*v[0]+cy*v[1], vel[2]])
            targets.append(target); actuals.append(drive.wheel_rates(data)); slips.append(slip); loads.append(load)
        if i % sample_stride == 0:
            trace.append(np.r_[t+dt, cmd, target, drive.wheel_rates(data), truth, pose, load, slip])
    targets, actuals, gt_twists = map(np.asarray, (targets, actuals, gt_twists))
    wheel_rmse = float(np.sqrt(np.mean((actuals-targets)**2)))
    truth_mean = gt_twists.mean(axis=0)
    twist_rmse = np.sqrt(np.mean((gt_twists-desired)**2, axis=0))
    final_xy = float(np.linalg.norm(odom.pose[:2]-truth[:2]))
    final_yaw = abs(float(wrap_angle(odom.pose[2]-truth[2])))
    # Provisional flat-floor engineering gates, not hardware specs.
    checks = dict(wheel_tracking=wheel_rmse < .6, linear_tracking=bool(np.max(twist_rmse[:2]) < .07), yaw_tracking=bool(twist_rmse[2] < .10), odometry_xy=max_odom_xy < .20, odometry_yaw=max_odom_yaw < .20, arm_hold=max_arm < .05, mimic=max_mimic < .005, tilt=max_tilt < 5., no_unexpected_contacts=not pairs, dissipative_traction=max_power < 1e-8, loaded_wheels=bool(np.min(np.mean(loads, axis=0)) > 1.))
    row = dict(command=desired.tolist(), mean_ground_truth_twist=truth_mean.tolist(), body_twist_rmse=twist_rmse.tolist(), wheel_rmse_rad_s=wheel_rmse, mean_abs_slip_m_s=np.mean(slips, axis=0).tolist(), mean_normal_load_n=np.mean(loads, axis=0).tolist(), max_positive_traction_power_w=max_power, saturation_fraction=saturated/steps, ground_truth_pose=truth.tolist(), encoder_pose=odom.pose.tolist(), ideal_command_pose=cmd_pose.tolist(), final_odom_xy_error_m=final_xy, final_odom_yaw_error_rad=final_yaw, max_odom_xy_error_m=max_odom_xy, max_odom_yaw_error_rad=max_odom_yaw, peak_arm_error_rad=max_arm, peak_mimic_error_rad=max_mimic, max_base_tilt_deg=max_tilt, unexpected_contact_pairs=sorted(pairs), checks=checks, passed=all(checks.values()))
    return row, np.asarray(trace)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--case', choices=['all', *CASES], default='all')
    p.add_argument('--timestep', type=float, default=.0005)
    args = p.parse_args()
    if not 0 < args.timestep <= .0005 or not np.isfinite(args.timestep):
        p.error('Use a positive timestep <= 0.0005 s for explicit traction')
    model = mujoco.MjModel.from_xml_path(str(args.model))
    model.opt.timestep = args.timestep
    if model.nu != 11:
        raise ValueError('Expected 11 actuators')
    args.output.mkdir(parents=True, exist_ok=True)
    report = {}
    for name in CASES if args.case == 'all' else [args.case]:
        row, trace = case(model, name)
        report[name] = row
        np.savez_compressed(args.output / f'{name}.npz', trace=trace, columns=np.array(['t','cmd_vx','cmd_vy','cmd_wz', *[f'target_{i}' for i in range(4)], *[f'wheel_{i}' for i in range(4)], 'gt_x','gt_y','gt_yaw','odom_x','odom_y','odom_yaw', *[f'load_{i}' for i in range(4)], *[f'slip_{i}' for i in range(4)]]))
        print(f'{name}: {"PASS" if row["passed"] else "FAIL"} | wheel RMSE={row["wheel_rmse_rad_s"]:.4f} | odom XY={row["max_odom_xy_error_m"]:.4f} m', flush=True)
        (args.output/'metrics.json').write_text(json.dumps(dict(model=str(args.model), cases=report, passed=all(r['passed'] for r in report.values())), indent=2, allow_nan=False)+'\n')
    raise SystemExit(0 if all(r['passed'] for r in report.values()) else 1)


if __name__ == '__main__':
    main()

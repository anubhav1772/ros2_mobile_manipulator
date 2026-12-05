"""Validate coordinated, unloaded UR5 joint tracking on the passive Ridgeback base."""

import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import time

import mujoco
import numpy as np

if __package__:
    from .mujoco_controller import JointPDController, DEFAULT_POSITION, JOINT_NAMES, home_position
else:
    from mujoco_controller import JointPDController, DEFAULT_POSITION, JOINT_NAMES, home_position
if __package__:
    from .record_mujoco_orbit import initialize_robot
else:
    from record_mujoco_orbit import initialize_robot
if __package__:
    from .simulate_mjcf import compute_mimic_errors, simulation_step
else:
    from simulate_mjcf import compute_mimic_errors, simulation_step
if __package__:
    from .trajectory_generator import quintic_trajectory, minimum_quintic_duration
else:
    from trajectory_generator import quintic_trajectory, minimum_quintic_duration
if __package__:
    from .track_gripper import configure_viewer
else:
    from track_gripper import configure_viewer


HOME = DEFAULT_POSITION.copy()
GOAL = np.array([0.3, -1.0, -0.8, -1.2, 0.3, 0.2, 0.7929])
SPEED_LIMITS = np.array([np.pi] * 6 + [0.5])  # portable URDF, rad/s
MOVE_DURATION = 4.0
TOTAL_DURATION = 13.0
WHEEL_BODIES = {"front_left_wheel_link", "front_right_wheel_link", "rear_left_wheel_link", "rear_right_wheel_link"}


def arm_reference(t, goal=GOAL, home=HOME):
    """Home [0,1], move [1,5], hold [5,7], return [7,11], hold [11,13]."""
    if t < 7.0:
        return quintic_trajectory(home, goal, t - 1.0, MOVE_DURATION)
    return quintic_trajectory(goal, home, t - 7.0, MOVE_DURATION)


def unexpected_contacts(model, data):
    pairs = set()
    for contact in data.contact:
        if contact.geom1 < 0 or contact.geom2 < 0:
            continue
        b1, b2 = int(model.geom_bodyid[contact.geom1]), int(model.geom_bodyid[contact.geom2])
        if (b1 == 0 and model.body(b2).name in WHEEL_BODIES) or (b2 == 0 and model.body(b1).name in WHEEL_BODIES):
            continue
        pairs.add(tuple(sorted((model.body(b1).name, model.body(b2).name))))
    return pairs


def preflight(model, controller, goal, home):
    """Sample reference poses with a stationary base; not a continuous collision proof."""
    probe = mujoco.MjData(model)
    initialize_robot(model, probe)
    pairs = set()
    for t in np.linspace(0.0, MOVE_DURATION, 201):
        q, _, _ = quintic_trajectory(home, goal, t, MOVE_DURATION)
        probe.qpos[controller.qpos_ids[:6]] = q[:6]
        mujoco.mj_forward(model, probe)
        pairs.update(unexpected_contacts(model, probe))
    return sorted(pairs)


def run(model_path, timestep=0.0005, show_viewer=False, goal=None, trajectory_path=None, controller_mode="pd"):
    model = mujoco.MjModel.from_xml_path(str(model_path))
    model.opt.timestep = timestep
    data = mujoco.MjData(model)
    if model.nu != 7 or model.neq != 5:
        raise ValueError(f"Expected 7 actuators and 5 equality constraints, got {model.nu} and {model.neq}")
    if controller_mode not in ("pd", "pd_gravity"):
        raise ValueError(f"Unsupported controller mode: {controller_mode}")
    controller = JointPDController(model, gravity_compensation=(controller_mode == "pd_gravity"))
    initialize_robot(model, data)
    home = home_position(model)
    if goal is None:
        goal = GOAL.copy()
        # Preserve the historical 0.3 rad relative pan displacement.
        goal[0] += home[0] - HOME[0]
    goal = np.asarray(goal, dtype=float)
    if goal.shape != (7,) or not np.all(np.isfinite(goal)) or goal[-1] != home[-1]:
        raise ValueError("Goal must contain seven finite joint positions, with gripper fixed at home")
    limited = model.jnt_limited[controller.joint_ids].astype(bool)
    lower, upper = model.jnt_range[controller.joint_ids].T
    for pose in (home, goal):
        if np.any((pose[limited] < lower[limited]) | (pose[limited] > upper[limited])):
            raise ValueError("Reference endpoint is outside a joint range")
    minimum_duration = minimum_quintic_duration(home, goal, SPEED_LIMITS)
    if MOVE_DURATION < minimum_duration:
        raise ValueError(f"Move duration must be >= {minimum_duration:.4f} s")
    print(f"Controller mode: {controller_mode}")
    print(f"Home: {home}\nGoal: {goal}")
    print(f"Minimum move duration: {minimum_duration:.4f} s; using {MOVE_DURATION:.1f} s")
    print(f"Mimic solref: {model.eq_solref.tolist()}\nPhysics timestep: {model.opt.timestep:g} s")
    preflight_pairs = preflight(model, controller, goal, home)
    print(f"Reference collision preflight (201 poses): {preflight_pairs or 'clear'}")
    if preflight_pairs:
        return dict(completed=False, preflight_contact_pairs=preflight_pairs, checks={"reference_collision_free": False}, passed=False)

    base_start = data.joint("root_joint").qpos[:3].copy()
    peak_error, sum_squared_error = np.zeros(7), np.zeros(7)
    peak_speed, peak_ref_speed, peak_torque = np.zeros(7), np.zeros(7), np.zeros(7)
    peak_limit_violation, saturation_count = np.zeros(7), np.zeros(7, dtype=int)
    max_mimic = max_base_xy = max_base_tilt = max_base_z_change = 0.0
    samples = control_steps = 0
    pairs, checkpoints = set(), {}
    trace = {key: [] for key in ("time", "q_des", "dq_des", "q", "dq",
                           "torque_command", "base_pose", "mimic_error",
                           "contact_count", "gravity_torque")}
    steps = int(np.ceil(TOTAL_DURATION / timestep - 1e-10))
    render_stride = max(1, round(0.02 / timestep))
    next_log, completed = 0.0, False
    if show_viewer:
        from mujoco import viewer as mj_viewer
        context = mj_viewer.launch_passive(model, data)
    else:
        context = nullcontext(None)

    with context as viewer:
        if viewer is not None:
            configure_viewer(model, viewer)
        start_wall = time.perf_counter()
        for step in range(steps + 1):
            if viewer is not None and not viewer.is_running():
                break
            t = float(data.time)
            q_des, dq_des, _ = arm_reference(t, goal, home)
            controller.set_target(q_des, dq_des)
            mujoco.mj_forward(model, data)
            q, dq = controller.get_joint_state(data)
            torque = controller.compute_torques(data)
            base = data.joint("root_joint").qpos.copy()
            if not all(np.all(np.isfinite(x)) for x in (q, dq, torque, base)):
                raise RuntimeError("Non-finite tracking state or command")
            error = q_des - q
            mimic = max((abs(e) for e in compute_mimic_errors(model, data).values()), default=0.0)
            peak_error = np.maximum(peak_error, np.abs(error))
            sum_squared_error += error**2
            peak_speed = np.maximum(peak_speed, np.abs(dq))
            peak_ref_speed = np.maximum(peak_ref_speed, np.abs(dq_des))
            violation = np.where(limited, np.maximum(0.0, np.maximum(lower - q, q - upper)), 0.0)
            peak_limit_violation = np.maximum(peak_limit_violation, violation)
            max_mimic = max(max_mimic, mimic)
            max_base_xy = max(max_base_xy, np.linalg.norm(base[:2] - base_start[:2]))
            max_base_z_change = max(max_base_z_change, abs(base[2] - base_start[2]))
            # Free-joint quaternion is wxyz; angle between base and world vertical.
            tilt = np.arccos(np.clip(1.0 - 2.0 * (base[4]**2 + base[5]**2), -1.0, 1.0))
            max_base_tilt = max(max_base_tilt, tilt)
            current_pairs = unexpected_contacts(model, data)
            pairs.update(current_pairs)
            samples += 1
            for label, checkpoint in (("target", 7.0), ("home", TOTAL_DURATION)):
                if label not in checkpoints and t >= checkpoint - 1e-9:
                    checkpoints[label] = dict(time_s=t, q_rad=q.tolist(), error_rad=error.tolist(), velocity_rad_s=dq.tolist())
            if trajectory_path is not None:
                values = (t, q_des, dq_des, q, dq, torque, base, mimic, data.ncon, controller.last_gravity_torque.copy())
                for key, value in zip(trace, values):
                    trace[key].append(value)
            if t >= next_log - 1e-9:
                print(f"t={t:5.2f} | arm error={np.max(np.abs(error[:6])):.5f} rad | "
                      f"peak arm torque={np.max(np.abs(torque[:6])):.3f} Nm | "
                      f"base xy={np.linalg.norm(base[:2] - base_start[:2]):.5f} m | mimic={mimic:.3e} | contacts={data.ncon}")

                pd_torque = controller.kp * error + controller.kd * (dq_des - dq)

                print(f"  tau_pd={np.round(pd_torque[:6], 3)}")
                print(f"  tau_g ={np.round(controller.last_gravity_torque[:6], 3)}")
                # print(f"  tau   ={np.round(torque[:6], 3)}")

                print(f"  q_des={np.round(q_des[:6], 4)}\n  q    ={np.round(q[:6], 4)}\n  tau  ={np.round(torque[:6], 3)}")
                # print(f"  tau_g={np.round(controller.last_gravity_torque[:6], 3)}")
                next_log += 1.0
            if viewer is not None and (step % render_stride == 0 or step == steps or current_pairs):
                viewer.sync()
                remaining = t - (time.perf_counter() - start_wall)
                if remaining > 0:
                    time.sleep(remaining)
            if current_pairs:
                print(f"Stopping on unexpected contact at t={t:.4f}: {sorted(current_pairs)}")
                break
            if step == steps:
                completed = True
                break
            simulation_step(model, data, controller)
            peak_torque = np.maximum(peak_torque, np.abs(torque))
            saturation_count += (torque <= controller.ctrl_min + 1e-9) | (torque >= controller.ctrl_max - 1e-9)
            control_steps += 1

    if show_viewer:
        time.sleep(1.0)  # same cleanup workaround as track_gripper.py
    if samples == 0:
        raise RuntimeError("No trajectory samples collected")
    if trajectory_path is not None:
        trajectory_path = Path(trajectory_path)
        trajectory_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(trajectory_path, **{key: np.asarray(value) for key, value in trace.items()}, joint_names=np.asarray(JOINT_NAMES))

    rmse = np.sqrt(sum_squared_error / samples)
    saturation_fraction = saturation_count / max(1, control_steps)
    settled = all(label in checkpoints and np.max(np.abs(checkpoints[label]["error_rad"][:6])) < 0.02 for label in ("target", "home"))
    settled_speed = all(label in checkpoints and np.max(np.abs(checkpoints[label]["velocity_rad_s"][:6])) < 0.03 for label in ("target", "home"))
    checks = dict(completed=completed, reference_collision_free=True, no_unexpected_contacts=not pairs,
                  arm_peak_tracking=bool(np.max(peak_error[:6]) < 0.05), arm_settled_tracking=bool(settled), arm_settled_speed=bool(settled_speed),
                  gripper_tracking=bool(peak_error[-1] < 0.005), mimic_residual=bool(max_mimic < 0.005),
                  reference_speed=bool(np.all(peak_ref_speed <= SPEED_LIMITS + 1e-9)), actual_speed=bool(np.all(peak_speed <= SPEED_LIMITS + 1e-9)),
                  no_torque_saturation=bool(np.all(saturation_count == 0)), joint_range=bool(np.max(peak_limit_violation) < 0.001),
                  base_tilt=bool(max_base_tilt < np.deg2rad(5.0)))
    joint_metrics = {name: dict(rmse_rad=float(rmse[i]), max_error_rad=float(peak_error[i]),
                                max_reference_speed_rad_s=float(peak_ref_speed[i]), max_actual_speed_rad_s=float(peak_speed[i]),
                                max_command_torque_nm=float(peak_torque[i]), torque_saturation_fraction=float(saturation_fraction[i]),
                                max_joint_limit_violation_rad=float(peak_limit_violation[i])) for i, name in enumerate(JOINT_NAMES)}

    if preflight_pairs:
        return dict(controller_mode=controller_mode, completed=False,
                    preflight_contact_pairs=preflight_pairs,
                    checks={"reference_collision_free": False}, passed=False)

    return dict(model=str(model_path), controller_mode=controller_mode, timestep_s=timestep, goal_rad=goal.tolist(), kp=controller.kp.tolist(), kd=controller.kd.tolist(),
                completed=completed, elapsed_simulation_time_s=float(data.time), samples=samples, control_steps=control_steps,
                joint_metrics=joint_metrics, max_arm_error_rad=float(np.max(peak_error[:6])), max_gripper_error_rad=float(peak_error[-1]),
                max_mimic_error_rad=float(max_mimic), max_base_xy_displacement_m=float(max_base_xy),
                final_base_xy_displacement_m=float(np.linalg.norm(data.joint("root_joint").qpos[:2] - base_start[:2])),
                max_base_z_change_m=float(max_base_z_change), max_base_tilt_deg=float(np.rad2deg(max_base_tilt)),
                checkpoints=checkpoints, preflight_contact_pairs=preflight_pairs, unexpected_contact_pairs=sorted(pairs), checks=checks, passed=all(checks.values()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--timestep", type=float, default=0.0005)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--goal", type=float, nargs=6, metavar="RAD", help="Optional six-joint arm target; gripper stays closed")
    parser.add_argument("--output", type=Path, help="Optional JSON report")
    parser.add_argument("--trajectory", type=Path, help="Optional NPZ trajectory (use .npz suffix)")
    parser.add_argument("--controller", choices=["pd", "pd_gravity"], default="pd", help="Joint controller mode")
    args = parser.parse_args()
    if not np.isfinite(args.timestep) or args.timestep <= 0:
        parser.error("Timestep must be positive and finite")
    if args.trajectory is not None and args.trajectory.suffix != ".npz":
        parser.error("Trajectory path must end in .npz")
    goal = None if args.goal is None else np.array([*args.goal, HOME[-1]])
    metrics = run(args.model, args.timestep, args.viewer, goal, args.trajectory, args.controller)
    report = json.dumps(metrics, indent=2, allow_nan=False)
    print("\nCoordinated arm validation:\n" + report)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(report + "\n")
    raise SystemExit(0 if metrics["passed"] else 1)


if __name__ == "__main__":
    main()

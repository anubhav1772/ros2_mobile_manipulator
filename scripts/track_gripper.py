"""Validate a free-space Robotiq open/close cycle using the existing PD controller."""

import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import time

import mujoco
import numpy as np

if __package__:
    from .mujoco_controller import JointPDController, DEFAULT_POSITION, home_position
else:
    from mujoco_controller import JointPDController, DEFAULT_POSITION, home_position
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


OPEN = 0.05
CLOSED = float(DEFAULT_POSITION[-1])
VELOCITY_LIMIT = 0.5  # URDF gripper master joint limit, rad/s
MOVE_DURATION = 3.0
TOTAL_DURATION = 10.0


def gripper_reference(t, home=DEFAULT_POSITION):
    """Hold [0,1], open [1,4], hold [4,5], close [5,8], hold [8,10]."""
    q, dq, ddq = home.copy(), np.zeros_like(home), np.zeros_like(home)
    if t < 5.0:
        q[-1], dq[-1], ddq[-1] = quintic_trajectory(CLOSED, OPEN, t - 1.0, MOVE_DURATION)
    else:
        q[-1], dq[-1], ddq[-1] = quintic_trajectory(OPEN, CLOSED, t - 5.0, MOVE_DURATION)
    return q, dq, ddq


def internal_contacts(model, data):
    pairs = set()
    for contact in data.contact:
        if contact.geom1 < 0 or contact.geom2 < 0:
            continue
        b1, b2 = model.geom_bodyid[contact.geom1], model.geom_bodyid[contact.geom2]
        if b1 != 0 and b2 != 0:
            names = (model.body(int(b1)).name, model.body(int(b2)).name)
            pairs.add(tuple(sorted(names)))
    return pairs


def configure_viewer(model, viewer):
    with viewer.lock():
        viewer.opt.geomgroup[:] = 0
        if np.any(model.geom_group == 1):
            viewer.opt.geomgroup[1] = 1
            viewer.opt.geomgroup[2] = 1
        else:
            viewer.opt.geomgroup[0] = 1
            viewer.opt.geomgroup[2] = 1
        viewer.cam.lookat[:] = [0, 0, 0.65]
        viewer.cam.distance = 2.5
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -20


def run(model_path, timestep=0.0005, show_viewer=False):
    model = mujoco.MjModel.from_xml_path(str(model_path))
    model.opt.timestep = timestep
    data = mujoco.MjData(model)
    controller = JointPDController(model)
    initialize_robot(model, data)
    home = home_position(model)

    if model.nu != 7 or model.neq != 5:
        raise ValueError(f"Expected 7 actuators and 5 equality constraints, got {model.nu} and {model.neq}")
    minimum_duration = minimum_quintic_duration(CLOSED, OPEN, VELOCITY_LIMIT)
    if MOVE_DURATION < minimum_duration:
        raise ValueError(f"Move duration must be >= {minimum_duration:.4f} s")
    master_id = int(controller.joint_ids[-1])
    lower, upper = model.jnt_range[master_id]
    if not lower <= OPEN <= CLOSED <= upper:
        raise ValueError("Gripper reference is outside the model joint range")

    print(f"Gripper reference: {CLOSED:.4f} -> {OPEN:.4f} -> {CLOSED:.4f} rad")
    print(f"Minimum move duration: {minimum_duration:.4f} s; using {MOVE_DURATION:.1f} s")
    print(f"Mimic solref: {model.eq_solref.tolist()}")
    print(f"Physics timestep: {model.opt.timestep:g} s")

    metrics = dict(gripper_rmse_rad=0.0, max_gripper_error_rad=0.0, max_arm_error_rad=0.0,
                   max_mimic_error_rad=0.0, max_reference_speed_rad_s=0.0, max_actual_speed_rad_s=0.0,
                   max_gripper_torque_nm=0.0, max_base_xy_displacement_m=0.0, max_joint_limit_violation_rad=0.0)
    base_start = data.joint("root_joint").qpos[:2].copy()
    unexpected_pairs = set()
    samples = saturated = 0
    checkpoints = {}
    next_log = 0.0
    steps = int(np.ceil(TOTAL_DURATION / timestep))
    render_stride = max(1, round(0.02 / timestep))
    completed = False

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
            q_des, dq_des, _ = gripper_reference(t, home)
            controller.set_target(q_des, dq_des)
            # Refresh contacts and derived quantities at the sampled state.
            mujoco.mj_forward(model, data)
            q, dq = controller.get_joint_state(data)
            torque = controller.compute_torques(data)
            if not all(np.all(np.isfinite(x)) for x in (q, dq, torque)):
                raise RuntimeError("Non-finite tracking state or command")
            error = q_des - q
            mimic = max((abs(e) for e in compute_mimic_errors(model, data).values()), default=0.0)
            displacement = np.linalg.norm(data.joint("root_joint").qpos[:2] - base_start)
            metrics["gripper_rmse_rad"] += float(error[-1] ** 2)
            values = dict(max_gripper_error_rad=abs(error[-1]), max_arm_error_rad=np.max(np.abs(error[:6])),
                          max_mimic_error_rad=mimic, max_reference_speed_rad_s=abs(dq_des[-1]),
                          max_actual_speed_rad_s=abs(dq[-1]), max_gripper_torque_nm=abs(torque[-1]),
                          max_base_xy_displacement_m=displacement,
                          max_joint_limit_violation_rad=max(0.0, lower - q[-1], q[-1] - upper))
            for key, value in values.items():
                metrics[key] = max(metrics[key], float(value))
            unexpected_pairs.update(internal_contacts(model, data))
            for label, checkpoint in (("open", 5.0), ("closed", TOTAL_DURATION)):
                if label not in checkpoints and t >= checkpoint - 1e-9:
                    checkpoints[label] = dict(time_s=t, position_rad=float(q[-1]), error_rad=float(error[-1]), velocity_rad_s=float(dq[-1]))
            if t >= next_log - 1e-9:
                print(f"t={t:5.2f} | q_des={q_des[-1]:.5f} | q={q[-1]:.5f} | error={error[-1]:+.3e} | "
                      f"dq={dq[-1]:+.4f} | mimic={mimic:.3e} | tau={torque[-1]:+.4f} | contacts={data.ncon}")
                next_log += 1.0
            samples += 1
            if step < steps:
                saturated += int(torque[-1] <= controller.ctrl_min[-1] + 1e-9 or torque[-1] >= controller.ctrl_max[-1] - 1e-9)
            if viewer is not None and (step % render_stride == 0 or step == steps):
                viewer.sync()
                remaining = t - (time.perf_counter() - start_wall)
                if remaining > 0:
                    time.sleep(remaining)
            if step == steps:
                completed = True
                break

            simulation_step(model, data, controller)

    # Allow the passive viewer thread to release rendering resources.
    if show_viewer:
        time.sleep(1.0)

    if samples == 0:
        raise RuntimeError("No trajectory samples collected")
    metrics["gripper_rmse_rad"] = float(np.sqrt(metrics["gripper_rmse_rad"] / samples))
    metrics["gripper_saturation_fraction"] = saturated / max(1, samples - int(completed))
    metrics["completed"] = completed
    metrics["elapsed_simulation_time_s"] = float(data.time)
    metrics["checkpoints"] = checkpoints
    metrics["internal_contact_pairs"] = sorted(unexpected_pairs)
    # Provisional free-space acceptance criteria; actual speed is diagnostic, not enforced by motor.
    metrics["checks"] = dict(completed=completed,
        gripper_peak_error=metrics["max_gripper_error_rad"] < 0.02,
        gripper_settled_error=all(label in checkpoints and abs(checkpoints[label]["error_rad"]) < 0.005 for label in ("open", "closed")),
        arm_tracking=metrics["max_arm_error_rad"] < 0.01,
        mimic_residual=metrics["max_mimic_error_rad"] < 0.005,
        reference_speed=metrics["max_reference_speed_rad_s"] <= VELOCITY_LIMIT + 1e-9,
        actual_speed=metrics["max_actual_speed_rad_s"] <= VELOCITY_LIMIT + 1e-9,
        no_internal_contacts=not unexpected_pairs,
        no_gripper_saturation=saturated == 0,
        base_displacement=metrics["max_base_xy_displacement_m"] < 0.005,
        master_joint_range=metrics["max_joint_limit_violation_rad"] < 0.001)
    metrics["passed"] = all(metrics["checks"].values())
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--timestep", type=float, default=0.0005)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--output", type=Path, help="Optional JSON metrics output")
    args = parser.parse_args()
    if not np.isfinite(args.timestep) or args.timestep <= 0:
        parser.error("Timestep must be positive and finite")
    metrics = run(args.model, args.timestep, args.viewer)
    report = json.dumps(metrics, indent=2)
    print("\nTrajectory validation:\n" + report)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(report + "\n")
    raise SystemExit(0 if metrics["passed"] else 1)


if __name__ == "__main__":
    main()

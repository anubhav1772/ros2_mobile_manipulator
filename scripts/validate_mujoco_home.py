"""Stationary, unloaded home-pose dynamics regression with arm gravity compensation."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from mujoco_controller import JointPDController, home_position
from record_mujoco_orbit import initialize_robot
from simulate_mjcf import compute_mimic_errors, simulation_step
from track_arm import unexpected_contacts


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--duration", type=float, default=10.)
    p.add_argument("--timestep", type=float, default=0.0005)
    args = p.parse_args()
    if args.timestep <= 0 or args.duration <= 0:
        p.error("Duration and timestep must be positive")
    model = mujoco.MjModel.from_xml_path(str(args.model))
    model.opt.timestep = args.timestep
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    controller = JointPDController(model, gravity_compensation=True)
    home = home_position(model)
    controller.set_target(home)
    q, _ = controller.get_joint_state(data)
    initialized = bool(np.allclose(q, home, atol=1e-10, rtol=0))
    base_start = data.joint("root_joint").qpos[:3].copy()
    bid = model.body("base_link").id
    peak_arm = peak_gripper = peak_mimic = peak_xy = peak_z = peak_tilt = 0.
    pairs = set()
    saturated = 0
    steps = int(np.ceil(args.duration/args.timestep))
    error = None
    try:
        for _ in range(steps):
            torque = simulation_step(model, data, controller)
            # mj_step advances state; recompute positions before contact/frame diagnostics.
            mujoco.mj_forward(model, data)
            q, dq = controller.get_joint_state(data)
            base = data.joint("root_joint").qpos
            peak_arm = max(peak_arm, float(np.max(np.abs(q[:6]-home[:6]))))
            peak_gripper = max(peak_gripper, abs(float(q[-1]-home[-1])))
            peak_mimic = max(peak_mimic, float(max(map(abs, compute_mimic_errors(model, data).values()), default=0.)))
            peak_xy = max(peak_xy, float(np.linalg.norm(base[:2]-base_start[:2])))
            peak_z = max(peak_z, abs(float(base[2]-base_start[2])))
            peak_tilt = max(peak_tilt, float(np.rad2deg(np.arccos(np.clip(data.xmat[bid].reshape(3, 3)[2, 2], -1., 1.)))))
            pairs.update(unexpected_contacts(model, data))
            saturated += int(np.any((torque <= controller.ctrl_min + 1e-9) | (torque >= controller.ctrl_max - 1e-9)))
    except RuntimeError as exc:
        error = str(exc)
    checks = dict(initialized_at_reference=initialized, completed=error is None and data.time >= args.duration-args.timestep/2,
                  arm_tracking=peak_arm < 0.01, gripper_tracking=peak_gripper < 0.005,
                  mimic_residual=peak_mimic < 0.005, base_xy_drift=peak_xy < 0.01, base_z_change=peak_z < 0.01,
                  base_tilt=peak_tilt < 5., no_unexpected_contacts=not pairs, no_torque_saturation=saturated == 0)
    report = dict(model=str(args.model), timestep_s=args.timestep, home_rad=home.tolist(), simulated_time_s=float(data.time),
                  peak_arm_error_rad=peak_arm, peak_gripper_error_rad=peak_gripper, peak_mimic_error_rad=peak_mimic,
                  max_base_xy_displacement_m=peak_xy, max_base_z_change_m=peak_z, max_base_tilt_deg=peak_tilt,
                  saturated_steps=saturated, unexpected_contact_pairs=sorted(pairs), error=error,
                  checks=checks, passed=all(checks.values()))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(report, indent=2, allow_nan=False)
    args.output.write_text(text+"\n")
    print(text)
    raise SystemExit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()

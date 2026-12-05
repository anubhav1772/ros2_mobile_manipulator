import argparse
import time

import mujoco
import numpy as np

if __package__:
    from .mujoco_controller import JointPDController
else:
    from mujoco_controller import JointPDController
if __package__:
    from .record_mujoco_orbit import initialize_robot
else:
    from record_mujoco_orbit import initialize_robot


def print_actuator_info(model):

    print("\nActuator configuration:")

    for i in range(model.nu):

        actuator_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)

        joint_id = model.actuator_trnid[i, 0]
        joint_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)

        print(
            f"{i:02d}: {actuator_name:25s} "
            f"joint={joint_name:35s} "
            f"ctrlrange={model.actuator_ctrlrange[i]}"
        )


def print_initial_contacts(model, data):

    print(f"\nInitial contacts: {data.ncon}")

    for i in range(data.ncon):

        contact = data.contact[i]

        body1 = model.geom_bodyid[contact.geom1]
        body2 = model.geom_bodyid[contact.geom2]

        name1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body1)
        name2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body2)

        print(f"  {name1} <-> {name2}, distance={contact.dist:.6f} m")


def print_state(data, controller, torques):

    joint_pos, joint_vel = controller.get_joint_state(data)
    pos_error = controller.target_pos - joint_pos

    mimic_errors = compute_mimic_errors(controller.model, data)
    max_mimic_error = max((abs(error) for error in mimic_errors.values()), default=0.0)

    print(f"Maximum mimic constraint error: {max_mimic_error:.6e} rad")
    for name, error in mimic_errors.items():
        print(f"  {name:45s}: {error:+.6e} rad")

    print(f"\nSimulation time: {data.time:.2f} s")
    print(f"Joint positions: {np.round(joint_pos, 4)}")
    print(f"Joint velocities: {np.round(joint_vel, 4)}")
    print(f"Position errors: {np.round(pos_error, 4)}")
    print(f"Command torques: {np.round(torques, 3)}")
    print(f"Max arm error: {np.max(np.abs(pos_error[:6])):.4f} rad")
    print(f"Gripper error: {pos_error[-1]:.4f} rad")
    print(f"Base position: {np.round(data.joint('root_joint').qpos[:3], 4)}")
    print(f"Contacts: {data.ncon}")


def simulation_step(model, data, controller):

    previous_time = data.time

    torques = controller.apply(data)

    mujoco.mj_step(model, data)

    if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
        raise RuntimeError("Non-finite simulation state detected")

    if data.time <= previous_time:
        raise RuntimeError("Simulation time reset or failed to advance")

    return torques


def run_headless(model, data, controller, duration):

    next_log_time = 1.0

    while data.time < duration:

        torques = simulation_step(model, data, controller)

        if data.time >= next_log_time:

            print_state(data, controller, torques)

            next_log_time += 1.0

def compute_mimic_errors(model, data):

    errors = {}

    for i in range(model.neq):

        if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT:
            continue

        joint_id = model.eq_obj1id[i]
        parent_id = model.eq_obj2id[i]

        if parent_id < 0:
            continue

        joint_adr = model.jnt_qposadr[joint_id]
        parent_adr = model.jnt_qposadr[parent_id]

        coefficients = model.eq_data[i, :5]

        parent_displacement = data.qpos[parent_adr] - model.qpos0[parent_adr]

        expected_position = model.qpos0[joint_adr] + np.polynomial.polynomial.polyval(parent_displacement, coefficients)

        error = data.qpos[joint_adr] - expected_position

        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)

        errors[name] = error

    return errors


def run_viewer(model, data, controller):

    import mujoco.viewer

    next_log_time = 1.0

    # Approximately 50 Hz viewer synchronization.
    render_interval = 0.02
    steps_per_frame = max(1, round(render_interval / model.opt.timestep))

    with mujoco.viewer.launch_passive(model, data) as viewer:

        with viewer.lock():

            viewer.opt.geomgroup[:] = 0
            viewer.opt.geomgroup[1] = 1
            viewer.opt.geomgroup[2] = 1

            viewer.cam.lookat[:] = [0.0, 0.0, 0.65]
            viewer.cam.distance = 2.5
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -20

        while viewer.is_running():

            frame_start = time.perf_counter()

            for _ in range(steps_per_frame):

                torques = simulation_step(model, data, controller)

            if data.time >= next_log_time:

                print_state(data, controller, torques)

                next_log_time += 1.0

            viewer.sync()

            remaining_time = steps_per_frame * model.opt.timestep - (time.perf_counter() - frame_start)

            if remaining_time > 0:
                time.sleep(remaining_time)


def main(model_path, timestep, headless, duration):

    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)

    # Conservative initial physics timestep.
    model.opt.timestep = timestep

    if model.nu != 7:
        raise ValueError(f"Expected 7 actuators, found {model.nu}")

    initialize_robot(model, data)

    print("\nMimic constraint residuals immediately after initialization:")

    for name, error in compute_mimic_errors(model, data).items():
        print(f"  {name:45s}: {error:+.6e} rad")

    controller = JointPDController(model)

    print(f"Model loaded: {model_path}")
    print(f"nq: {model.nq}")
    print(f"nv: {model.nv}")
    print(f"nu: {model.nu}")
    print(f"neq: {model.neq}")
    print(f"Timestep: {model.opt.timestep}")

    print_actuator_info(model)
    print_initial_contacts(model, data)

    if headless:
        run_headless(model, data, controller, duration)
    else:
        run_viewer(model, data, controller)


if __name__ == "__main__":

    parser = argparse.ArgumentParser()

    parser.add_argument("--model", required=True)
    parser.add_argument("--timestep", type=float, default=0.0005)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--headless", action="store_true")

    args = parser.parse_args()

    if args.timestep <= 0 or args.duration <= 0:
        parser.error("Timestep and duration must be positive")

    main(args.model, args.timestep, args.headless, args.duration)

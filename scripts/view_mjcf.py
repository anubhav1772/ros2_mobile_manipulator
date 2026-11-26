import time
import argparse

import mujoco
import mujoco.viewer


DEFAULT_ARM_POS = {
    "ur_arm_shoulder_pan_joint": 0.0,
    "ur_arm_shoulder_lift_joint": -1.57,
    "ur_arm_elbow_joint": 0.0,
    "ur_arm_wrist_1_joint": -1.57,
    "ur_arm_wrist_2_joint": 0.0,
    "ur_arm_wrist_3_joint": 0.0,
}


def set_joint_position(model, data, name, position):

    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)

    if joint_id < 0:
        raise ValueError(f"Joint not found: {name}")

    qpos_address = model.jnt_qposadr[joint_id]

    data.qpos[qpos_address] = position


def main(model_path):

    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)

    # Debug: inspect geometry groups and collision properties.
    for i in range(model.ngeom):

        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i)

        print(
            f"Geom {i:03d}: {str(name):45s} "
            f"group={model.geom_group[i]} "
            f"contype={model.geom_contype[i]} "
            f"conaffinity={model.geom_conaffinity[i]}"
        )

    # Initial floating-base pose.
    data.joint("root_joint").qpos[:] = [0, 0, 0.0259, 1, 0, 0, 0]

    # Initial UR5 configuration.
    for name, position in DEFAULT_ARM_POS.items():
        set_joint_position(model, data, name, position)

    # Initial gripper configuration.
    gripper_position = 0.7929

    gripper_joints = {
        "robotiq_85_left_knuckle_joint": 1,
        "robotiq_85_right_knuckle_joint": -1,
        "robotiq_85_left_inner_knuckle_joint": 1,
        "robotiq_85_right_inner_knuckle_joint": -1,
        "robotiq_85_left_finger_tip_joint": -1,
        "robotiq_85_right_finger_tip_joint": 1,
    }

    for name, multiplier in gripper_joints.items():
        set_joint_position(model, data, name, multiplier * gripper_position)

    mujoco.mj_forward(model, data)

    print("Model loaded")
    print(f"nq: {model.nq}")
    print(f"nv: {model.nv}")
    print(f"nu: {model.nu}")

    with mujoco.viewer.launch_passive(model, data) as viewer:

        with viewer.lock():
            viewer.opt.geomgroup[:] = 0

            viewer.opt.geomgroup[1] = 1  # Visual geometries
            viewer.opt.geomgroup[2] = 1  # Floor

            viewer.cam.lookat[:] = [0.0, 0.0, 0.65]
            viewer.cam.distance = 2.5
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -20

        while viewer.is_running():
            viewer.sync()
            time.sleep(0.01)


if __name__ == "__main__":

    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    args = parser.parse_args()

    main(args.model)

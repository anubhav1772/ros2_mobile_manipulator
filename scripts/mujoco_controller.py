import mujoco
import numpy as np


JOINT_NAMES = (
    "ur_arm_shoulder_pan_joint",
    "ur_arm_shoulder_lift_joint",
    "ur_arm_elbow_joint",
    "ur_arm_wrist_1_joint",
    "ur_arm_wrist_2_joint",
    "ur_arm_wrist_3_joint",
    "robotiq_85_left_knuckle_joint",
)


ACTUATOR_NAMES = (
    "shoulder_pan_motor",
    "shoulder_lift_motor",
    "elbow_motor",
    "wrist_1_motor",
    "wrist_2_motor",
    "wrist_3_motor",
    "gripper_motor",
)


DEFAULT_POSITION = np.array([
    0.0,
    -1.57,
    0.0,
    -1.57,
    0.0,
    0.0,
    0.7929,
])


DEFAULT_KP = np.array([
    100.0,
    150.0,
    100.0,
    20.0,
    15.0,
    8.0,
    2.0,
])


DEFAULT_KD = np.array([
    10.0,
    15.0,
    8.0,
    1.0,
    0.5,
    0.2,
    0.05,
])


def home_position(model):
    """Keep the historical home for old assets; use forward home for perception assets."""
    q = DEFAULT_POSITION.copy()
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "front_lidar") >= 0:
        q[0] = -np.pi / 2
    return q


class JointPDController:

    def __init__(self, model, gravity_compensation=False):

        self.model = model

        self.gravity_compensation = gravity_compensation

        self.gravity_data = mujoco.MjData(model) if gravity_compensation else None

        self.last_gravity_torque = np.zeros(len(JOINT_NAMES))

        self.joint_ids = np.array([
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in JOINT_NAMES
        ])

        self.actuator_ids = np.array([
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in ACTUATOR_NAMES
        ])

        if np.any(self.joint_ids < 0):
            raise ValueError("One or more controlled joints were not found")

        if np.any(self.actuator_ids < 0):
            raise ValueError("One or more actuators were not found")

        # Verify the joint-actuator mapping.
        if not np.array_equal(model.actuator_trnid[self.actuator_ids, 0], self.joint_ids):
            raise ValueError("Incorrect actuator-to-joint mapping")

        self.qpos_ids = model.jnt_qposadr[self.joint_ids]
        self.qvel_ids = model.jnt_dofadr[self.joint_ids]

        self.kp = DEFAULT_KP.copy()
        self.kd = DEFAULT_KD.copy()

        self.target_pos = home_position(model)
        self.target_vel = np.zeros(len(JOINT_NAMES))

        self.ctrl_min = model.actuator_ctrlrange[self.actuator_ids, 0].copy()
        self.ctrl_max = model.actuator_ctrlrange[self.actuator_ids, 1].copy()

        # Conservative gripper torque limit for initial testing.
        self.ctrl_min[-1] = -2.0
        self.ctrl_max[-1] = 2.0

    def get_joint_state(self, data):

        joint_pos = data.qpos[self.qpos_ids].copy()
        joint_vel = data.qvel[self.qvel_ids].copy()

        return joint_pos, joint_vel

    def set_target(self, target_pos, target_vel=None):

        target_pos = np.asarray(target_pos, dtype=float)

        if target_pos.shape != (len(JOINT_NAMES),):
            raise ValueError(f"Invalid target position shape: {target_pos.shape}")

        if target_vel is None:
            target_vel = np.zeros_like(target_pos)

        target_vel = np.asarray(target_vel, dtype=float)

        if target_vel.shape != target_pos.shape:
            raise ValueError(f"Invalid target velocity shape: {target_vel.shape}")

        if not np.all(np.isfinite(target_pos)) or not np.all(np.isfinite(target_vel)):
            raise ValueError("Joint targets must be finite")

        self.target_pos[:] = target_pos
        self.target_vel[:] = target_vel

    def compute_gravity_torques(self, data):

        gravity_torques = np.zeros(len(JOINT_NAMES))

        if not self.gravity_compensation:
            return gravity_torques

        # Copy the current generalized configuration.
        self.gravity_data.qpos[:] = data.qpos

        # Remove velocity-dependent dynamic effects.
        self.gravity_data.qvel[:] = 0.0

        # Evaluate the dynamics without advancing simulation time.
        mujoco.mj_forward(self.model, self.gravity_data)

        # Compensate gravity only for the six UR5 arm joints.
        gravity_torques[:6] = self.gravity_data.qfrc_bias[self.qvel_ids[:6]]

        return gravity_torques

    def compute_torques(self, data):

        joint_pos, joint_vel = self.get_joint_state(data)

        pos_error = self.target_pos - joint_pos
        vel_error = self.target_vel - joint_vel

        pd_torques = self.kp * pos_error + self.kd * vel_error

        gravity_torques = self.compute_gravity_torques(data)

        self.last_gravity_torque[:] = gravity_torques

        torques = pd_torques + gravity_torques

        return np.clip(torques, self.ctrl_min, self.ctrl_max)

    def apply(self, data):

        torques = self.compute_torques(data)

        data.ctrl[self.actuator_ids] = torques

        return torques

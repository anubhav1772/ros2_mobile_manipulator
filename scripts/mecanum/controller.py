"""Torque wheel control and flat-floor directional traction approximation."""
import mujoco
import numpy as np
from .kinematics import MecanumKinematics, WHEEL_NAMES, ROLLER_SIGNS


class MecanumController:
    def __init__(self, model, kv=4., max_wheel_speed=12., traction_damping=600., mu=0.7):
        self.model = model
        self.kin = MecanumKinematics()
        self.kv, self.max_wheel_speed, self.damping, self.mu = kv, max_wheel_speed, traction_damping, mu
        values = np.array([kv, max_wheel_speed, traction_damping, mu])
        if not np.isfinite(values).all() or np.any(values <= 0):
            raise ValueError('Controller parameters must be positive')
        self.jids = np.array([model.joint(n).id for n in WHEEL_NAMES])
        self.aids = np.array([model.actuator(n+'_motor').id for n in WHEEL_NAMES])
        self.bids = np.array([model.body(n+'_link').id for n in WHEEL_NAMES])
        self.gids = np.array([model.geom(n+'_collision').id for n in WHEEL_NAMES])
        self.floor = model.geom('floor').id
        self.base = model.body('base_link').id
        self.qadr, self.vadr = model.jnt_qposadr[self.jids], model.jnt_dofadr[self.jids]
        if not np.array_equal(model.actuator_trnid[self.aids, 0], self.jids):
            raise ValueError('Wheel actuator mapping mismatch')
        pairs = {(min(int(a), int(b)), max(int(a), int(b))): int(d) for a, b, d in zip(model.pair_geom1, model.pair_geom2, model.pair_dim)}
        if any(pairs.get(tuple(sorted((self.floor, int(g))))) != 1 for g in self.gids):
            raise ValueError('Require explicit normal-only wheel-floor contact pairs')
        self.geom_to_wheel = {int(g): i for i, g in enumerate(self.gids)}
        self.jac = np.zeros((3, model.nv))
        self.force6 = np.zeros(6)
        self.generalized_traction = np.zeros(model.nv)

    def wheel_positions(self, data):
        return data.qpos[self.qadr].copy()

    def wheel_rates(self, data):
        return data.qvel[self.vadr].copy()

    def command(self, data, twist):
        target = self.kin.inverse(twist, self.max_wheel_speed)
        raw = self.kv * (target - self.wheel_rates(data))
        limits = self.model.actuator_ctrlrange[self.aids]
        torque = np.clip(raw, limits[:, 0], limits[:, 1])
        data.ctrl[self.aids] = torque
        return target, torque

    def traction(self, data):
        """Requires fresh mj_forward with previous custom forces removed.

        Normal support from MuJoCo; viscous slip force capped by estimated normal
        load, distributed across actual floor contacts. Flat ground only.
        Returns the custom generalized force; does not move the base directly.
        """
        loads = np.zeros(4)
        contacts = []
        for cid in range(data.ncon):
            c = data.contact[cid]
            g1, g2 = int(c.geom1), int(c.geom2)
            other = g2 if g1 == self.floor else g1 if g2 == self.floor else -1
            i = self.geom_to_wheel.get(other)
            if i is None or c.efc_address < 0:
                continue
            mujoco.mj_contactForce(self.model, data, cid, self.force6)
            normal = max(0., float(self.force6[0]))
            if normal > 0:
                contacts.append((i, c.pos.copy(), normal))
                loads[i] += normal
        R = data.xmat[self.base].reshape(3, 3)
        yaw = np.arctan2(R[1, 0], R[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        self.generalized_traction[:] = 0.
        slip_weighted, power = np.zeros(4), 0.
        for i, pos, normal in contacts:
            axis = np.r_[rotation @ np.array([1., ROLLER_SIGNS[i]]) / np.sqrt(2.), 0.]
            mujoco.mj_jac(self.model, data, self.jac, None, pos, int(self.bids[i]))
            j = axis @ self.jac
            slip = float(j @ data.qvel)
            # Distribute damping across contacts; friction bound is local.
            f = np.clip(-self.damping * normal / loads[i] * slip, -self.mu*normal, self.mu*normal)
            self.generalized_traction += j * f
            slip_weighted[i] += normal / loads[i] * abs(slip)
            power += f * slip
        return self.generalized_traction, loads, slip_weighted, power

    def step(self, data, twist, arm_controller):
        # This runtime owns qfrc_applied. Do not combine with other custom forces
        # without an explicit force composition layer.
        data.qfrc_applied[:] = 0.
        arm_controller.apply(data)
        target, torque = self.command(data, twist)
        mujoco.mj_forward(self.model, data)
        force, load, slip, power = self.traction(data)
        data.qfrc_applied[:] = force
        old_time = data.time
        mujoco.mj_step(self.model, data)
        if data.time <= old_time or not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            raise RuntimeError('Simulation became unstable')
        return target, torque, load, slip, power

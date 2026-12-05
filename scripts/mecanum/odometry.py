"""Wheel-position dead reckoning using the SE(2) exponential map."""
import numpy as np
from .kinematics import MecanumKinematics


def wrap_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def integrate_se2(pose, body_increment):
    x, y, yaw = MecanumKinematics._vector(pose, 3)
    dx, dy, theta = MecanumKinematics._vector(body_increment, 3)
    # sinc(theta/pi)=sin(theta)/theta; stable near zero.
    a = np.sinc(theta / np.pi)
    b = 0.5 * theta * np.sinc(theta / (2 * np.pi))**2
    local = np.array([a*dx - b*dy, b*dx + a*dy])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([x + c*local[0] - s*local[1], y + s*local[0] + c*local[1], wrap_angle(yaw + theta)])


class MecanumOdometry:
    def __init__(self, kinematics=None):
        self.kinematics = kinematics or MecanumKinematics()
        self.reset(np.zeros(4))

    def reset(self, wheel_positions, pose=(0., 0., 0.)):
        self.previous = self.kinematics._vector(wheel_positions, 4).copy()
        self.pose = self.kinematics._vector(pose, 3).copy()
        self.twist = np.zeros(3)

    def update(self, wheel_positions, dt):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be finite and positive')
        positions = self.kinematics._vector(wheel_positions, 4)
        increment = self.kinematics.forward(positions - self.previous)
        self.pose = integrate_se2(self.pose, increment)
        self.twist = increment / dt
        self.previous = positions.copy()
        return self.pose.copy(), self.twist.copy()

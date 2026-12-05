"""Ideal planar X-pattern Mecanum kinematics; FL, FR, RL, RR, SI units."""
import numpy as np

WHEEL_NAMES = ('front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel')
ROLLER_SIGNS = np.array([-1., 1., 1., -1.])


class MecanumKinematics:
    def __init__(self, radius=0.0759, half_length=0.319, half_width=0.2755):
        dims = np.array([radius, half_length, half_width], dtype=float)
        if not np.all(np.isfinite(dims)) or np.any(dims <= 0):
            raise ValueError('Wheel geometry must be finite and positive')
        self.radius, self.half_length, self.half_width = dims
        a = half_length + half_width
        self.inverse_matrix = np.array([[1, -1, -a], [1, 1, a], [1, 1, -a], [1, -1, a]]) / radius
        self.forward_matrix = np.linalg.pinv(self.inverse_matrix)

    @staticmethod
    def _vector(values, n):
        values = np.asarray(values, dtype=float)
        if values.shape != (n,) or not np.isfinite(values).all():
            raise ValueError(f'Expected {n} finite values')
        return values

    def inverse(self, twist, max_wheel_speed=None):
        wheels = self.inverse_matrix @ self._vector(twist, 3)
        if max_wheel_speed is not None:
            if not np.isfinite(max_wheel_speed) or max_wheel_speed <= 0:
                raise ValueError('Wheel speed limit must be finite and positive')
            wheels /= max(1., np.max(np.abs(wheels)) / max_wheel_speed)
        return wheels

    def forward(self, wheel_rates):
        return self.forward_matrix @ self._vector(wheel_rates, 4)

    def residual(self, wheel_rates):
        wheels = self._vector(wheel_rates, 4)
        return wheels - self.inverse(self.forward(wheels))

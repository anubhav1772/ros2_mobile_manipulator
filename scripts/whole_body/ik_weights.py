"""Diagonal control costs for body-frame base twist and six UR5 velocities."""
import numpy as np

PRESETS = ('unweighted', 'balanced', 'arm-preferred', 'base-preferred')


def positive_vector(values, n, name):
    a = np.asarray(values, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all() or np.any(a <= 0):
        raise ValueError(f'{name} must contain {n} positive finite values')
    return a.copy()


def control_weights(preset='unweighted', speed_scales=(.5, .5, 1., 1., 1., 1., 1., 1., 1.), base_weights=None, arm_weights=None):
    """Return diagonal W for u=[vx_B, vy_B, wz, qdot_1..6].

    Normalized presets penalize sum_i preference_i * (u_i / scale_i)**2.
    The unweighted preset reproduces the original raw-coordinate DLS exactly.
    Overrides replace preference multipliers, not the speed scales.
    """
    if preset not in PRESETS:
        raise ValueError(f'Unknown IK weight preset: {preset}')
    scales = positive_vector(speed_scales, 9, 'speed_scales')
    preferences = np.ones(9)
    if preset == 'arm-preferred':
        preferences[:3] = 25.
    elif preset == 'base-preferred':
        preferences[3:] = 25.
    if base_weights is not None:
        preferences[:3] = positive_vector(base_weights, 3, 'base_weights')
    if arm_weights is not None:
        preferences[3:] = positive_vector(arm_weights, 6, 'arm_weights')
    if preset == 'unweighted':
        return preferences
    with np.errstate(over='ignore', divide='ignore', invalid='ignore', under='ignore'):
        diagonal = preferences / scales**2
    return positive_vector(diagonal, 9, 'control cost')


def motion_metrics(result):
    """Path-length metrics; angular and linear quantities are not added together."""
    q, b = np.asarray(result.q_history), np.asarray(result.base_history)
    dq, db = np.diff(q, axis=0), np.diff(b, axis=0)
    return dict(base_displacement_m=float(np.linalg.norm(b[-1, :2] - b[0, :2])), base_path_m=float(np.linalg.norm(db[:, :2], axis=1).sum()), base_yaw_travel_rad=float(np.abs(db[:, 2]).sum()), arm_travel_rad=float(np.abs(dq).sum()), arm_joint_travel_rad=np.abs(dq).sum(axis=0).tolist(), arm_final_delta_rad=(q[-1] - q[0]).tolist())

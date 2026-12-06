"""Deterministic kinematic comparison before native dynamic validation."""
import argparse
import json
from pathlib import Path
import numpy as np
from .forward_kinematics import RobotKinematics
from .jacobian import whole_body_jacobian
from .inverse_kinematics import integrate_base
from .pose_error import pose_error
from .motion_constraints import motion_constraints
from .ik_weights import control_weights
from .qp_inverse_kinematics import solve_qp
from .secondary_objectives import SecondarySettings, NOMINAL_ARM, arm_metrics, secondary_rows, refine_command


def run(robot, backend):
    initial = np.asarray(NOMINAL_ARM)
    nominal = (-np.pi/2, -1.1, 1.1, -1.3, -.7, .2)
    scale = np.r_[np.ones(3), np.full(3, .3)]
    weights = control_weights('balanced', speed_scales=(.25, .25, .4, *([.5]*6)))
    cases = {'baseline': (0., 0.), 'posture': (.1, 0.), 'manipulability': (0., .1), 'combined': (.1, .03)}
    target = robot.forward(initial, np.zeros(3)); target[:3, 3] += [.08, .04, 0.]
    report = {}
    for name, (pw, mw) in cases.items():
        cfg = SecondarySettings(posture_weight=pw, manipulability_weight=mw, nominal=nominal)
        q, base = initial.copy(), np.zeros(3)
        peak_delta = peak_violation = 0.
        fallbacks = refined = 0
        status = 'completed'
        for _ in range(250):
            J = scale[:, None]*whole_body_jacobian(robot, q, base)
            desired = 2*scale*pose_error(robot.forward(q, base), target)
            constraints = motion_constraints(q, robot.joint_limits, .02, True, .5, .25, .4, 12.)
            primary = solve_qp(J, desired, constraints, .05, weights, backend, 1e-7)
            rows, targets = secondary_rows(robot, q, cfg, .3)
            result, refinement, delta = refine_command(J, primary, constraints, rows, targets, .05, weights, backend)
            if result.velocity is None:
                status = result.status; break
            u = result.velocity
            peak_delta = max(peak_delta, delta)
            peak_violation = max(peak_violation, constraints.violation(u))
            fallbacks += refinement.startswith('fallback')
            refined += refinement == 'refined'
            q += .02*u[3:]; base = integrate_base(base, u[:3], .02)
        error = pose_error(robot.forward(q, base), target)
        m, sigma = arm_metrics(robot, q)
        row = dict(status=status, posture_error_rad=float(np.linalg.norm(q-nominal)), log_manipulability=m, arm_sigma_min=sigma, position_error_m=float(np.linalg.norm(error[:3])), orientation_error_rad=float(np.linalg.norm(error[3:])), primary_twist_change=peak_delta, max_constraint_violation=peak_violation, refined=refined, fallbacks=fallbacks)
        row['passed'] = bool(status == 'completed' and row['position_error_m'] < .001 and row['orientation_error_rad'] < np.deg2rad(.5) and peak_delta <= 1e-7 and peak_violation <= 1e-7 and (not cfg.enabled or refined > 0))
        report[name] = row
        print(f'{name}: {row}', flush=True)
    checks = dict(posture_improves=report['posture']['posture_error_rad'] < report['baseline']['posture_error_rad']-1e-6, manipulability_improves=report['manipulability']['log_manipulability'] > report['baseline']['log_manipulability']+1e-6, all_cases=all(r['passed'] for r in report.values()))
    return dict(cases=report, checks=checks, passed=all(checks.values()), backend=backend, note='Kinematic comparison only; no collision clearance or dynamics tested.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--backend', choices=('osqp', 'scipy'), default='osqp')
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    report = run(RobotKinematics(args.urdf), args.backend)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(f'Checks: {report["checks"]}; overall: {"PASS" if report["passed"] else "FAIL"}')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

# Task-preserving posture and manipulability optimization

Optional addition to the measured-state dynamic Cartesian controller. Default
secondary weights are zero and the original primary QP is unchanged. No changes
to physical assets, collision policy, low-level controllers or QP solver.

## Method

Let J_s = S J be the scaled native TCP Jacobian. The first QP produces the
baseline feasible command u0, including joint, wheel, velocity and reference
constraints and any optional additional hard constraints. The second QP fixes
J_s u = J_s u0 (implemented as an independent SVD row-space equality) and minimizes
velocity regularization and secondary least-squares residuals. This preserves
achieved primary instantaneous twist rather than requiring exact desired twist,
which may be infeasible. It does not guarantee identical future trajectories or
strict task priority over dynamics and tracking errors. The primary command is
retained if the refinement fails; the validator records refinement status.

The arm posture target is kp*(q_nom-q), clipped componentwise. Arm manipulability
is 0.5*sum(log(sigma_i^2+epsilon)) for the arm Jacobian scaled by orientation
length; sigma_i are its singular values. Central differences yield the gradient
in joint coordinates. The manipulability velocity is gain times this gradient,
with its norm capped. The second objective penalizes the distance to each of
these desired joint velocities, weighted by posture_weight and
manipulability_weight. This is not a guarantee of global posture optimality or
monotonic manipulability growth. At exact symmetric singularities the gradient
may vanish; with fixed base and full-rank arm pose control there may be no
redundancy for secondary motion. Posture and manipulability can conflict.

## Usage

Run `python -m unittest discover -s tests -p test_secondary_objectives.py -v`.
Run `python -m scripts.whole_body.validate_secondary_objectives --urdf "$URDF" --output "$EVAL/secondary_kinematic.json"`.
This five-second kinematic regression compares equal initial state and target,
and expects posture-only and manipulability-only objectives to improve their
respective metrics relative to baseline. Collision checking and physical
dynamics are not part of this comparison.

For dynamic comparison, use `validate_dynamic_cartesian` with the same initial
arm, offset and nominal arm across all runs, varying `--posture-weight` and
`--manipulability-weight`. `--min-duration 5` avoids ending a trial too early
while secondary objectives are still changing the configuration. Dwell and
settling checks remain active; a run can time out if a secondary motion
continues. Metrics include initial/final posture error, regularized log
manipulability, minimum arm singular value, maximum achieved primary twist
change and refinement counts. The native tests must still be run locally.

Default parameter choices: posture gain 0.5, manipulability gain 0.15, secondary
speed cap 0.25 rad/s, regularization epsilon 1e-4, finite difference step 1e-4 rad.
Each refinement uses a second QP and manipulability uses 12 arm Jacobian
computations per outer tick. Profile latency; this is not hard real time. No
active collision avoidance or braking is added to the dynamic loop by this
patch. Future collision constraints can be passed through `extra` and are
retained in both optimization stages.

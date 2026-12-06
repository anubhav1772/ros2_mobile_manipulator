# Constrained differential inverse kinematics

The QP controller extends weighted DLS without changing the URDF/MJCF assets, collision policy, or existing DLS solver. It works with NumPy kinematics, not simulation dynamics. Default QP backend: OSQP. SciPy is an explicitly selected reference backend; it is never a silent fallback. Install into the same Python environment as the existing scripts: `python -m pip install 'osqp>=0.6.3' scipy`.

## Coordinate and objective conventions

World-frame TCP geometric Jacobian and task errors are unchanged. The canonical whole-body velocity is `u = [vx_body, vy_body, wz, qdot_1, ..., qdot_6]`. Fixed-base IK uses only the six arm columns of the same world-frame Jacobian. Position tasks use three rows; pose tasks use all six. Let `J_s = S J`, `v_s = S v_d`, where S is the existing task scaling and `v_d = gain * error`.

$$
\min_u \tfrac12 u^T H u + g^T u,\qquad H=J_s^T J_s+\lambda^2 W_u,\qquad g=-J_s^T v_s.
$$

The positive diagonal regularizer makes the Hessian positive definite even when J is rank deficient. The existing `ik_weights.py` presets and control normalization are retained. OSQP solves `l <= A u <= h` with a sparse CSC Hessian (upper triangle) and constraint matrix. Only a `solved` status and finite command with maximum independently recomputed linear-constraint violation <= 1e-6 are accepted. Other statuses return `velocity=None`; no infeasible certificate or failed iterate is a motion command.

## Constraints

- Arm velocity: `-max_arm_speed <= qdot <= max_arm_speed` (default 1 rad/s).
- One-step arm position: `(q_min-q)/dt <= qdot <= (q_max-q)/dt`. The actual bounds are the intersection of these two intervals, with joint limits taken from URDF and, optionally, compiled MJCF. No post-solution joint clipping is performed. Floating-point tolerances apply.
- Base yaw: `abs(wz) <= max_yaw_speed` (default 1 rad/s).
- Planar speed: an inscribed regular 16-sided polygon enforces `||v_xy|| <= 0.5 m/s` conservatively, with side normals at `(2k+1) pi/16` and bound `v_max cos(pi/16)`. This preserves the existing Euclidean speed cap rather than allowing a diagonal command of sqrt(2) times that cap. Direction-dependent conservatism is at most about 1.92%.
- Wheel rates: `-wheel_max <= M u_base <= wheel_max`, with M from `scripts.mecanum.kinematics.MecanumKinematics.inverse_matrix` (FL, FR, RL, RR). The default 12 rad/s agrees with `MecanumController`; it is a configured runtime reference, not a certified hardware limit. Scalar or four per-wheel limits are accepted by the Python API.

`QPIK.differential_step(...)` returns a `QPStep`, not a raw NumPy vector. Check `step.solved` before using `step.velocity`. An optional `LinearConstraints` object can be appended for a single differential step, allowing future collision constraints. No collision constraints are installed by this patch. The iterative `solve` method only uses the motion constraints, records actual accepted integration durations and uses the existing exact SE(2) integration. Backtracking reduces integration duration, not the solved velocity; this is valid for the current motion-only constraints when starting inside joint limits. Future recovery constraints will need their own acceptance logic. The controller is not warm-started and not yet benchmarked for real-time performance.

## Validate from repository root

```bash
URDF=assets/ridgeback_ur5_perception_v2/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
EVAL=outputs/evaluations/whole_body
python -m unittest discover -s tests -p test_qp_ik.py -v
python -m scripts.whole_body.validate_qp_ik --urdf "$URDF" --samples 10 --output "$EVAL/qp_ik_smoke.json"
python -m scripts.whole_body.validate_qp_ik --urdf "$URDF" --samples 100 --output "$EVAL/qp_ik.json"
for variant in ridgeback_ur5_physics ridgeback_ur5; do
    python -m scripts.whole_body.validate_qp_ik --urdf "$URDF" --model "$DRIVE/$variant.xml" --samples 100 --output "$EVAL/qp_ik_${variant}_limits.json"
done
```

Run the complete unit suite after these tests. Six OSQP unit tests are skipped when OSQP is missing; a skipped backend does not count as validated. For reference comparison, pass `--backend scipy`. The benchmark uses identical local FK-generated position and pose targets across four presets and checks convergence (>=95% each), independent history audits, inactive equivalence, active arm/joint and wheel limits, infeasibility, singularity, fixed-base IK, extended reach and motion allocation. Report `passed` must be true. Joint and velocity limit checks permit numerical tolerance (1e-6 in constraint row units; dt * 1e-6 for joint position). This is neither global convergence nor collision safety validation.

## Demo

```bash
python -m scripts.whole_body.demo_inverse_kinematics --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" --solver qp --mode whole-body --task pose --preset balanced --offset 1.0 0.3 -0.15 --initial-arm -1.5707963267948966 -1.2 1.0 -1.3 -0.7 0.2 --max-wheel-speed 12
```

The demo retains the visual geometry filter and viewer shutdown delay. `--solver dls` (default) preserves previous behavior. The QP demo reports actual commanded peak wheel speeds, arm speed, base speed, yaw speed, integration residual and joint-position violations. The wheel rates are ideal kinematic command predictions, not measured wheel speeds. `--max-wheel-speed 2` is useful for a deliberately restrictive comparison; expect slower convergence. `--headless` runs native FK checks without rendering. Replay only updates qpos and calls mj_forward, not mj_step; the wheel joints are not physically driven.

## Reference results before local OSQP/MuJoCo regression

Using a reconstruction of the V2 URDF chain and the retrieved kinematic conventions, the SciPy reference run converged on 800/800 randomized local targets (100 per task/preset), with all constraint audits passing. The restrictive wheel test reached 2 rad/s, and the extended reach case reached 0.5 m/s and 12 rad/s within floating-point tolerance. All nine executed new unit tests passed; six OSQP-specific tests were skipped because the dependency could not be installed in the reference environment. Native OSQP and MJCF results must be recorded locally before marking the milestone validated.

Reference: https://osqp.org/docs/interfaces/python.html

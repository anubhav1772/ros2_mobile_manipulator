# Weighted whole-body inverse kinematics

This extension retains the existing NumPy DampedIK, SE(2) integration, position guards, velocity scaling and Cartesian backtracking. The default `unweighted` preset reproduces the previous DLS path. No robot assets or collision-policy files change.

## Conventions and cost

The control vector is `u = [vx_body, vy_body, wz, qdot_1, ..., qdot_6]`, with the task-space geometric Jacobian expressed in world coordinates at the TCP. For fixed-base IK, only the last six coordinates are used. Position targets have three task coordinates; pose targets have six, using the existing SO(3) logarithm. For pose control, task scaling is `S = diag(1,1,1,0.3,0.3,0.3)`; for position control it is the identity.

The objective is `||S(Ju - v_des)||^2 + lambda^2 u^T W u`, where `v_des = gain * error`. For normalized presets, `W = diag(p_i / s_i^2)`, with positive preference multipliers `p` and reference speeds `s = [0.5,0.5,1,1,1,1,1,1,1]` (m/s for translation, rad/s for yaw and joints). These are the current solver's default speed scales, not hardware limits or energy costs. The normalized regularizer measures fractions of these reference speeds. The unweighted baseline instead uses raw coordinates with `W = I`.

Let `A = S J W^(-1/2)` and `b = S v_des`. The substitution `u = W^(-1/2) z` gives the original DLS problem in `z`, yielding `u = W^(-1/2) A^T (A A^T + lambda^2 I)^(-1) b`. Implementation uses `np.linalg.solve`, not an explicit inverse. Identity weights use the original function directly. `DampedIK(..., weights=...)` accepts the nine positive diagonal elements of W; custom solver velocity limits do not implicitly change W, so pass matching `speed_scales` to `control_weights` when appropriate.

| Preset | W diagonal (vx, vy, yaw; six arm joints) |
|---|---|
| unweighted | 1, 1, 1; 1 each |
| balanced | 4, 4, 1; 1 each |
| arm-preferred | 100, 100, 25; 1 each |
| base-preferred | 4, 4, 1; 25 each |

The factor 25 is an initial tunable cost ratio, not a learned or physical optimum. Higher cost discourages motion; it does not lock a subsystem or guarantee both subsystems participate. Normalization does not imply equal physical contribution. `--base-weights` and `--arm-weights` override preference multipliers (before normalization; raw weights for unweighted). Increasing all costs also increases effective damping. The solver still applies global velocity scaling and configuration clipping after the unconstrained weighted solution; it is not a constrained least-squares or collision-aware QP controller.

## Tests

From repository root, with the existing Python environment:

```bash
python -m unittest discover -s tests -p test_weighted_ik.py -v
python -m unittest discover -s tests -p test_inverse_kinematics.py -v
URDF=assets/ridgeback_ur5_perception_v2/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
EVAL=outputs/evaluations/whole_body
python -m scripts.whole_body.validate_weighted_ik --urdf "$URDF" --samples 100 --output "$EVAL/weighted_ik.json"
python -m scripts.whole_body.validate_weighted_ik --urdf "$URDF" --model "$DRIVE/ridgeback_ur5_physics.xml" --samples 100 --output "$EVAL/weighted_ik_physics_limits.json"
python -m scripts.whole_body.validate_weighted_ik --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" --samples 100 --output "$EVAL/weighted_ik_visual_limits.json"
```

The benchmark uses identical initial states and locally FK-generated reachable targets across presets (100 random configurations x two tasks x four presets, plus eight deterministic allocation solves). It checks finite states, arm bounds, convergence to 1 mm and 0.5 degrees, equality of default and explicit identity steps, and directional preference on a deterministic comparison. The random success threshold is 95% per preset/task; all allocation cases must converge. The optional MJCF is used for joint-limit intersection only. Path metrics are summed XY chord lengths (discrete approximation of chassis path), yaw travel and absolute per-joint angular travel; these are reported separately rather than adding metres and radians. Arm travel is not the end-effector displacement or energy.

## Comparative kinematic visualization

The default home pose is close to singular. Use the same bent-elbow starting posture and target for all comparisons. The posture is a kinematic test fixture, not a collision-certified operating posture.

```bash
for preset in unweighted balanced arm-preferred base-preferred; do
    python -m scripts.whole_body.demo_inverse_kinematics \
        --urdf "$URDF" --model "$DRIVE/ridgeback_ur5.xml" \
        --mode whole-body --task pose --offset 0.08 0.04 0 \
        --initial-arm -1.5707963267948966 -1.2 1.0 -1.3 -0.7 0.2 \
        --initial-base-yaw 0.6 --preset "$preset"
done
```

Add `--headless` for native FK regression without rendering. To tune individual multipliers, use e.g. `--preset balanced --base-weights 25 25 10 --arm-weights 1 1 1 1 1 1`. Viewer geometry-group filtering (visual and floor), three-second final hold and one-second native cleanup delay are preserved. Set `--hold 0` to close immediately after playback (cleanup delay still applies).

This is qpos playback without physics stepping, wheel motion or collision avoidance. The demo compares native TCP FK along the path to URDF FK. A successful pose target is not a safety guarantee. Do not deploy this as a real-robot controller.

## Local development verification (reconstructed V2 URDF chain)

The 8 new weighted IK tests and 9 previous IK tests passed against the temporary NumPy test reconstruction. All 800 random solves and 8 comparison solves converged in the reconstructed V2 chain benchmark. Deterministic pose comparison (80 mm X, 40 mm Y, 0 Z, unchanged orientation):

| Preset | Base path (m) | Total absolute arm joint travel (rad) |
|---|---:|---:|
| unweighted | 0.08175 | 0.04477 |
| balanced | 0.06629 | 0.14602 |
| arm-preferred | 0.01006 | 0.58752 |
| base-preferred | 0.08709 | 0.00816 |

The original repository and compiled native MuJoCo assets have not been run here. Reproduce the tests and update the actual V2 report on the development machine before marking this milestone complete.

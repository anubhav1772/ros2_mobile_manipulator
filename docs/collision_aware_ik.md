# Collision-aware differential QP IK

This phase adds a kinematic, sampled-clearance-aware wrapper around `QPIK`. It does not change previous solvers, robot assets, contact filters, or collision-policy exemptions. All protected geometry pairs are queried using the existing audited MuJoCo collision-distance backend; a resolved `CollisionPolicy` is required. Only positive, uncapped witnesses supply local gradients. Unavailable active gradients, contact/penetration, and QP failures stop the solver without an accepted new command. Capped distances are lower bounds, not exact distances or zero gradients.

## Formulation

The canonical command is `u = [vx_body, vy_body, wz, qdot_1, ..., qdot_6]`. TCP errors and geometric Jacobians are world-frame. The existing weighted QP objective and motion limits are unchanged. For a protected pair with configured margin `m`, define `h = d - m`. At a differentiable positive separation, `d_dot = J_d @ u`. Append a row `J_d @ u >= -alpha * h` whenever `h <= activation_buffer_m`. Fixed-base mode keeps only the last six columns. This is a velocity damper / first-order barrier-style inequality, not a continuous-time safety certificate. A valid zero gradient is not replaced by a missing gradient. If a below-margin zero-gradient pair cannot recover, the QP is infeasible. 

`configs/collision_controller.yaml` is JSON-compatible YAML: alpha 5 /s, activation buffer 25 mm beyond each margin, distance cutoff 100 mm, clearance comparison tolerance 1 micrometre, four intermediate checks per candidate, 12 backtracking attempts, recovery disabled. Cutoff must strictly exceed the largest margin plus the activation buffer. Defaults are initial engineering choices, not measured safety distances. All protected pairs, including those outside the activation band, are queried at every intermediate check; no collision rows are added for policy-exempt pairs. A capped value may be used only as a lower bound. No velocity rescaling or clipping is performed after the solve; backtracking changes duration, not the command. Each proposal is integrated with the existing SE(2) integration and linear arm update. Joint bounds and Cartesian progress are checked, as are sampled distances at 1/4, 1/2, 3/4 and the endpoint. An independent audit re-queries at eight subdivisions. The check is discrete and can miss collisions between samples; the reported minimum gap can be a lower bound if capped. The collision model uses convex collision proxies and assumes stationary world geometry, upright planar base, fixed wheels, rocker and gripper. No dynamics, swept-volume tests, uncertainty buffers, or global path planning are provided.

Optional `allow_recovery: true` in a separate config enables recovery from strictly positive distances below margin: the QP uses zero desired twist until the configured clearance is recovered, subject to all motion and damper constraints. Accepted samples cannot worsen any violated pair beyond tolerance, must preserve safe pairs, and the total deficit must decrease. Recovery is not guaranteed or certified; contact/penetration still stops. The audit labels recovery separately, never as a safe-from-start trajectory. The demo intentionally does not replay a margin-violating path. A local minimum or blocked target is expected to terminate without convergence. The result carries `status`, `detail`, accepted command/duration history, active counts, rejected proposals and minimum gap history.

## Run from repository root

```bash
URDF=assets/ridgeback_ur5_perception_v2/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
EVAL=outputs/evaluations/whole_body
python -m unittest discover -s tests -p test_collision_aware_ik.py -v
python -m scripts.whole_body.validate_collision_aware_ik \
    --urdf "$URDF" --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" --policy configs/collision_policy.final.yaml \
    --skip-wall --output "$EVAL/collision_aware_ik_smoke.json"
python -m scripts.whole_body.validate_collision_aware_ik \
    --urdf "$URDF" --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" --policy configs/collision_policy.final.yaml \
    --self-search 12 --output "$EVAL/collision_aware_ik.json"
```

The smoke test requires a safe horizontal target to converge and the combined target to converge or make clearance-preserving progress before blocking. The full test also creates a temporary static wall outside the initial bounding spheres of the robot. It requires ordinary QP to violate a margin and collision-aware QP to make progress with active constraints without a sampled violation. It does not require the blocked solver to reach the target. `--self-search N` tries reproducible targets until an ordinary-QP self-collision margin violation is observed; absence of a challenge is reported as inconclusive (nonzero exit), not a successful stress test. Report includes self-challenge coverage, baseline vs aware minimum gaps, worst pairs, sample counts, motion constraint audits, and the wall box parameters. `--box X Y Z HX HY HZ` overrides the automatic world box; dimensions are half sizes. Temporary sibling XMLs are deleted on exit; relative mesh paths remain valid. Requires write access to the asset directories for this temporary scene. If an obstacle benchmark fails, inspect the JSON rather than weakening margins or marking it validated. There is no fallback from OSQP; `--backend scipy` selects the reference optimizer explicitly.

## Demonstrations

```bash
python -m scripts.whole_body.demo_collision_aware_ik \
    --urdf "$URDF" --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" --policy configs/collision_policy.final.yaml \
    --offset .3 .1 -.15
```

Add `--headless` for no viewer, `--solver qp` for the ordinary baseline, `--mode arm` for fixed-base IK, `--preset arm-preferred` for motion preference, or `--box` using the wall parameters saved by the validator. A safely blocked trajectory is still displayed, but returns exit code 1 because the TCP did not converge. Unsafe baselines are diagnostic only and are not replayed. The viewer hides collision geometry, displays the stationary TCP target marker, holds for three seconds and allows one second for native shutdown. Kinematic playback does not rotate the wheels or run `mj_step`.

## Development validation

The synthetic SciPy reference tests verify damper signs, activation, fixed-base projection, missing/zero gradients, invalid settings, inactive QP equivalence, one/two blocked planes, reachable target near a wall, initial penetration rejection, opt-in recovery and infeasible recovery, and rejection of a step with a narrow intermediate obstacle. Native OSQP and MuJoCo witness/policy tests must be run locally; the V2 asset validation is pending. No claim of real-time performance or continuous collision safety is made.

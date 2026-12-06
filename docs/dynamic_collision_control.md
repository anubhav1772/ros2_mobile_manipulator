# Experimental robust dynamic collision control

This additive patch assumes the posture/manipulability patch and previously validated V2 actuated assets, collision policy and QP modules are installed. No existing source or asset is replaced. This is a simulation research controller, not a hardware safety system or continuous collision proof.

## Formulation

Use the measured MuJoCo state, including all passive DOFs. For a positive uncapped distance, the world witness derivative is `g = n.T @ (J_b - J_a)` in native generalized velocity coordinates; the controlled derivative is `j = g @ B`. `B` is the existing tilted-root nine-coordinate velocity basis. Estimate the controlled measured velocity by least squares, and decompose `qvel = B @ measured + residual`.

For `h = distance - policy_margin`, use a conditional robust row:

```
support = abs(j) @ velocity_error
adverse = residual_gain * max(0, -g @ residual)
approach = max(0, -g @ qvel)
brake = approach * delay + approach**2 / (2 * clearance_decel)
reserve = reserve_time * (support + adverse)
j @ u >= -alpha * (h - reserve - brake) + support + adverse
```

The support term follows from a componentwise velocity-error box. The passive residual allowance uses the current measured adverse rate and a multiplier, not a bound on future residuals. The braking term assumes a constant clearance deceleration. Neither the error box nor the deceleration is a certified bound. The initial configuration is intentionally conservative and must be reviewed against measurements; increasing the error bound can make a QP infeasible. The policy margins are unchanged; the extra reserve scales with the local rate sensitivity rather than indiscriminately inflating near-invariant mechanical interfaces. Positive clearance does not establish sufficient dynamic reserve.

Rate bounds `previous - a*dt <= u <= previous + a*dt` constrain commanded acceleration only. All rows are passed into the existing Cartesian QP and secondary hierarchy. The brake fallback deliberately bypasses command-rate limits: zero base twist and measured arm hold reference, then physical simulation until the velocity dwell criterion is met or a fault occurs. A stop request does not imply instantaneous stopping. Unexpected contact or severe state violation aborts simulation rather than asserting a safe stop.

The controller queries all protected pairs at each QP cycle and monitors them at 5 ms intervals (configurable integer multiple of physics step). The finite-difference approach guard triggers on closing rates greater than 5 mm/s when the braking estimate consumes remaining margin. The audit distinguishes self and obstacle margins, counts sampled violations and reports the actual stopping travel. Native contacts are checked each physics step. Policy exclusions apply to clearance only; no physics filters are changed. No positive/negative penetration gradient is invented. Invalid active witnesses, unresolved policies and unsuitable cutoffs are rejected. Finite-difference validation skips feature switches and requires actual smooth columns checked.

## Running

From repository root with existing `URDF`, `DRIVE`, `EVAL` variables:

```bash
python -m unittest discover -s tests -p test_dynamic_collision.py -v
COMMON=(--urdf "$URDF" --physics "$DRIVE/ridgeback_ur5_physics.xml" --visual "$DRIVE/ridgeback_ur5.xml" --policy configs/collision_policy.final.yaml)
python -m scripts.whole_body.validate_dynamic_braking "${COMMON[@]}" --case all --output "$EVAL/dynamic_braking"
python -m scripts.whole_body.validate_dynamic_collision "${COMMON[@]}" --case horizontal --output "$EVAL/dynamic_collision_smoke"
python -m scripts.whole_body.validate_dynamic_collision "${COMMON[@]}" --case combined --output "$EVAL/dynamic_collision_combined"
python -m scripts.whole_body.validate_dynamic_collision "${COMMON[@]}" --case wall --compare --duration 25 --output "$EVAL/dynamic_collision_wall"
python -m scripts.whole_body.validate_dynamic_collision "${COMMON[@]}" --case self --compare --duration 25 --output "$EVAL/dynamic_collision_self"
```

Use `--variant visual --viewer` to visualize actual torque-based execution. `--compare` is headless-only and is a rate-limited ordinary-QP comparator: it monitors all policy pairs, requests braking on the first sampled violation, and stops on unexpected contact. It is not an uncontrolled collision demo. The self offset is candidate 5 from the previously used seed-42 search, but its dynamic baseline may not reproduce the kinematic violation. A challenge is REVIEW if the baseline did not violate the relevant policy. No repeated random search is performed. The wall is a temporary sibling XML scene with a static box; no original assets are changed. `--box` or `--offset` can override the fixture. Optional secondary weights are supported but disabled by default to isolate collision performance and latency.

## Interpretation

`sampled_regression_passed` means the aware run preserved sampled policy clearance, passed state/QP checks, reached a measured hold and met the case-specific task/challenge conditions. It is not continuous collision safety. `tracking_envelope_satisfied` separately requires all executed tracking samples to stay inside the configured componentwise velocity error box. Overall PASS requires both. A safe sampled stop with an exceeded envelope is REVIEW. A blocked wall goal need not converge; an unobstructed goal must. A constraint construction fault is not a successful blocked task. Baseline challenge must be demonstrated for challenge coverage; a safe aware-only demonstration is not enough. `metrics.json` includes exact configuration, task status, clearance lower bounds, QP timing, tracking discrepancy and measured stopping data. NPZ traces provide per-control-period records. Braking calibration records actual stop travel, joint excursion, TCP excursion and stop duration including dwell; it does not automatically convert those into universal clearance-rate bounds.

The simulation progresses synchronously; 50 Hz simulation-time control is not hard real-time. The 40 ms delay is provisional, and previous viewer-enabled solver overruns exceeded it. Do not use the patch as a hardware safety system. Dynamic obstacle tracking, uncertainty bounds for changing witnesses, continuous swept-volume checks, reliable deadline supervision and physical braking guarantees are not implemented. Test with secondary objectives off first, then optionally enable them. Native OSQP/MuJoCo execution must be verified locally.

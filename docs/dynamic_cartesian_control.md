# Dynamic whole-body Cartesian control (phase 2)

## Scope

Use the actuated V2 MJCF, `DynamicActuatorRuntime`, the existing Mecanum traction/torque controller, the arm PD + gravity compensation controller, and `solve_qp`. No changes to prior kinematic modules, assets or gains. The simulation advances through `mj_step`; only initial placement before physics starts may change `qpos`. This phase is **not collision-policy aware**. Unexpected native contacts terminate the simulation; the contact monitor cannot detect filtered pairs or guarantee clearance. Termination is not a verified braking controller. Use flat-floor, obstacle-free fixtures only.

## Feedback and optimization

At each outer-loop update, refresh native state and compute TCP pose from the wrist body transform and the validated URDF wrist-to-TCP transform. Compute the native world-frame Jacobian at the actual TCP point with `mj_jac`. For root rotation R and yaw ψ, use the native velocity projection B: world linear rate is Rz(ψ)[vx,vy,0], root local angular velocity is Rᵀ[0,0,ωz], and the canonical six arm hinges have unit selectors. Other native rates are not commanded. The effective task Jacobian is J_native B. Unlike the previous planar kinematic solver, actual roll, pitch and height are retained in the TCP transform and Jacobian. The uncontrolled rates can still affect tracking; they are not modeled as commands or compensated as disturbances in this phase. The existing runtime uses world-z angular rate as its yaw-rate tracking metric (not exactly Euler yaw derivative under tilt).

Desired twist: V = gain * [p_target-p, Log(R_target Rᵀ)]. With task scaling S = diag(1,1,1,L,L,L), solve min 0.5 ||S(Ju-V)||² + 0.5 λ² uᵀ W u using the prior QP backend and motion constraints. In arm mode enforce zero commanded base twist; actual base can move slightly under dynamics. Velocity limits are command limits, not guarantees on measured rates.

## Reference management

Maintain a seven-joint PD target with the gripper reference held constant. At each QP update project the previous arm reference into the intersection of the joint limits and a ±lead window around measured q (anti-windup). This can cause a bounded-window reference correction, reported separately; it is not an acceleration or jerk bound. Constrain q_ref + dt*qdot in the same window and measured q + dt*qdot in joint range. Interpolate reference positions at each physics step and pass qdot as velocity reference. The actual robot is never teleported during execution. If QP fails, do not issue its invalid iterate or continue simulation. A separate dynamic stop controller is future work.

## Initial settings

- physics: 0.0005 s (2 kHz), as required by existing traction implementation
- QP: 0.02 s (50 Hz); measure latency, not a hard-real-time guarantee
- gain: 2, damping 0.05, orientation characteristic length 0.3 m
- base: 0.25 m/s, yaw 0.4 rad/s, arm 0.5 rad/s; wheel limit 12 rad/s
- reference lead: 0.06 rad; balanced normalized weighting using these speed scales
- settle for 1 s, then construct the world-frame target from the measured pose
- dwell 0.5 s with position error <10 mm, orientation error <2 degrees, base speed <0.025 m/s, yaw speed <0.05 rad/s, arm rates <0.03 rad/s
- maximum execution duration 15 s per case, not including settling

These are provisional tuning choices. No physical tracking result is claimed before native validation.

## Validation

`python -m unittest discover -s tests -p test_dynamic_cartesian.py -v`

`python -m scripts.whole_body.validate_dynamic_cartesian --urdf "$URDF" --model "$DRIVE/ridgeback_ur5_physics.xml" --case all --output "$EVAL/dynamic_cartesian_physics"`

Repeat with visual MJCF. `--viewer` displays the actual physical rollout and target marker. `--offset X Y Z` overrides the case; `--rotation-deg RX RY RZ` is a world-frame rotation vector in degrees; `--initial-arm` specifies six initial radians. Start with small targets. Native finite differences use a separate MjData and mj_integratePos to verify all nine task-Jacobian columns before control. Report JSON and NPZ trajectories include commanded and measured rates, TCP errors, tracking residual maxima/RMSE, saturation, measured state limits, reference corrections and QP latency. The peak tracking error is an empirical observation, not a bound for robust collision avoidance. QP latency misses are reported, not a pass criterion for simulated-time execution.

Reference tests use SciPy and synthetic Jacobians in the build environment. Native MuJoCo and OSQP execution require the user's local repository and dependencies. Do not infer collision safety, dynamic robustness, or guaranteed execution from these tests.

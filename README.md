# ROS 2 Mobile Manipulator

A ROS 2-based mobile manipulation platform integrating the Clearpath Ridgeback omnidirectional mobile base, Universal Robots UR5 manipulator, and Robotiq 2F-85 parallel gripper.

The platform supports Gazebo/Ignition simulation, portable robot asset generation, and torque-controlled MuJoCo simulation, providing a foundation for mobile manipulation, motion planning, robot learning, and cross-simulator validation.

<h2>Cross-Simulator Visualization</h2>

<table>
  <tr>
    <th>Gazebo/Ignition</th>
    <th>MuJoCo</th>
  </tr>
  <tr>
    <td width="50%">
      <img src="docs/media/gazebo_orbit.gif" width="100%">
    </td>
    <td width="50%">
      <img src="docs/media/mujoco_orbit.gif" width="100%">
    </td>
  </tr>
</table>

## Features

- Integrated Ridgeback, UR5, and Robotiq 2F-85 robot description with configurable URDF/Xacro modelling.
- Standalone manipulator and mobile manipulator simulation in ROS 2 Humble and Ignition Gazebo Fortress.
- Omnidirectional mobile base velocity control in Gazebo and ROS 2 joint trajectory controllers.
- Portable, ROS-independent URDF export and automated floating-base MJCF generation.
- Material-preserving visual mesh conversion, separate visual and collision geometries, and robot mass preservation checks.
- MuJoCo torque actuators with URDF-derived effort limits, joint-space PD control, and optional model-based gravity compensation.
- Tuned gripper equality constraints and targeted self-collision filtering.
- Quintic joint trajectory generation with velocity-aware duration selection.
- Validated free-space gripper opening and closing with joint tracking, contact, and constraint diagnostics.
- Validated coordinated six-joint UR5 trajectory tracking with gravity compensation and sampled reference collision checking.
- Comparative PD and PD + gravity experiments, per-joint diagnostics, JSON metrics and NPZ trajectory export.
- Interactive MuJoCo visualization and headless evaluation.

## Supported Simulators

| Simulator | Robot Format | Status |
|---|---|---|
| Gazebo / Ignition Fortress | URDF / SDF | Robot simulation and ROS 2 control supported |
| MuJoCo | MJCF | Floating-base dynamics, visualization, arm/gripper torque control, gravity compensation, and free-space arm/gripper trajectory validation |
| NVIDIA Isaac Sim / Isaac Lab | USD | Planned |

## Robot Configuration

| Component | Specification |
|---|---|
| Mobile base | Clearpath Ridgeback |
| Manipulator | Universal Robots UR5 |
| Gripper | Robotiq 2F-85 |
| Base mobility | Omnidirectional (Gazebo velocity control) |
| Arm degrees of freedom | 6 |
| Independent gripper actuation | 1 |
| Validated ROS distribution | ROS 2 Humble |
| Validated ROS operating system | Ubuntu 22.04 |

ROS 2 Jazzy / Gazebo Harmonic compatibility has not yet been validated. The generated MuJoCo assets and runtime scripts do not require a sourced ROS 2 workspace.

## Repository Structure

```text
ros2_mobile_manipulator/
├── ridgeback_description/
├── ridgeback_ur5_description/
├── ridgeback_ur5_gazebo/
├── ridgeback_ur5_bringup/
├── ridgeback_ur5_moveit_config/
├── robotiq_description/
├── ur5_robotiq_description/
│
├── assets/
│   └── ridgeback_ur5/
│       ├── urdf/
│       │   └── ridgeback_ur5.urdf
│       └── portable/
│           ├── meshes/
│           ├── ridgeback_ur5.urdf
│           ├── ridgeback_ur5.xml
│           └── ridgeback_ur5_physics.xml
│
├── scripts/
│   ├── export_urdf.py
│   ├── convert_to_mjcf.py
│   ├── view_mjcf.py
│   ├── record_gazebo_orbit.py
│   ├── record_mujoco_orbit.py
│   ├── mujoco_controller.py
│   ├── simulate_mjcf.py
│   ├── trajectory_generator.py
│   ├── track_gripper.py
│   └── track_arm.py
│
├── docs/
│   └── media/
├── outputs/                     # Generated evaluation results
│   └── evaluations/
│       ├── gripper/
│       │   └── metrics.json
│       └── arm/
│           ├── pd/
│           │   ├── metrics.json
│           │   └── trajectory.npz
│           └── pd_gravity/
│               ├── metrics.json
│               └── trajectory.npz
└── README.md
```

## 1. Gazebo Simulation

### Workspace Setup

Use Ubuntu 22.04 with ROS 2 Humble, Ignition Gazebo Fortress, the corresponding ROS–Gazebo bridge and `ign_ros2_control` integration, ROS 2 controllers, and the robot description dependencies installed.

Clone the repository into a ROS 2 workspace:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/anubhav1772/ros2_mobile_manipulator.git
cd ~/ros2_ws
```

The repository contains a root-level ROS package manifest as well as nested packages. Explicitly specify the five packages required by the simulation to avoid colcon stopping at the repository root:

```bash
colcon build --symlink-install \
    --base-paths src/ros2_mobile_manipulator/ridgeback_description \
                 src/ros2_mobile_manipulator/robotiq_description \
                 src/ros2_mobile_manipulator/ur5_robotiq_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_gazebo
```

Install missing dependencies for Humble before building. Some package manifests retain newer Gazebo dependency names or legacy dependencies; a fully automated clean-install dependency setup is not yet provided. In particular, the UR5 meshes require `ur_description`, and the standalone launch file currently imports `moveit_configs_utils`.

Source the built workspace in each new terminal used for ROS commands:

```bash
source ~/ros2_ws/install/setup.bash
ros2 pkg prefix ridgeback_ur5_gazebo
```

For the remaining commands, run from the repository root:

```bash
cd ~/ros2_ws/src/ros2_mobile_manipulator
```

### Standalone Manipulator

Launch the fixed-base UR5 manipulator with the Robotiq gripper:

```bash
ros2 launch ridgeback_ur5_gazebo bringup.launch.py
```

### Mobile Manipulator

Launch the integrated Ridgeback, UR5, and Robotiq platform:

```bash
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py
```

### Mobile Base Control

The mobile base accepts velocity commands through the `/cmd_vel` topic.

Forward movement:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

Lateral movement:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.1}}"
```

Rotational movement:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"
```

Stop the mobile base:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

The current Gazebo mobile base implementation uses direct model velocity control. Explicit mecanum wheel dynamics and wheel-ground traction modelling are planned for future development.

### Manipulator Control

Send a joint trajectory goal to the UR5 manipulator controller:

```bash
ros2 action send_goal /manipulator_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['ur_arm_shoulder_pan_joint', 'ur_arm_shoulder_lift_joint', 'ur_arm_elbow_joint', 'ur_arm_wrist_1_joint', 'ur_arm_wrist_2_joint', 'ur_arm_wrist_3_joint'], points: [{positions: [0.0, -0.5, 0.5, 0.0, 1.0, 0.0], time_from_start: {sec: 2}}]}}"
```

### Gripper Control

The Robotiq gripper exposes a joint trajectory controller through:

```text
/robotiq_2f85_controller/follow_joint_trajectory
```

Example command:

```bash
ros2 action send_goal /robotiq_2f85_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['robotiq_85_left_knuckle_joint'], points: [{positions: [0.2], time_from_start: {sec: 2}}]}}"
```

### Controller Inspection

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic list
```

## 2. Portable Robot Asset Generation

The original URDF/Xacro description serves as the canonical robot model for generating simulator-specific assets.

```text
                 URDF/Xacro
                     |
                     v
               Expanded URDF
                     |
                     v
               Portable URDF
                     |
          +----------+----------+
          |                     |
          v                     v
      MuJoCo MJCF          Isaac Sim USD
       Supported              Planned
```

### Generate the Expanded URDF

With the ROS 2 workspace sourced, execute:

```bash
mkdir -p assets/ridgeback_ur5/urdf

xacro "$(ros2 pkg prefix --share ridgeback_ur5_description)/urdf/ridgeback_ur5_description.urdf.xacro" \
    sim_ignition:=false \
    ridgeback_legacy_gazebo:=false \
    ridgeback_accessories:=false \
    > assets/ridgeback_ur5/urdf/ridgeback_ur5.urdf
```

### Export a Portable URDF

```bash
python scripts/export_urdf.py \
    --input assets/ridgeback_ur5/urdf/ridgeback_ur5.urdf \
    --output-dir assets/ridgeback_ur5/portable
```

The export utility:

- Removes ROS 2 control, Gazebo, and transmission elements at the robot root.
- Resolves ROS package and absolute mesh paths.
- Copies mesh assets into a portable directory.
- Rewrites mesh references using relative paths.
- Preserves the robot's kinematic structure and inertial properties.

Validate the exported robot description:

```bash
check_urdf assets/ridgeback_ur5/portable/ridgeback_ur5.urdf
```

The expanded URDF may contain machine-specific paths and is retained for reference and conversion traceability. The portable URDF is intended for independent simulator integration.

## 3. MuJoCo Integration

The MuJoCo conversion pipeline generates a floating-base representation of the complete mobile manipulator, including torque actuation for the UR5 and Robotiq gripper. The mobile base remains passive in MuJoCo; its drive system is not yet implemented.

### Dependencies

```bash
pip install mujoco numpy trimesh
```

A Python virtual environment is recommended. Install Assimp when regenerating the visual assets from COLLADA meshes:

```bash
sudo apt install assimp-utils
```

### Generate the Physics-Only Model

```bash
python scripts/convert_to_mjcf.py \
    --input assets/ridgeback_ur5/portable/ridgeback_ur5.urdf
```

Output:

```text
assets/ridgeback_ur5/portable/ridgeback_ur5_physics.xml
```

### Generate the Full Visual Model

```bash
python scripts/convert_to_mjcf.py \
    --input assets/ridgeback_ur5/portable/ridgeback_ur5.urdf \
    --visuals
```

Output:

```text
assets/ridgeback_ur5/portable/ridgeback_ur5.xml
```

The conversion pipeline supports:

- Floating-base joint generation and fixed-link merging.
- Gripper mimic-to-equality constraint conversion with tuned solver parameters.
- Torque motor generation using URDF effort limits.
- Targeted chassis-wheel and gripper linkage collision exclusions.
- COLLADA-to-OBJ mesh conversion and mesh coordinate-frame preservation.
- Material-wise visual mesh decomposition and original diffuse colour reconstruction.
- Visual and collision geometry separation.
- Robot mass, actuator count, and collision exclusion validation.

### Visualize the Robot

```bash
python scripts/view_mjcf.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5.xml
```

### MuJoCo Model Specifications

| Parameter | Value |
|---|---:|
| Total specified robot mass | 217.177 kg |
| Generalized position dimension (`nq`) | 24 |
| Generalized velocity dimension (`nv`) | 23 |
| Motor actuators (`nu`) | 7 |
| UR5 motor actuators | 6 |
| Robotiq master joint actuator | 1 |
| Gripper equality constraints (`neq`) | 5 |
| Nominal independent degrees of freedom | 18 |
| Explicit collision exclusions | 4 |
| Mimic constraint `solref` | `0.005 1.0` |
| Visual geometry group | 1 |
| Collision geometry group | 0 |
| Ground geometry group | 2 |
| Validated physics timestep | 0.0005 s |

The nominal independent degrees of freedom assume ideal satisfaction of the five mimic constraints. MuJoCo implements these as compliant equality constraints while retaining all 23 generalized velocity coordinates.

## 4. MuJoCo Control and Trajectory Tracking

### Joint-Space PD Control and Gravity Compensation

`scripts/mujoco_controller.py` implements joint position and velocity feedback through torque-controlled actuators:

```math
\tau = \operatorname{clip}\left(K_p(q_d-q)+K_d(\dot q_d-\dot q),\tau_{\min},\tau_{\max}\right)
```

The controller resolves joint and actuator indices by name, validates the actuator mapping, and applies torque saturation. Pure PD remains the default for backward compatibility. The optional gravity-compensated mode adds configuration-dependent feedforward torques to the six UR5 joints before saturation:

```math
\tau = \operatorname{clip}\left(K_p(q_d-q)+K_d(\dot q_d-\dot q)+g_{\mathrm{arm}}(q),\tau_{\min},\tau_{\max}\right)
```

The gravity term is obtained from MuJoCo's generalized bias forces evaluated in a separate `MjData` object using the current full floating-base configuration and zero generalized velocity:

```math
g(q)=h(q,0),\qquad h(q,v)=C(q,v)v+g(q)
```

Only the six arm DOF entries are mapped to motor torques (unit actuator gear); the gripper compensation entry is zero, and the base and wheels remain passive. This isolates gravity rather than compensating velocity-dependent bias forces or implementing full inverse dynamics.

```python
controller = JointPDController(model, gravity_compensation=True)
```

Both modes use the same diagonal gains, in shoulder pan, shoulder lift, elbow, wrist 1–3, and gripper order:

| Gain | Values |
|---|---|
| `Kp` (Nm/rad) | 100, 150, 100, 20, 15, 8, 2 |
| `Kd` (Nm·s/rad) | 10, 15, 8, 1, 0.5, 0.2, 0.05 |

The static simulation and gripper tests below retain pure PD. The coordinated arm evaluation supports both modes through `--controller pd` and `--controller pd_gravity`.

| Actuator group | Model torque limit |
|---|---:|
| Shoulder pan, shoulder lift, elbow | ±150 Nm each |
| Wrist 1, wrist 2, wrist 3 | ±28 Nm each |
| Robotiq master joint | ±50 Nm |

The gripper controller additionally applies a conservative software torque limit of ±2 Nm for initial simulation experiments. These are model/controller limits, not measured real-world gripping torque or force.

### Static Equilibrium and Contact Validation

Run the ten-second headless home-position test:

```bash
python scripts/simulate_mjcf.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5_physics.xml \
    --headless --duration 10
```

Run the dynamic simulation with the interactive viewer (close the viewer to stop):

```bash
python scripts/simulate_mjcf.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5.xml
```

The simulation reports actuator configuration, joint positions and velocities, tracking errors, commanded torques, base position, contact count, and individual gripper mimic residuals.

Targeted collision exclusions resolved unintended chassis-wheel and gripper linkage contacts at the home configuration. The initial contact count decreased from 17 to 8, and the steady-state count decreased from 20 to 8. The remaining initial contacts were wheel-ground contacts. Tuning the gripper equality constraint time constant from 20 ms to 5 ms reduced the static maximum mimic residual by approximately 91.9%.

### Quintic Trajectory Generation

`scripts/trajectory_generator.py` provides scalar and vectorized joint-space trajectories with zero velocity and acceleration at both endpoints. For normalized time `s = t / T`, the position reference is:

```math
q_d(t)=q_0+(q_f-q_0)(10s^3-15s^4+6s^5),\qquad s\in[0,1]
```

The generator returns position, velocity, and acceleration references. It also computes the minimum trajectory duration required to satisfy the specified reference velocity limits:

```math
T_{\min}=\max_i\frac{1.875\lvert q_{f,i}-q_{0,i}\rvert}{\dot q_{\max,i}}
```

The current PD controller uses position and velocity references. Acceleration references are available for future feedforward and inverse-dynamics control.

### Gripper Opening and Closing

`scripts/track_gripper.py` validates a ten-second unloaded, free-space gripper cycle while maintaining the UR5 arm at its home-position reference.

| Simulation time | Operation | Gripper reference |
|---|---|---|
| 0–1 s | Initial hold | 0.7929 rad |
| 1–4 s | Quintic opening | 0.7929 → 0.05 rad |
| 4–5 s | Open hold | 0.05 rad |
| 5–8 s | Quintic closing | 0.05 → 0.7929 rad |
| 8–10 s | Closed hold | 0.7929 rad |

The three-second movement duration satisfies the 0.5 rad/s reference velocity limit of the gripper master joint. Actual joint speed is evaluated separately; the torque controller does not impose a hard velocity constraint.

Run the headless trajectory experiment:

```bash
python scripts/track_gripper.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5_physics.xml \
    --output outputs/evaluations/gripper/metrics.json
```

Run the same experiment with interactive visualization:

```bash
python scripts/track_gripper.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5.xml \
    --viewer \
    --output outputs/evaluations/gripper/metrics_visual.json
```

The evaluation reports trajectory tracking, settled endpoint errors, reference and actual velocities, actuator saturation, mimic residuals, internal contact pairs, joint-limit violations, and mobile-base displacement. The script returns a nonzero exit status if any validation check fails.

### Gripper Validation Results

The following results were obtained using the same PD controller, 0.5 ms physics timestep, and gripper constraint parameters in both the physics-only and visual MJCF models.

| Metric | Measured | Acceptance threshold |
|---|---:|---:|
| Gripper position RMSE | 7.34 × 10⁻⁵ rad | Diagnostic |
| Maximum gripper tracking error | 1.93 × 10⁻⁴ rad | < 0.02 rad |
| Settled open-position error | 2.15 × 10⁻⁵ rad | < 0.005 rad |
| Settled closed-position error | 6.23 × 10⁻⁶ rad | < 0.005 rad |
| Maximum arm tracking error | 0.00167 rad | < 0.01 rad |
| Maximum mimic constraint residual | 7.03 × 10⁻⁴ rad | < 0.005 rad |
| Peak reference gripper speed | 0.46431 rad/s | ≤ 0.5 rad/s |
| Peak actual gripper speed | 0.46453 rad/s | ≤ 0.5 rad/s |
| Peak commanded gripper torque | 0.00175 Nm | Within ±2 Nm |
| Maximum horizontal base displacement | 0.110 mm | < 5 mm |
| Master joint-limit violation | 0 rad | < 0.001 rad |
| Gripper torque saturation | 0% | 0% |
| Unexpected internal contact pairs | 0 | 0 |
| Overall trajectory validation | **Passed** | All checks pass |

The two MJCF variants produced identical reported numerical metrics for this experiment, demonstrating consistency between the physics-only and visual assets for the tested trajectory.

These acceptance thresholds are provisional simulation engineering criteria. The results validate free-space gripper motion, home-position arm tracking, and passive base stability for this experiment. They do not establish loaded grasping performance or Gazebo–MuJoCo dynamic equivalence. Coordinated arm tracking is evaluated separately below.

### Coordinated UR5 Joint Trajectory Tracking

`scripts/track_arm.py` evaluates simultaneous six-joint motion using synchronized quintic references, with the gripper held closed and the mobile base passive. Before simulation, a separate state is used to check 201 sampled reference poses for unexpected contacts. Dynamic contacts, joint limits, torque saturation, and base motion are monitored throughout the experiment. The sampled check is not a continuous collision-free guarantee.

| Configuration | Joint positions (rad), shoulder pan through wrist 3 |
|---|---|
| Home | `[0.0, -1.57, 0.0, -1.57, 0.0, 0.0]` |
| Target | `[0.3, -1.0, -0.8, -1.2, 0.3, 0.2]` |

The gripper reference is 0.7929 rad throughout.

| Simulation time | Operation |
|---|---|
| 0–1 s | Home hold |
| 1–5 s | Coordinated quintic movement to target |
| 5–7 s | Target hold |
| 7–11 s | Coordinated quintic return |
| 11–13 s | Home hold |

Run the pure PD baseline:

```bash
python scripts/track_arm.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5_physics.xml \
    --controller pd \
    --output outputs/evaluations/arm/pd/metrics.json \
    --trajectory outputs/evaluations/arm/pd/trajectory.npz
```

The baseline completes the motion but returns a failed validation status because its peak and settled tracking errors exceed the acceptance thresholds.

Run the gravity-compensated experiment with the same gains and reference:

```bash
python scripts/track_arm.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5_physics.xml \
    --controller pd_gravity \
    --output outputs/evaluations/arm/pd_gravity/metrics.json \
    --trajectory outputs/evaluations/arm/pd_gravity/trajectory.npz
```

Interactive visual evaluation:

```bash
python scripts/track_arm.py \
    --model assets/ridgeback_ur5/portable/ridgeback_ur5.xml \
    --controller pd_gravity --viewer
```

The optional `--goal` argument accepts six arm joint positions in radians for alternative trajectories, including single-joint excursions. The evaluation utility is implemented, but independent single-joint regression tests remain pending.

### Coordinated UR5 Validation Results

Both controllers were evaluated on the physics-only MJCF using the same 13-second trajectory, gains, torque limits and 0.5 ms timestep (26,000 control steps). The pure PD baseline was retained to quantify the effect of adding gravity compensation.

| Metric | Pure PD | PD + Gravity | Acceptance threshold |
|---|---:|---:|---|
| Maximum arm tracking error (rad) | 0.199388 | 0.00231092 | < 0.05 |
| Settled target arm error (rad) | 0.196373 | 8.26963e-06 | < 0.02 |
| Settled home arm error (rad) | 0.000586479 | 3.22602e-05 | < 0.02 |
| Maximum settled arm speed (rad/s) | 0.000748307 | 0.000390941 | < 0.03 |
| Maximum gripper error (rad) | 0.0003943 | 0.000193154 | < 0.005 |
| Maximum mimic residual (rad) | 0.000702655 | 0.000702647 | < 0.005 |
| Peak shoulder lift command (Nm) | 29.939 | 18.6756 | ≤ 150 |
| Maximum horizontal base displacement (mm) | 10.9206 | 6.03554 | Diagnostic |
| Final horizontal base displacement (mm) | 0.0664842 | 0.0466865 | Diagnostic |
| Maximum base tilt (deg) | 0.0232098 | 0.022573 | < 5 |
| Unexpected contact pairs | 0 | 0 | 0 |
| Actuator torque saturation | 0% | 0% | 0% |
| Joint-limit violations (rad) | 0 | 0 | < 0.001 |
| Reference and actual velocity limits | Passed | Passed | Within limits |
| Overall validation | **Failed** | **Passed** | All checks pass |

#### Per-Joint Tracking RMSE

| Joint | Pure PD (rad) | PD + Gravity (rad) |
|---|---:|---:|
| Shoulder pan | 0.000635301 | 0.000242359 |
| Shoulder lift | 0.128478 | 0.00114601 |
| Elbow | 0.00466672 | 0.000510574 |
| Wrist 1 | 0.0168451 | 0.000261761 |
| Wrist 2 | 0.0247993 | 0.000159924 |
| Wrist 3 | 0.000328778 | 9.12135e-06 |
| Gripper | 0.000232578 | 0.000102383 |

Gravity compensation reduced the maximum arm tracking error by **98.84%** and the shoulder lift RMSE by **99.11%** without gain retuning. At the target hold (7 s), the shoulder lift feedback torque decreased from approximately −29.447 Nm to −0.004 Nm, while the gravity term supplied −18.462 Nm. The configurations differ between the two controllers, so the required holding torques are not identical.

All 12 validation checks passed with gravity compensation. The physics-only and visual MJCF variants produced identical reported metrics for the tested arm trajectory. Horizontal base displacement is diagnostic, not a pass/fail threshold, because the wheels are passive.

These results validate unloaded, free-space coordinated joint tracking for the specified trajectory. Faster motions, different configurations, payloads, individual joint regression tests, Cartesian tracking, contact-rich grasping, active base control and cross-simulator dynamic equivalence remain to be validated. Full bias compensation and computed torque control are not required to meet the current acceptance criteria.

## 5. Development Roadmap

### Robot Modelling and Simulation

- [x] Combined mobile manipulator URDF/Xacro.
- [x] ROS 2 package integration (Humble).
- [x] Gazebo mobile manipulator simulation (Fortress).
- [x] Mobile base velocity control in Gazebo.
- [x] Portable URDF export.
- [x] Floating-base MJCF generation.
- [x] Gripper equality constraints.
- [x] Material-preserving visual mesh conversion.
- [x] MuJoCo visualization.
- [x] MuJoCo arm and gripper actuator implementation.
- [x] Joint position and torque control (initial joint-space PD implementation).
- [x] Initial dynamic simulation and contact validation.
- [x] Targeted internal collision filtering.
- [x] Gripper mimic constraint stiffness tuning.
- [x] Quintic joint trajectory generator.
- [x] Free-space gripper opening and closing validation.
- [x] UR5 joint trajectory evaluation utility and sampled reference collision checking.
- [x] Pure PD baseline evaluation (tracking criteria failed).
- [x] Model-based arm gravity compensation implementation and validation.
- [x] Coordinated UR5 joint trajectory tracking validation (tested free-space trajectory).
- [x] Physics-only and visual MJCF dynamics consistency for the gripper and coordinated arm experiments.
- [ ] Individual UR5 joint trajectory regression tests.
- [ ] Extended arm tracking validation (additional configurations, faster trajectories, payloads).
- [ ] Gripper-object contact and grasping validation.
- [ ] End-effector reference frame and forward kinematics validation.
- [ ] Geometric Jacobian and damped least-squares inverse kinematics.
- [ ] Cartesian end-effector position and pose tracking.
- [ ] MuJoCo omnidirectional mobile base control.
- [ ] Coordinated mobile base and manipulator control.
- [ ] Physical mecanum wheel modelling.
- [ ] Isaac Sim USD asset generation.
- [ ] Isaac Lab environment integration.
- [ ] Cross-simulator quantitative validation.
- [ ] ROS 2 Jazzy / Gazebo Harmonic compatibility.

### Robot Learning

- [ ] Reinforcement learning environments.
- [ ] Teleoperation and demonstration collection.
- [ ] Imitation learning.
- [ ] Contact-aware world models.
- [ ] Generative robot policies.
- [ ] Vision-Language-Action model integration.

## Acknowledgements

The platform builds upon robot descriptions, meshes, and software components developed by Clearpath Robotics, Universal Robots, Robotiq, and the ROS community.

Third-party robot assets remain subject to their respective upstream licences and attribution requirements.

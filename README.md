# ROS 2 Mobile Manipulator

A ROS 2-based mobile manipulation platform integrating the Clearpath Ridgeback omnidirectional base, Universal Robots UR5 manipulator, Robotiq 2F-85 gripper, and RealSense D435i RGB-D cameras.

The platform provides a foundation for cross-simulator robot modelling, coordinated mobile manipulation, and robot learning, with Gazebo and MuJoCo support and planned Isaac Lab integration.

<h2>Cross-Simulator Visualization</h2>

<!--<table>
  <tr>
    <th>Gazebo / Ignition</th>
    <th>MuJoCo</th>
  </tr>
  <tr>
    <td width="50%"><img src="docs/media/gazebo_orbit.gif" width="100%" alt="Gazebo mobile manipulator"></td>
    <td width="50%"><img src="docs/media/mujoco_orbit.gif" width="100%" alt="MuJoCo mobile manipulator"></td>
  </tr>
</table>-->

<table>
  <tr>
    <th>Gazebo/Ignition</th>
    <th>MuJoCo</th>
  </tr>
  <tr>
    <td width="50%">
      <img src="docs/media/gazebo_orbit_camera.gif" width="100%">
    </td>
    <td width="50%">
      <img src="docs/media/mujoco_orbit_camera.gif" width="100%">
    </td>
  </tr>
</table>

## Features

- Configurable URDF/Xacro robot description and ROS 2 joint trajectory controllers.
- Standalone UR5 and mobile manipulator simulation in Ignition Gazebo Fortress.
- Omnidirectional base velocity control in Gazebo and portable URDF-to-MJCF asset generation.
- Material-preserving mesh conversion, separate collision geometries, torque actuators, and gripper mimic constraints.
- Joint-space PD control, optional arm gravity compensation, and velocity-aware quintic trajectories.
- Base and wrist-mounted RGB-D cameras with consistent optical transforms across simulators.
- Quantitative evaluation of free-space trajectories, gripper synchronization, camera extrinsics, and camera–gripper clearance.

## Platform and Simulator Support

| Component | Specification |
|---|---|
| Mobile base | Clearpath Ridgeback |
| Manipulator | UR5 (6 actuated joints) |
| Gripper | Robotiq 2F-85 (1 independent actuator) |
| Perception | Two RealSense D435i RGB-D cameras, 320 × 180 |
| ROS environment | Ubuntu 22.04 / ROS 2 Humble |

| Simulator | Format | Support |
|---|---|---|
| Ignition Gazebo Fortress | URDF / SDF | Base velocity control, arm/gripper trajectories, RGB-D |
| MuJoCo | MJCF | Floating-base dynamics, arm/gripper torque control, RGB-D, validation |
| Isaac Sim / Isaac Lab | USD | Planned |

Gazebo currently uses direct model velocity control for the base, rather than explicit mecanum wheel actuation. The MuJoCo base is passive. ROS 2 Jazzy / Gazebo Harmonic compatibility has not been validated.

## 1. Gazebo Simulation

### Workspace Setup

Install ROS 2 Humble, Ignition Gazebo Fortress, the ROS–Gazebo bridge, `ign_ros2_control`, ROS 2 controllers, and robot description dependencies. The UR5 and camera descriptions require `ur_description` and `realsense2_description`; the standalone launch also imports `moveit_configs_utils`. Some package manifests retain legacy or newer Gazebo dependency names, so additional Humble-specific dependency setup may be necessary.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/anubhav1772/ros2_mobile_manipulator.git
cd ~/ros2_ws

colcon build --symlink-install \
    --base-paths src/ros2_mobile_manipulator/ridgeback_description \
                 src/ros2_mobile_manipulator/robotiq_description \
                 src/ros2_mobile_manipulator/ur5_robotiq_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_description \
                 src/ros2_mobile_manipulator/ridgeback_ur5_gazebo

source install/setup.bash
cd src/ros2_mobile_manipulator
```

Explicit package paths avoid colcon stopping at the repository's root-level package manifest. Source the workspace in each new ROS terminal (or source the corresponding overlay if using custom build/install directories). Run subsequent commands from the repository root.

### Launch

```bash
# Standalone fixed-base UR5 and gripper
ros2 launch ridgeback_ur5_gazebo bringup.launch.py

# Mobile manipulator without cameras
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py enable_cameras:=false

# Mobile manipulator with RGB-D cameras
ros2 launch ridgeback_ur5_gazebo mobile_manipulator.launch.py enable_cameras:=true
```

### Robot Control

```bash
# Base velocity: forward, lateral, angular, stop (separate commands)
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.1}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# UR5 joint trajectory
ros2 action send_goal /manipulator_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['ur_arm_shoulder_pan_joint', 'ur_arm_shoulder_lift_joint', 'ur_arm_elbow_joint', 'ur_arm_wrist_1_joint', 'ur_arm_wrist_2_joint', 'ur_arm_wrist_3_joint'], points: [{positions: [0.0, -0.5, 0.5, 0.0, 1.0, 0.0], time_from_start: {sec: 2}}]}}"

# Gripper trajectory (0.0 rad open; 0.7929 rad nominal closed)
ros2 action send_goal /robotiq_2f85_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: ['robotiq_85_left_knuckle_joint'], points: [{positions: [0.2], time_from_start: {sec: 2}}]}}"

# Diagnostics
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /ridgeback/gripper_joint_states --once
```

## 2. Portable Assets and MuJoCo

The canonical Xacro description is expanded into a portable URDF with relative mesh paths, then converted to MJCF. The converter preserves mass and visual materials, merges fixed links, restores gripper mimic relationships as equality constraints, and generates torque actuators and camera transforms.

```bash
pip install mujoco numpy trimesh
sudo apt install assimp-utils
```

Use a Python virtual environment. The generated MJCF assets and runtime scripts do not require a sourced ROS workspace; URDF regeneration does.

### Asset Generation

Two model variants are retained:

| Directory under `assets/` | Configuration |
|---|---|
| `ridgeback_ur5/` | Camera-free control baseline |
| `ridgeback_ur5_camera/` | Camera-enabled robot |

Generate the camera-enabled variant with the ROS workspace sourced:

```bash
ASSET=assets/ridgeback_ur5_camera
mkdir -p "$ASSET/urdf"

xacro "$(ros2 pkg prefix --share ridgeback_ur5_description)/urdf/ridgeback_ur5_description.urdf.xacro" \
    sim_ignition:=false ridgeback_legacy_gazebo:=false \
    ridgeback_accessories:=false enable_cameras:=true \
    > "$ASSET/urdf/ridgeback_ur5.urdf"

python scripts/export_urdf.py \
    --input "$ASSET/urdf/ridgeback_ur5.urdf" --output-dir "$ASSET/portable"
check_urdf "$ASSET/portable/ridgeback_ur5.urdf"

python scripts/convert_to_mjcf.py --input "$ASSET/portable/ridgeback_ur5.urdf"
python scripts/convert_to_mjcf.py --input "$ASSET/portable/ridgeback_ur5.urdf" --visuals
```

This produces `ridgeback_ur5_physics.xml` and `ridgeback_ur5.xml` in `portable/`. To generate a camera-free model, use a separate output directory and `enable_cameras:=false`. The existing baseline assets are retained for comparison with earlier experiments.

### Visualization

```bash
python scripts/view_mjcf.py --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5.xml
```

| MJCF parameter | Camera-free baseline | Camera-enabled |
|---|---:|---:|
| Robot mass (kg) | 217.177 | 217.488 |
| Generalized positions / velocities | 24 / 23 | 24 / 23 |
| Torque actuators | 7 | 7 |
| Gripper equality constraints | 5 | 5 |
| Cameras | 0 | 2 |

## 3. Control and Trajectory Validation

The MuJoCo controller uses joint-space PD feedback with torque saturation and optional gravity compensation for the six UR5 joints:

```math
\tau = \mathrm{clip}\left(K_p(q_d-q)+K_d(\dot q_d-\dot q)+g_{\mathrm{arm}}(q),\tau_{\min},\tau_{\max}\right)
```

The gravity term is zero in pure PD mode. In gravity-compensated mode, it is obtained from MuJoCo's bias forces at zero generalized velocity. Quintic position and velocity references are generated with velocity-aware movement durations. The base remains passive in these experiments.

```bash
BASE=assets/ridgeback_ur5/portable
CAM=assets/ridgeback_ur5_camera/portable

# Home-position dynamics
python scripts/simulate_mjcf.py --model "$BASE/ridgeback_ur5_physics.xml" --headless --duration 10

# Camera-enabled unloaded gripper cycle
python scripts/track_gripper.py --model "$CAM/ridgeback_ur5.xml" --viewer \
    --output outputs/evaluations/cameras/gripper/metrics.json

# Original six-joint UR5 trajectory: pure PD baseline (tracking criteria fail)
python scripts/track_arm.py --model "$BASE/ridgeback_ur5_physics.xml" --controller pd \
    --output outputs/evaluations/arm/pd/metrics.json \
    --trajectory outputs/evaluations/arm/pd/trajectory.npz

# Same trajectory with gravity compensation
python scripts/track_arm.py --model "$BASE/ridgeback_ur5_physics.xml" --controller pd_gravity \
    --output outputs/evaluations/arm/pd_gravity/metrics.json \
    --trajectory outputs/evaluations/arm/pd_gravity/trajectory.npz
```

### Validation Results

| Experiment | Measured result | Status |
|---|---|---|
| UR5 coordinated tracking, pure PD (baseline) | Peak error 0.199388 rad | Failed |
| UR5 coordinated tracking, PD + gravity (baseline) | Peak error 0.002311 rad | Passed |
| Gripper cycle (camera-free baseline) | RMSE 7.34 × 10⁻⁵ rad | Passed |
| Gripper cycle (camera-enabled) | RMSE 6.45 × 10⁻⁵ rad; peak mimic residual 7.10 × 10⁻⁶ rad | Passed |

Gravity compensation reduced the maximum arm tracking error by 98.84% on the original camera-free model without gain retuning. The camera-enabled gripper cycle completed with no unexpected internal contacts, joint-limit violations, or actuator saturation. Results are available in [`outputs/evaluations/`](outputs/evaluations/).

These are unloaded, free-space tests, not loaded grasping or real-hardware validation. Coordinated arm regression on the updated camera-enabled model remains pending.

## 4. RGB-D Perception

The platform includes base and upper wrist-mounted D435i cameras using shared sensor configuration, explicit optical frames, and registered RGB-D observations. The simulation uses idealized depth sensing rather than a complete physical stereo/infrared sensor model.

<table>
  <tr><th>Base camera</th><th>Wrist camera</th></tr>
  <tr>
    <td width="50%"><img src="outputs/evaluations/cameras/mujoco_visual/base_d435i_rgb.png" width="100%" alt="Base RGB observation"></td>
    <td width="50%"><img src="outputs/evaluations/cameras/mujoco_visual/wrist_d435i_rgb.png" width="100%" alt="Wrist RGB observation"></td>
  </tr>
  <tr>
    <td><img src="outputs/evaluations/cameras/mujoco_visual/base_d435i_depth_preview.png" width="100%" alt="Base depth preview"></td>
    <td><img src="outputs/evaluations/cameras/mujoco_visual/wrist_d435i_depth_preview.png" width="100%" alt="Wrist depth preview"></td>
  </tr>
</table>

Inspect Gazebo camera topics under `/base_d435i/` and `/wrist_d435i/` with `rqt_image_view`. Each provides RGB, depth and camera information topics (`image`, `depth_image`, `camera_info`).

```bash
python scripts/validate_mujoco_cameras.py \
    --model assets/ridgeback_ur5_camera/portable/ridgeback_ur5.xml \
    --urdf assets/ridgeback_ur5_camera/portable/ridgeback_ur5.urdf \
    --output outputs/evaluations/cameras/mujoco_visual
```

| Validation | Result |
|---|---|
| Gazebo and MuJoCo RGB-D capture | Passed |
| MuJoCo camera extrinsic preservation | Passed (numerical precision) |
| Wrist camera clearance from moving gripper | 65.41 mm |
| Wrist camera clearance from complete gripper assembly | 15.02 mm |

Clearance was evaluated at 201 sampled gripper configurations using the simplified collision geometries, with a provisional 5 mm acceptance threshold. This is not a continuous collision guarantee or full-arm workspace validation.

See [Camera Integration](docs/camera_integration.md) for sensor configuration and validation procedures and [camera evaluation results](outputs/evaluations/cameras/) for recorded metrics.

## Repository Structure

```text
ridgeback_description/          # Mobile base description
ridgeback_ur5_description/      # Combined robot and sensors
ridgeback_ur5_gazebo/           # Simulation and controllers
ur5_robotiq_description/        # Arm and gripper integration
robotiq_description/            # Gripper description
assets/                         # Portable robot assets and test objects
scripts/                        # Conversion, control and validation
outputs/evaluations/            # Quantitative experiment results
docs/                           # Integration documentation and media
```

## Development Roadmap

- [x] Integrated robot description and ROS 2/Gazebo simulation.
- [x] Portable URDF and MuJoCo MJCF generation.
- [x] Joint-space control, gravity compensation and free-space trajectory validation.
- [x] Base and wrist RGB-D integration across Gazebo and MuJoCo.
- [ ] LiDAR integration and omnidirectional base dynamics.
- [ ] Cartesian control, coordinated mobile manipulation and grasping.
- [ ] Isaac Sim / Isaac Lab integration and cross-simulator evaluation.
- [ ] Reinforcement learning, teleoperation and imitation learning.
- [ ] World models and Vision-Language-Action policies.

## Acknowledgements

This platform builds upon robot descriptions, meshes and software from Clearpath Robotics, Universal Robots, Robotiq, Intel RealSense, and the ROS community. Third-party assets remain subject to their respective upstream licences and attribution requirements.

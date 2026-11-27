# ROS 2 Mobile Manipulator

A ROS 2-based mobile manipulation platform integrating the Clearpath Ridgeback omnidirectional mobile base, Universal Robots UR5 manipulator, and Robotiq 2F-85 parallel gripper.

The platform supports Gazebo/Ignition simulation, portable robot asset generation, and MuJoCo integration, providing a foundation for mobile manipulation, motion planning, robot learning, and cross-simulator validation.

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

- Integrated Ridgeback, UR5, and Robotiq 2F-85 robot description.
- Configurable URDF/Xacro-based robot modelling.
- ROS 2 Humble and Ignition Gazebo Fortress integration.
- Standalone manipulator and mobile manipulator simulation.
- Omnidirectional mobile base velocity control.
- ROS 2 joint trajectory controllers.
- Portable, ROS-independent URDF export.
- Automated URDF-to-MJCF conversion.
- Floating-base MuJoCo model with gripper mimic constraints.
- Material-preserving visual mesh conversion.
- Separate visual and collision geometries.
- Robot mass preservation checks during asset conversion.
- Interactive MuJoCo visualization.

## Supported Simulators

| Simulator | Robot Format | Status |
|---|---|---|
| Gazebo / Ignition Fortress | URDF / SDF | Supported |
| MuJoCo | MJCF | Robot model and visualization supported |
| NVIDIA Isaac Sim / Isaac Lab | USD | Planned |

## Robot Configuration

| Component | Specification |
|---|---|
| Mobile base | Clearpath Ridgeback |
| Manipulator | Universal Robots UR5 |
| Gripper | Robotiq 2F-85 |
| Base mobility | Omnidirectional |
| Arm degrees of freedom | 6 |
| Independent gripper actuation | 1 |
| Middleware | ROS 2 Humble |
| Operating system | Ubuntu 22.04 |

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
│   └── view_mjcf.py
│
└── README.md
```

## 1. Gazebo Simulation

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

The current mobile base implementation uses direct model velocity control. Explicit mecanum wheel dynamics and wheel-ground traction modelling are planned for future development.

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
```

```bash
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

- Removes ROS 2 control and transmission elements.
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

The MuJoCo conversion pipeline generates a floating-base representation of the complete mobile manipulator.

### Dependencies

```bash
pip install mujoco numpy trimesh
```

Install Assimp for COLLADA mesh conversion:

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

- Floating-base joint generation.
- Fixed-link merging.
- Gripper mimic-to-equality constraint conversion.
- COLLADA-to-OBJ mesh conversion.
- Mesh coordinate-frame preservation.
- Material-wise visual mesh decomposition.
- Original diffuse colour reconstruction.
- Visual and collision geometry separation.
- Robot mass preservation validation.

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
| Gripper equality constraints | 5 |
| Independent mechanical degrees of freedom | 18 |
| Visual geometry group | 1 |
| Collision geometry group | 0 |
| Ground geometry group | 2 |

The current MJCF provides the robot's mechanical and visual representation. Actuator implementation, dynamic simulation, and controller validation are under development.

## 4. Development Roadmap

### Robot Modelling and Simulation

- [x] Combined mobile manipulator URDF/Xacro.
- [x] ROS 2 package integration.
- [x] Gazebo mobile manipulator simulation.
- [x] Mobile base velocity control.
- [x] Portable URDF export.
- [x] Floating-base MJCF generation.
- [x] Gripper equality constraints.
- [x] Material-preserving visual mesh conversion.
- [x] MuJoCo visualization.
- [ ] MuJoCo actuator implementation.
- [ ] Joint position and torque control.
- [ ] Dynamic simulation and contact validation.
- [ ] Cartesian end-effector control.
- [ ] Coordinated mobile base and manipulator control.
- [ ] Physical mecanum wheel modelling.
- [ ] Isaac Sim USD asset generation.
- [ ] Isaac Lab environment integration.
- [ ] Cross-simulator validation.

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

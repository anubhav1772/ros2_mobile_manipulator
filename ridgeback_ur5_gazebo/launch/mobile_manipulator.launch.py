import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Package directories
    sim_dir = Path(get_package_share_directory("ridgeback_ur5_gazebo"))
    description_dir = Path(get_package_share_directory("ridgeback_ur5_description"))
    gz_dir = Path(get_package_share_directory("ros_gz_sim"))

    # Robot and simulation configuration
    xacro_file = str(description_dir / "urdf/ridgeback_ur5_description.urdf.xacro")
    controller_file = str(sim_dir / "config/ur5_2f85_controllers.yaml")
    # world = str(sim_dir / "worlds/empty_world.sdf")


    # Initial robot position
    x = LaunchConfiguration("position_x")
    y = LaunchConfiguration("position_y")
    z = LaunchConfiguration("position_z")
    yaw = LaunchConfiguration("orientation_yaw")
    enable_cameras = LaunchConfiguration("enable_cameras")
    enable_base_camera = LaunchConfiguration("enable_base_camera")
    enable_wrist_camera = LaunchConfiguration("enable_wrist_camera")
    enable_3d_lidar = LaunchConfiguration("enable_3d_lidar")
    world = LaunchConfiguration("world")

    # Generate robot description
    description = Command([
        FindExecutable(name="xacro"), " ", xacro_file,
        " ridgeback_legacy_gazebo:=false",
        " ridgeback_accessories:=false",
        " controller_file:=", controller_file,
        " enable_cameras:=", enable_cameras,
        " sim_ignition:=true",
        " enable_base_camera:=", enable_base_camera,
        " enable_wrist_camera:=", enable_wrist_camera,
        " enable_3d_lidar:=", enable_3d_lidar,
    ])

    robot_description = ParameterValue(description, value_type=str)

    # Launch Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz_dir / "launch/gz_sim.launch.py")),
        launch_arguments={"gz_args": [world, " -r -v 3"]}.items(),
    )

    # Robot state publisher
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    # Spawn mobile manipulator
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", "empty",
            "-topic", "/robot_description",
            "-name", "ridgeback_ur5_mobile",
            "-x", x,
            "-y", y,
            "-z", z,
            "-Y", yaw,
        ],
    )

    # ROS 2 <-> Gazebo communication
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            "/ridgeback/base_joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model",
            "/ridgeback/gripper_joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model",
        ],
        remappings=[("/ridgeback/base_joint_states", "/joint_states")],
    )

    # Camera topics are bridged only for the camera-enabled configuration.
    def camera_bridge(name, enabled):
        return Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name=f"{name}_bridge",
            condition=IfCondition(enabled),
            output="screen",
            arguments=[
                f"/{name}/{topic}@{ros_type}[{ign_type}"
                for topic, ros_type, ign_type in (
                    ("image", "sensor_msgs/msg/Image", "ignition.msgs.Image"),
                    ("depth_image", "sensor_msgs/msg/Image", "ignition.msgs.Image"),
                    ("camera_info", "sensor_msgs/msg/CameraInfo", "ignition.msgs.CameraInfo"),
                )
            ],
        )


    base_camera_bridge = camera_bridge("base_d435i", enable_base_camera)
    wrist_camera_bridge = camera_bridge("wrist_d435i", enable_wrist_camera)

    lidar_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="front_lidar_bridge",
        condition=IfCondition(enable_3d_lidar),
        output="screen",
        arguments=[
            "/front_lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked",
        ],
    )

    # Controller spawner
    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "60"],
            output="screen",
        )

    joint_states = spawner("joint_state_broadcaster")
    arm = spawner("manipulator_controller")
    gripper = spawner("robotiq_2f85_controller")

    # Only start the next controller if the previous process succeeds
    def after_success(next_action, label):
        def callback(event, context):
            if event.returncode == 0:
                return [next_action]

            return [LogInfo(msg=f"{label} failed (exit {event.returncode}).")]

        return callback

    # Sequential controller initialization
    handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=after_success(joint_states, "Robot spawn"),
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_states,
                on_exit=after_success(arm, "Joint state broadcaster"),
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=arm,
                on_exit=after_success(gripper, "Arm controller"),
            )
        ),
    ]

    # Gazebo mesh resource paths
    resource_dirs = sorted({
        str(Path(get_package_share_directory(pkg)).parent)
        for pkg in (
            "ridgeback_description",
            "ur5_robotiq_description",
            "robotiq_description",
            "realsense2_description",
            "velodyne_description",
        )
    })

    resource_paths = [
        AppendEnvironmentVariable(name=var, value=path, separator=os.pathsep)
        for var in ("IGN_GAZEBO_RESOURCE_PATH", "GZ_SIM_RESOURCE_PATH")
        for path in resource_dirs
    ]

    return LaunchDescription([
        DeclareLaunchArgument("position_x", default_value="0.0"),
        DeclareLaunchArgument("position_y", default_value="0.0"),
        DeclareLaunchArgument("position_z", default_value="0.026"),
        DeclareLaunchArgument("orientation_yaw", default_value="0.0"),
        DeclareLaunchArgument("enable_cameras", default_value="false"),
        DeclareLaunchArgument("enable_base_camera", default_value=enable_cameras),
        DeclareLaunchArgument("enable_wrist_camera", default_value=enable_cameras),
        DeclareLaunchArgument("enable_3d_lidar", default_value="false"),
        DeclareLaunchArgument("world", default_value=str(sim_dir / "worlds/empty_world.sdf")),
        
        *resource_paths,

        gazebo,
        state_publisher,
        bridge,
        base_camera_bridge,
        wrist_camera_bridge,
        lidar_bridge,

        *handlers,

        TimerAction(period=20.0, actions=[spawn_robot]),
    ])

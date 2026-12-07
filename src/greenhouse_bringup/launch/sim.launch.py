"""Start the greenhouse complex world, spawn the robot at the charging dock and bridge its topics.

This is the shared base that mapping.launch.py and navigation.launch.py include. On its own it
opens RViz with the odom frame fixed, for driving around with teleop in a second terminal:
    ros2 run greenhouse_behavior wasd_teleop

Robot interface (all on simulation time):
    /scan   sensor_msgs/LaserScan      frame lidar_link
    /odom   nav_msgs/Odometry          odom -> base_footprint (also published on /tf)
    /imu    sensor_msgs/Imu            frame imu_link
    /cmd_vel geometry_msgs/Twist       (ROS -> Gazebo)
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("greenhouse_bringup")
    description_share = get_package_share_directory("greenhouse_description")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    yaw = LaunchConfiguration("yaw")
    bridge_odom_tf = LaunchConfiguration("bridge_odom_tf")

    xacro_file = os.path.join(description_share, "urdf", "greenhouse_bot.urdf.xacro")
    # Process xacro in Python (a shell 'xacro <path>' command breaks on paths with spaces)
    robot_description = xacro.process_file(xacro_file).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        # gz_sim.launch.py runs gz through a shell: quote the world path (it may contain spaces)
        launch_arguments={
            "gz_args": [
                PythonExpression(
                    ["'-s --headless-rendering ' if '", headless, "' == 'true' else ''"]
                ),
                '-r "',
                world,
                '"',
            ],
            "on_exit_shutdown": "true",
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "greenhouse_bot",
            "-x",
            x,
            "-y",
            y,
            "-z",
            "0.05",
            "-Y",
            yaw,
        ],  # fmt: skip
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        remappings=[
            (
                "/tf",
                PythonExpression(
                    ["'/tf' if '", bridge_odom_tf, "' == 'true' else '/tf/gazebo_raw'"]
                ),
            ),
        ],
        parameters=[
            {
                "config_file": os.path.join(bringup_share, "config", "bridge.yaml"),
                "use_sim_time": True,
            }
        ],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(rviz),
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(bringup_share, "worlds", "greenhouse_complex.sdf"),
                description="Gazebo world file",
            ),
            DeclareLaunchArgument(
                "headless", default_value="false", description="Run Gazebo server only (no GUI)"
            ),
            DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=os.path.join(bringup_share, "rviz", "sim.rviz"),
                description="RViz config file",
            ),
            DeclareLaunchArgument(
                "bridge_odom_tf",
                default_value="true",
                choices=["true", "false"],
                description="Publish Gazebo odometry TF on /tf",
            ),
            # Parked at the charging dock (west wall of the charging room), facing east
            DeclareLaunchArgument("x", default_value="0.9"),
            DeclareLaunchArgument("y", default_value="4.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            # Keep gz-transport on loopback: VPN interfaces (e.g. Cloudflare WARP) otherwise break
            # discovery and the robot is never spawned ("Requesting list of world names" forever)
            SetEnvironmentVariable("GZ_IP", "127.0.0.1"),
            gazebo,
            robot_state_publisher,
            spawn_robot,
            bridge,
            rviz_node,
        ]
    )

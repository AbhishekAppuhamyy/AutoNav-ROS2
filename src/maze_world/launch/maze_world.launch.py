#!/usr/bin/env python3
"""
Launch Gazebo Harmonic with the custom 6x6 Figure 1 maze world and spawn TurtleBot3 Burger.
Starts:
  1. Gazebo server (gz sim -r -s) with maze.world
  2. Gazebo GUI client (gz sim -g), controlled by launch argument `gui:=true|false`
  3. robot_state_publisher (URDF / TF tree for TurtleBot3 Burger)
  4. spawn_turtlebot3.launch.py (spawns Burger at (-0.75, -1.25) and bridges /clock, /scan, /odom, /tf, /imu, /cmd_vel)
  5. Ground-truth pose bridge (/world/maze_world/dynamic_pose/info) so RViz2 and Gazebo never desynchronize on wheel slip
"""

import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    os.environ.setdefault("TURTLEBOT3_MODEL", "burger")
    # Clean up any orphaned Gazebo, bridge, or helper processes from previous sessions
    subprocess.run(["pkill", "-9", "-f", "[g]z_tools_vendor/bin/gz sim"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "[r]os_gz_bridge/parameter_bridge"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "[g]oal_interface/goal_manager"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "[a]sync_slam_toolbox_node"], stderr=subprocess.DEVNULL)

    tb3_gazebo = get_package_share_directory("turtlebot3_gazebo")
    tb3_launch_dir = os.path.join(tb3_gazebo, "launch")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    maze_world_pkg = get_package_share_directory("maze_world")
    world_path = os.path.join(maze_world_pkg, "worlds", "maze.world")

    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    x_pose = LaunchConfiguration("x_pose", default="-0.75")
    y_pose = LaunchConfiguration("y_pose", default="-1.25")
    gui = LaunchConfiguration("gui", default="true")

    declare_x_pose = DeclareLaunchArgument(
        "x_pose", default_value="-0.75", description="Initial robot X coordinate in maze world frame"
    )
    declare_y_pose = DeclareLaunchArgument(
        "y_pose", default_value="-1.25", description="Initial robot Y coordinate in maze world frame"
    )
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use Gazebo simulation clock"
    )
    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="Launch Gazebo GUI client window"
    )

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": ["-r -s -v2 ", world_path], "on_exit_shutdown": "true"}.items(),
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-g -v2 ", "on_exit_shutdown": "true"}.items(),
        condition=IfCondition(gui),
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, "robot_state_publisher.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, "spawn_turtlebot3.launch.py")
        ),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items(),
    )

    ground_truth_pose_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ground_truth_pose_bridge",
        arguments=[
            "/world/maze_world/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
        ],
        output="log",
    )

    set_tb3_models = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.path.join(tb3_gazebo, "models")
    )
    set_maze_models = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.path.join(maze_world_pkg, "models")
    )

    ld = LaunchDescription()
    ld.add_action(declare_x_pose)
    ld.add_action(declare_y_pose)
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_gui)
    ld.add_action(set_tb3_models)
    ld.add_action(set_maze_models)
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(spawn_turtlebot_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(ground_truth_pose_bridge)

    return ld

#!/usr/bin/env python3
"""
SLAM Launch File for IE4060 Assignment 02 (ROS 2 Jazzy).
Starts:
  1. Gazebo Harmonic Simulation (`maze_world.launch.py`) with 6x6 Maze & TurtleBot3 Burger (`launch_sim:=true` by default)
  2. slam_toolbox (online asynchronous LiDAR SLAM) with config/slam_params.yaml
  3. RViz2 configured for live occupancy grid mapping and visualization
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("maze_navigation")
    maze_world_share = get_package_share_directory("maze_world")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    default_slam_params = os.path.join(pkg_share, "config", "slam_params.yaml")
    default_rviz = os.path.join(pkg_share, "rviz", "slam.rviz")

    launch_sim = LaunchConfiguration("launch_sim", default="true")
    gui = LaunchConfiguration("gui", default="true")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    use_rviz = LaunchConfiguration("use_rviz", default="true")
    auto_explore = LaunchConfiguration("auto_explore", default="true")
    slam_params_file = LaunchConfiguration("slam_params_file", default=default_slam_params)

    declare_launch_sim = DeclareLaunchArgument(
        "launch_sim", default_value="true", description="Launch Gazebo Harmonic maze simulation automatically"
    )
    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="Launch Gazebo GUI window"
    )
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use Gazebo simulation clock"
    )
    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="true", description="Launch RViz2 for live map visualization"
    )
    declare_auto_explore = DeclareLaunchArgument(
        "auto_explore",
        default_value="true",
        description="Automatically drive through all maze corridors to build the SLAM map (also supports RViz2 clicks & teleop_keyboard)",
    )
    declare_slam_params = DeclareLaunchArgument(
        "slam_params_file", default_value=default_slam_params, description="Path to SLAM Toolbox parameters YAML"
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(maze_world_share, "launch", "maze_world.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "gui": gui,
        }.items(),
        condition=IfCondition(launch_sim),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params_file,
        }.items(),
    )

    goal_manager_node = Node(
        package="goal_interface",
        executable="goal_manager",
        name="goal_manager",
        parameters=[{
            "use_sim_time": use_sim_time,
            "broadcast_tf": False,
            "auto_explore": auto_explore,
        }],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        declare_launch_sim,
        declare_gui,
        declare_use_sim_time,
        declare_use_rviz,
        declare_auto_explore,
        declare_slam_params,
        sim_launch,
        slam_launch,
        goal_manager_node,
        rviz_node,
    ])

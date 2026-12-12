#!/usr/bin/env python3
"""
Launch file for Deep Q-Learning (Double DQN) Autonomous Navigation in Gazebo (ROS 2 Jazzy).
Starts:
  1. Gazebo Harmonic Simulation (`maze_world.launch.py`) when `launch_sim:=true` (default)
  2. dqn_navigation_node (with subgoal_mode:=true|false)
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
    maze_world_share = get_package_share_directory("maze_world")
    maze_nav_share = get_package_share_directory("maze_navigation")
    default_rviz = os.path.join(maze_nav_share, "rviz", "slam.rviz")
    default_map = os.path.join(maze_nav_share, "maps", "maze_map.yaml")

    launch_sim = LaunchConfiguration("launch_sim", default="true")
    gui = LaunchConfiguration("gui", default="true")
    use_rviz = LaunchConfiguration("use_rviz", default="true")
    subgoal_mode = LaunchConfiguration("subgoal_mode", default="true")
    auto_demo = LaunchConfiguration("auto_demo", default="true")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    declare_launch_sim = DeclareLaunchArgument(
        "launch_sim", default_value="true", description="Launch Gazebo Harmonic maze simulation automatically"
    )
    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="Launch Gazebo GUI window"
    )
    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="true", description="Launch RViz2 for live DQN path visualization"
    )
    declare_subgoal = DeclareLaunchArgument(
        "subgoal_mode", default_value="true", description="Use hierarchical subgoal DQN mode"
    )
    declare_auto_demo = DeclareLaunchArgument(
        "auto_demo", default_value="true", description="Automatically run 3-goal DQN benchmark on startup"
    )
    declare_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use Gazebo simulation clock"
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

    map_server_node = Node(
        package="nav2_map_server",
        executable="map_saver_server" if False else "map_server",
        name="map_server",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time, "yaml_filename": default_map}],
    )

    map_lifecycle_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_dqn_map",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"autostart": True},
            {"node_names": ["map_server"]},
        ],
    )

    dqn_node = Node(
        package="maze_dqn",
        executable="dqn_navigation",
        name="dqn_navigation_node",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"subgoal_mode": subgoal_mode},
            {"auto_demo": auto_demo},
        ],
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
        declare_use_rviz,
        declare_subgoal,
        declare_auto_demo,
        declare_sim_time,
        sim_launch,
        map_server_node,
        map_lifecycle_node,
        dqn_node,
        rviz_node,
    ])

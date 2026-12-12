#!/usr/bin/env python3
"""
Autonomous Navigation Launch File for IE4060 Assignment 02 (ROS 2 Jazzy).
Starts Everything in One Command:
  1. Gazebo Harmonic Simulation (`maze_world.launch.py`) with 6x6 Maze & TurtleBot3 Burger (`launch_sim:=true` by default)
  2. Nav2 Bringup (map_server, amcl, planner_server, controller_server, bt_navigator, behavior_server, velocity_smoother)
     - Supports both Dijkstra (`use_astar:=false`, default) and A* (`use_astar:=true`)
  3. RViz2 pre-configured with Map, Global/Local Costmaps, LaserScan, Paths, and Goal Click tools
  4. Goal Manager node (`goal_interface/goal_manager`) for single-click `/clicked_point` navigation
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_share = get_package_share_directory("maze_navigation")
    maze_world_share = get_package_share_directory("maze_world")
    nav2_bringup_share = get_package_share_directory("nav2_bringup")

    default_map = os.path.join(pkg_share, "maps", "maze_map.yaml")
    default_params = os.path.join(pkg_share, "config", "nav2_params.yaml")
    default_rviz = os.path.join(pkg_share, "rviz", "nav2.rviz")

    launch_sim_arg = DeclareLaunchArgument(
        "launch_sim",
        default_value="true",
        description="Launch Gazebo Harmonic maze simulation and TurtleBot3 Burger automatically",
    )
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch Gazebo GUI window when launch_sim is true",
    )
    map_arg = DeclareLaunchArgument(
        "map", default_value=default_map, description="Full path to occupancy grid map YAML"
    )
    params_arg = DeclareLaunchArgument(
        "params_file", default_value=default_params, description="Full path to Nav2 parameters YAML"
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use Gazebo simulation clock"
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="true", description="Launch RViz2 visualization"
    )
    use_astar_arg = DeclareLaunchArgument(
        "use_astar",
        default_value="false",
        description="NavFn global planner algorithm: false = Dijkstra, true = A*",
    )
    use_goal_manager_arg = DeclareLaunchArgument(
        "use_goal_manager",
        default_value="true",
        description="Launch goal_manager node to enable single-click Publish Point navigation in RViz2",
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(maze_world_share, "launch", "maze_world.launch.py")
        ),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("launch_sim")),
    )

    configured_params = RewrittenYaml(
        source_file=LaunchConfiguration("params_file"),
        root_key="",
        param_rewrites={"use_astar": LaunchConfiguration("use_astar")},
        convert_types=True,
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": configured_params,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": "true",
        }.items(),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    goal_manager_node = Node(
        package="goal_interface",
        executable="goal_manager",
        name="goal_manager",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_goal_manager")),
    )

    return LaunchDescription([
        launch_sim_arg,
        gui_arg,
        map_arg,
        params_arg,
        use_sim_time_arg,
        use_rviz_arg,
        use_astar_arg,
        use_goal_manager_arg,
        sim_launch,
        nav2_launch,
        rviz_node,
        goal_manager_node,
    ])

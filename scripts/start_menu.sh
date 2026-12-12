#!/bin/bash
# Interactive Menu Launcher for IE4060 TurtleBot3 Autonomous Maze Navigation (ROS 2 Jazzy)

WORKSPACE_DIR="$HOME/ie4060_assignment02"
cd "$WORKSPACE_DIR" || exit 1

source /opt/ros/jazzy/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"
export TURTLEBOT3_MODEL=burger

stop_all() {
    echo "Stopping any running Gazebo / ROS 2 processes..."
    pkill -9 -f "[g]z sim" 2>/dev/null || true
    pkill -9 -f "[r]viz2" 2>/dev/null || true
    pkill -9 -f "[c]omponent_container" 2>/dev/null || true
    pkill -9 -f "[p]arameter_bridge" 2>/dev/null || true
    pkill -9 -f "[r]obot_state_publisher" 2>/dev/null || true
    pkill -9 -f "[g]oal_manager" 2>/dev/null || true
    pkill -9 -f "[v]iva_demo" 2>/dev/null || true
    pkill -9 -f "[c]ustom_astar_navigator" 2>/dev/null || true
    pkill -9 -f "[d]qn_navigation" 2>/dev/null || true
    pkill -9 -f "[s]lam_toolbox" 2>/dev/null || true
    sleep 2
}

while true; do
    clear
    echo "========================================================================"
    echo "   IE4060 - Autonomous Navigation of TurtleBot3 Burger (ROS 2 Jazzy)"
    echo "========================================================================"
    echo "  1) Nav2 (Dijkstra) + Gazebo + RViz2  [Click-to-Goal in RViz2]"
    echo "  2) Nav2 (Dijkstra) + Auto 3-Goal VIVA Demo [Full Automatic Run]"
    echo "  3) Nav2 (A* Search) + Gazebo + RViz2 [Click-to-Goal in RViz2]"
    echo "  4) Custom A* Path Planner + Auto 3-Goal Demo"
    echo "  5) Deep Q-Learning (Double DQN) + Auto 3-Goal Demo"
    echo "  6) LiDAR SLAM Mapping (slam_toolbox + RViz2)"
    echo "  7) Lightweight Mode (RViz2 Only + Headless Gazebo - Fast FPS)"
    echo "  8) Run Automated System Verification & Benchmark Table"
    echo "  9) Stop / Kill All Running Gazebo & ROS 2 Processes"
    echo "  0) Exit"
    echo "========================================================================"
    read -rp "Select an option [0-9]: " choice

    case "$choice" in
        1)
            stop_all
            echo "Launching Gazebo + Nav2 (Dijkstra) + RViz2..."
            echo "TIP: Wait ~8 seconds for RViz2, then click 'Publish Point' in RViz2 toolbar!"
            ros2 launch maze_navigation navigation.launch.py use_astar:=false
            ;;
        2)
            stop_all
            echo "Starting Gazebo + Nav2 (Dijkstra) + RViz2 and running 3-Goal VIVA Demo automatically..."
            ros2 launch maze_navigation navigation.launch.py use_astar:=false > /tmp/nav2_menu.log 2>&1 &
            sleep 12
            ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (Dijkstra)" -p controller:="nav2"
            read -rp "Press Enter to return to menu..."
            ;;
        3)
            stop_all
            echo "Launching Gazebo + Nav2 (A*) + RViz2..."
            ros2 launch maze_navigation navigation.launch.py use_astar:=true
            ;;
        4)
            stop_all
            echo "Starting Gazebo + Custom A* Navigator + 3-Goal VIVA Demo..."
            ros2 launch maze_world maze_world.launch.py > /tmp/gz_menu.log 2>&1 &
            sleep 7
            ros2 run maze_navigation custom_astar_navigator --ros-args -p use_sim_time:=true > /tmp/astar_menu.log 2>&1 &
            sleep 4
            ros2 run goal_interface viva_demo --ros-args -p method:="Custom A*" -p controller:="astar"
            read -rp "Press Enter to return to menu..."
            ;;
        5)
            stop_all
            echo "Starting Gazebo + Deep Q-Learning (Double DQN) + 3-Goal VIVA Demo..."
            ros2 launch maze_dqn dqn_navigation.launch.py > /tmp/dqn_menu.log 2>&1 &
            sleep 8
            ros2 run goal_interface viva_demo --ros-args -p method:="Deep Q-Learning (DQN)" -p controller:="dqn"
            read -rp "Press Enter to return to menu..."
            ;;
        6)
            stop_all
            echo "Launching Gazebo + SLAM Toolbox + RViz2 (with Automatic Maze Exploration)..."
            echo "TIP: The robot will automatically explore & map the maze! You can also click 'Publish Point' in RViz2 or open a 2nd terminal for teleop_keyboard."
            ros2 launch maze_navigation slam.launch.py
            ;;
        7)
            stop_all
            echo "Launching Lightweight Mode (Headless Gazebo Physics + RViz2 GUI)..."
            ros2 launch maze_navigation navigation.launch.py gui:=false use_astar:=false
            ;;
        8)
            ./scripts/run_tests.sh
            read -rp "Press Enter to return to menu..."
            ;;
        9)
            stop_all
            echo "All processes stopped."
            sleep 1
            ;;
        0)
            stop_all
            exit 0
            ;;
        *)
            echo "Invalid option. Press Enter to try again."
            read -r
            ;;
    esac
done

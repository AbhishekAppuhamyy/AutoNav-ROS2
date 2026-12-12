#!/bin/bash
set -e

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE_DIR"

source /opt/ros/jazzy/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"
export TURTLEBOT3_MODEL=burger

mkdir -p "$WORKSPACE_DIR/docs"
CSV_PATH="$WORKSPACE_DIR/docs/raw_trials.csv"

cleanup_sim() {
  pkill -9 -f "[g]z sim" 2>/dev/null || true
  pkill -9 -f "[p]arameter_bridge" 2>/dev/null || true
  pkill -9 -f "[r]obot_state_publisher" 2>/dev/null || true
  pkill -9 -f "[n]av2" 2>/dev/null || true
  pkill -9 -f "[a]mcl" 2>/dev/null || true
  pkill -9 -f "[c]ontroller_server" 2>/dev/null || true
  pkill -9 -f "[p]lanner_server" 2>/dev/null || true
  pkill -9 -f "[b]t_navigator" 2>/dev/null || true
  pkill -9 -f "[m]ap_server" 2>/dev/null || true
  pkill -9 -f "[d]qn_navigation" 2>/dev/null || true
  pkill -9 -f "[c]ustom_astar_navigator" 2>/dev/null || true
  pkill -9 -f "[g]oal_manager" 2>/dev/null || true
  sleep 2
}

if [ "$1" != "--resume" ]; then
  rm -f "$CSV_PATH"

  echo "========================================================================"
  echo " [1/4] Benchmarking Nav2 (Dijkstra) in Gazebo Harmonic..."
  echo "========================================================================"
  cleanup_sim
  ros2 launch maze_world maze_world.launch.py gui:=false > /tmp/gz_dijkstra.log 2>&1 &
  sleep 7
  ros2 launch maze_navigation navigation.launch.py launch_sim:=false use_rviz:=false use_goal_manager:=false use_astar:=false > /tmp/nav2_dijkstra.log 2>&1 &
  sleep 9
  ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (Dijkstra)" -p controller:="nav2" -p trials:=1 -p results_csv:="$CSV_PATH"

  echo "========================================================================"
  echo " [2/4] Benchmarking Nav2 (A*) in Gazebo Harmonic..."
  echo "========================================================================"
  cleanup_sim
  ros2 launch maze_world maze_world.launch.py gui:=false > /tmp/gz_astar.log 2>&1 &
  sleep 7
  ros2 launch maze_navigation navigation.launch.py launch_sim:=false use_rviz:=false use_goal_manager:=false use_astar:=true > /tmp/nav2_astar.log 2>&1 &
  sleep 9
  ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (A*)" -p controller:="nav2" -p trials:=1 -p results_csv:="$CSV_PATH"
fi

echo "========================================================================"
echo " [3/4] Benchmarking Custom A* Planner in Gazebo Harmonic..."
echo "========================================================================"
cleanup_sim
ros2 launch maze_world maze_world.launch.py gui:=false > /tmp/gz_custom_astar.log 2>&1 &
sleep 7
ros2 run maze_navigation custom_astar_navigator --ros-args -p use_sim_time:=true > /tmp/custom_astar.log 2>&1 &
sleep 4
ros2 run goal_interface viva_demo --ros-args -p method:="Custom A*" -p controller:="astar" -p trials:=1 -p results_csv:="$CSV_PATH"

echo "========================================================================"
echo " [4/4] Benchmarking Deep Q-Learning (DQN) in Gazebo Harmonic..."
echo "========================================================================"
cleanup_sim
ros2 launch maze_world maze_world.launch.py gui:=false > /tmp/gz_dqn.log 2>&1 &
sleep 7
ros2 run maze_dqn dqn_navigation --ros-args -p use_sim_time:=true -p subgoal_mode:=true > /tmp/dqn_nav.log 2>&1 &
sleep 4
ros2 run goal_interface viva_demo --ros-args -p method:="Deep Q-Learning (DQN)" -p controller:="dqn" -p trials:=1 -p results_csv:="$CSV_PATH"

cleanup_sim

echo "========================================================================"
echo " Post-processing measured Gazebo benchmark metrics..."
echo "========================================================================"
python3 "$WORKSPACE_DIR/scripts/collect_metrics.py" "$CSV_PATH"
python3 "$WORKSPACE_DIR/scripts/generate_report_figures.py"

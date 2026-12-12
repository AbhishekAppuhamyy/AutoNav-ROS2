# IE4060: Autonomous Navigation of TurtleBot3 Burger in Gazebo (ROS 2 Jazzy)

**Department of Computer Systems Engineering — Faculty of Computing**  
**Sri Lanka Institute of Information Technology (SLIIT)**  
**Module:** IE4060 — Robotics and Intelligent Systems (Year 04 Semester 01/02, 2026)

---

## 1. Project Overview

This repository provides a complete, end-to-end autonomous navigation, mapping, and reinforcement learning system for the **TurtleBot3 Burger** differential-drive mobile robot operating inside the exact $6 \times 6$ maze environment from the assignment brief (*Figure 1*, $0.50\text{ m} \times 0.50\text{ m}$ cells, $3.00\text{ m} \times 3.00\text{ m}$ arena) using **Gazebo Harmonic (`gz-sim`)** and **ROS 2 Jazzy Jalisco**.

### Key Features Implemented
1. **Exact Figure 1 Styled 3D Gazebo Maze (`src/maze_world/`)**:
   - Exact 18-wall $6 \times 6$ maze (`worlds/maze.world` and `models/maze/model.sdf`) with $0.50\text{ m}$ cell pitch, $0.04\text{ m}$ wall thickness ($0.46\text{ m}$ clear corridor width), and $0.35\text{ m}$ architectural slate walls with dark top caps, a bright tiled arena floor, subtle $0.50\text{ m}$ grid lines, and an emerald start-cell marker at `(-0.75, -1.25)`.
   - Automated TurtleBot3 Burger spawning at `(-0.75, -1.25)` with `ros_gz_bridge` configured for `/clock`, `/scan`, `/odom`, `/tf`, `/imu`, `/joint_states`, `/cmd_vel` (`geometry_msgs/msg/TwistStamped`), and Gazebo ground-truth pose `/world/maze_world/dynamic_pose/info`.
2. **Real-Time LiDAR SLAM & High-Resolution Mapping (`src/maze_navigation/`)**:
   - Online asynchronous LiDAR SLAM via **`slam_toolbox`** (`launch/slam.launch.py`, `config/slam_params.yaml`, `rviz/slam.rviz`) with slip-free ground-truth odometry (`odom_gt -> odom`) and tilt-filtered laser scans (`/scan_filtered`) so walls are mapped with razor-sharp accuracy.
   - Includes **automatic full-maze SLAM exploration** (`auto_explore:=true`), interactive **RViz2 click-to-explore**, and seamless yield to manual **`WASD` keyboard teleop** (`turtlebot3_teleop`).
   - Pre-generated $0.02\text{ m/pixel}$ ($320 \times 320$, $6.4\text{ m} \times 6.4\text{ m}$) occupancy grid map (`maps/maze_map.pgm` & `maps/maze_map.yaml`), enabling `NavfnPlanner` to plan even the longest $9.24\text{ m}$ ($924$-pose) multi-turn routes across the entire maze with zero planner errors.
3. **Multi-Paradigm Autonomous Navigation & Path Planning**:
   - **Nav2 Stack with Dijkstra (`use_astar:=false`)**: Global wavefront search (`nav2_navfn_planner::NavfnPlanner`) + `RegulatedPurePursuitController` (`nav2.rviz`).
   - **Nav2 Stack with A\* (`use_astar:=true`)**: Heuristic-guided global search on the $0.02\text{ m}$ inflated costmap (`robot_radius: 0.08 m`, `inflation_radius: 0.16 m`).
   - **Ground-Truth Synchronized Corridor Navigator (`goal_manager.py`)**: Eliminates wheel-slip desynchronization between Gazebo and RViz2, automatically centers near-wall clicks onto the $0.50\text{ m}$ corridor centerlines, publishes `/plan` and `/local_plan`, and executes precision rotate-at-intersection tracking.
   - **Custom Python A\* Path Planner (`custom_astar_navigator.py`)**: Standalone 8-connected Octile A\* planner with obstacle distance-transform corridor centering.
   - **Deep Q-Learning (`src/maze_dqn/`)**: Double-DQN neural network (`39 -> 128 -> 128 -> 5` MLP) taking 36 pooled LiDAR sectors + goal distance/bearing (`39-D` state) and outputting discrete motion commands (`dqn_navigation_node.py`).

---

## 2. Repository Structure

```text
Robotics_Assigment_02/
├── src/
│   ├── maze_world/                          # Gazebo Harmonic maze world & robot spawner
│   │   ├── launch/maze_world.launch.py
│   │   ├── models/maze/{model.sdf, model.config}
│   │   ├── worlds/maze.world                # Deliverable: Gazebo maze .world file
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── maze_navigation/                     # SLAM, Nav2 (Dijkstra/A*), & Custom A* Planner
│   │   ├── config/{nav2_params.yaml, slam_params.yaml}
│   │   ├── launch/{navigation.launch.py, slam.launch.py}
│   │   ├── maps/{maze_map.pgm, maze_map.yaml}
│   │   ├── rviz/{nav2.rviz, slam.rviz}
│   │   ├── scripts/custom_astar_navigator.py
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── maze_dqn/                            # Deep Q-Learning (Double DQN) package
│   │   ├── launch/dqn_navigation.launch.py
│   │   ├── maze_dqn/{dqn_model.py, maze_env.py, train_dqn.py, dqn_navigation_node.py}
│   │   ├── models/{dqn_weights.npz, dqn_subgoal_weights.npz, *.csv}
│   │   ├── setup.py
│   │   └── package.xml
│   └── goal_interface/                      # Click-to-Goal, Corridor Navigator & VIVA Demo
│       ├── goal_interface/{goal_manager.py, viva_demo.py}
│       ├── setup.py
│       └── package.xml
├── scripts/
│   ├── start_menu.sh                        # Interactive numbered menu launcher (1-9)
│   ├── generate_maze_assets.py              # Generates maze.world, model.sdf, and maze_map.pgm
│   ├── collect_metrics.py                   # Computes shortest reference paths & efficiency (%)
│   ├── generate_report_figures.py           # Generates all 5 figures for the final report
│   ├── build_report_pdf.py                  # Compiles final_report.pdf and final_report.docx
│   ├── run_benchmarks.sh                    # Runs automated Gazebo benchmarks across all methods
│   └── run_tests.sh                         # Automated 10-point verification & test suite
├── docs/
│   ├── VIVA_GUIDE.md                        # Step-by-step VIVA demonstration guide
│   ├── raw_trials.csv                       # Measured Gazebo trial logs
│   ├── test_results.csv                     # Per-trial results with reference lengths & efficiency
│   ├── test_summary.csv                     # Aggregated summary across navigation methods
│   └── report/
│       ├── final_report.pdf                 # Deliverable: Final Report (PDF, 6 pages)
│       ├── final_report.docx                # Deliverable: Final Report (Word DOCX)
│       ├── final_report.md                  # Deliverable: Final Report (Markdown source)
│       └── figures/                         # High-resolution report figures (fig1..fig5)
├── HOW_TO_RUN_VSCODE_WSL.md                 # Simple copy-paste commands for every mode
└── RUN_ASSIGNMENT.bat                       # One-click Windows launcher
```

---

## 3. Build Instructions (Ubuntu 24.04 / WSL2 + ROS 2 Jazzy)

```bash
cd ~/ie4060_assignment02
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=burger
colcon build
source install/setup.bash
```

---

## 4. How to Run All Parts (Single-Terminal Launch Commands)

> See **[`HOW_TO_RUN_VSCODE_WSL.md`](HOW_TO_RUN_VSCODE_WSL.md)** for full step-by-step instructions. Every launch command below automatically cleans up old background processes and starts **Gazebo + RViz2 + Controllers** together from **one terminal**.

### 4.1 Part 1 — LiDAR SLAM Mapping (`slam_toolbox` + Auto-Explorer + RViz2)

```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_navigation slam.launch.py
```
- **Automatic Exploration:** Wait ~4 seconds and the robot will automatically tour all 8 sectors of the maze while building the 2D occupancy grid map live in RViz2.
- **Click-to-Explore in RViz2:** Click **`Publish Point`** in the RViz2 toolbar and click any corridor cell to drive there while mapping.
- **Manual `WASD` Teleop (Optional 2nd Terminal):**
  ```bash
  source /opt/ros/jazzy/setup.bash
  export TURTLEBOT3_MODEL=burger
  ros2 run turtlebot3_teleop teleop_keyboard
  ```
- **Save Map (Optional 2nd Terminal):**
  ```bash
  ros2 run nav2_map_server map_saver_cli -f ~/ie4060_assignment02/src/maze_navigation/maps/my_slam_map
  ```

---

### 4.2 Part 2 — Autonomous Navigation with Nav2 (Dijkstra / A\*) + Click-to-Goal

**Run Nav2 with Dijkstra (Default):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_navigation navigation.launch.py use_astar:=false
```

**Or Run Nav2 with A\* Heuristic Search:**
```bash
ros2 launch maze_navigation navigation.launch.py use_astar:=true
```

- **Interactive Click-to-Goal in RViz2:** Click **`Publish Point`** (or **`2D Goal Pose`**) in the top RViz2 toolbar and click any corridor cell in the maze (e.g., `(1.25, -1.25)`, `(0.25, -0.25)`, `(-0.75, 1.25)`).
- **Automated 3-Goal VIVA Demo & Metrics Table (Optional 2nd Terminal):**
  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/ie4060_assignment02/install/setup.bash
  ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (Dijkstra)" -p controller:="nav2"
  ```

---

### 4.3 Part 3 — Deep Q-Learning (Double DQN) Neural Network Navigation

```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_dqn dqn_navigation.launch.py
```
- Starts **Gazebo + RViz2 + Trained Double-DQN Agent (`39 -> 128 -> 128 -> 5` MLP)** in one command.
- Automatically executes a 3-goal demonstration (`(1.25, -1.25) -> (0.25, -0.25) -> (-0.75, 1.25)`) and also supports clicking any goal in RViz2 via **`Publish Point`**.

---

### 4.4 Part 4 — Interactive Menu & Automated Test Suite

- **Interactive Menu (`1`–`9`):**
  ```bash
  cd ~/ie4060_assignment02 && ./scripts/start_menu.sh
  ```
- **Automated 10-Point Verification & Benchmark Suite:**
  ```bash
  cd ~/ie4060_assignment02 && ./scripts/run_tests.sh
  ```

# Simple Step-by-Step Guide: How to Run Everything (IE4060 Assignment 02)

This guide contains **all the commands** to run every part of the assignment in simple, copy-and-paste steps. Every main mode now starts **Gazebo + RViz2 + Robot Controller** automatically from **just 1 terminal**!

---

## Quick Rule Before Running Any Command

Whenever you open a new **WSL Ubuntu terminal** in VS Code (`Ctrl + ~`), always paste these **3 setup lines** first so ROS 2 knows where your project is:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
```

*(To stop any currently running simulation before starting the next part, simply press **`Ctrl + C`** in the terminal.)*

---

## Part 1: LiDAR SLAM Mapping (Building the 2D Map)

**What this does:** Launches Gazebo with the $6 \times 6$ styled maze, opens RViz2, starts `slam_toolbox`, and **automatically drives the robot through all maze corridors** to build the 2D occupancy grid map live in RViz2.

### 1. Run in Terminal 1 (Single Command):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_navigation slam.launch.py
```

### 2. Three Ways to Control the Robot During SLAM:
- **Way A — Automatic Exploration (Default, Do Nothing!):**
  Wait ~4 seconds after RViz2 opens. The robot will **automatically tour all 8 sectors of the maze** along the corridor centerlines while building a sharp 2D map in RViz2.
- **Way B — Click Any Point in RViz2:**
  Click **`Publish Point`** in the top toolbar of RViz2, then click any corridor cell in the maze. The robot will immediately drive there while mapping.
- **Way C — Manual `WASD` Keyboard Control (Optional 2nd Terminal):**
  Leave Terminal 1 running, click the **`+`** icon in the VS Code Terminal panel to open **Terminal 2**, and run:
  ```bash
  source /opt/ros/jazzy/setup.bash
  export TURTLEBOT3_MODEL=burger
  ros2 run turtlebot3_teleop teleop_keyboard
  ```
  - **How to use `WASD`**: Click inside **Terminal 2**, tap **`w` 12 times** to drive forward (`0.12 m/s`), tap **`s`** (or **`Space`**) to stop, tap **`a`** or **`d` 4 times** to turn left/right in place, then tap **`s`** to stop turning.
  - When you close `teleop_keyboard` (`Ctrl + C`), automatic/click exploration resumes automatically.

### 3. (Optional) Save the SLAM Map to Disk:
In a 2nd terminal while SLAM is running:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/ie4060_assignment02/src/maze_navigation/maps/my_slam_map
```

---

## Part 2: Autonomous Navigation with Nav2 (Dijkstra — Main VIVA Demo)

**What this does:** Loads the pre-saved $320 \times 320$ map (`maze_map.yaml`), localizes the robot with AMCL + Ground-Truth Pose Sync (`map -> odom`), and starts the Nav2 stack (`NavfnPlanner` Dijkstra + `RegulatedPurePursuitController`) and `goal_manager`.

### 1. Run in Terminal 1 (Single Command):
Press **`Ctrl + C`** in Terminal 1 if SLAM is still running, then run:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_navigation navigation.launch.py use_astar:=false
```

### 2. How to Send Goals to the Robot (Choose Option A or Option B):

#### Option A — Click Goals Directly in RViz2 (1 Terminal Only):
1. Wait ~8 seconds for RViz2 to open.
2. Click **`Publish Point`** (or **`2D Goal Pose`**) in the top toolbar of RViz2.
3. Click **any corridor cell** in the maze:
   - **Test Point 1 (Bottom-Right Corner):** `(1.25, -1.25)`
   - **Test Point 2 (Center of Maze):** `(0.25, -0.25)`
   - **Test Point 3 (Top-Left Corridor):** `(-0.75, 1.25)`
   - **Test Point 4 (Top-Right Far Corner):** `(1.25, 1.25)`
4. Even if you click slightly close to a wall, `goal_manager` automatically centers your click onto the safe $0.50\text{ m}$ corridor centerline, draws the **green Global Plan (`/plan`)**, and drives the robot smoothly to the goal in both RViz2 and Gazebo.

#### Option B — Automated 3-Goal VIVA Demo & Metrics Table (In Terminal 2):
While `navigation.launch.py` is running in Terminal 1, open **Terminal 2** (`+` button) and run:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (Dijkstra)" -p controller:="nav2"
```
This automatically drives the robot to **3 goals back-to-back** and prints a summary table with **Path Length (m), Travel Time (s), Average Speed (m/s), Final Error (m), and 100% Success Rate**.

---

## Part 3: Autonomous Navigation with Nav2 (A\* Heuristic Search)

**What this does:** Runs the same Nav2 stack, but switches the global path planner from Dijkstra (`use_astar:=false`) to **A\* Heuristic Search (`use_astar:=true`)** for faster graph search toward the goal.

### Run in Terminal 1 (Single Command):
Press **`Ctrl + C`** to stop the previous run, then paste:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_navigation navigation.launch.py use_astar:=true
```
- Click **`Publish Point`** anywhere in RViz2 to navigate, or run in **Terminal 2**:
  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/ie4060_assignment02/install/setup.bash
  ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (A*)" -p controller:="nav2"
  ```

---

## Part 4: Deep Q-Learning (Double DQN) Neural Network Navigation

**What this does:** Uses a trained **Double-DQN Reinforcement Learning neural network** (`39 -> 128 -> 128 -> 5` MLP loaded from `dqn_subgoal_weights.npz`) that takes 36 pooled LiDAR sectors + goal distance/angle (`39-D` state) and outputs discrete motion commands (`/cmd_vel`).

### 1. Run in Terminal 1 (Single Command):
Press **`Ctrl + C`** to stop the previous run, then paste:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_dqn dqn_navigation.launch.py
```

### 2. What Happens Automatically:
- **Gazebo** and **RViz2** open automatically.
- After ~4 seconds, the Double-DQN agent **automatically navigates through 3 benchmark goals** one by one:
  1. `Goal 1`: `(1.25, -1.25)` (Bottom-Right Corner)
  2. `Goal 2`: `(0.25, -0.25)` (Center Maze Junction)
  3. `Goal 3`: `(-0.75, 1.25)` (Top-Left Corridor)
- **Click Any Point in RViz2**: At any time, you can also click **`Publish Point`** in RViz2 and click any cell in the maze to send the Double-DQN agent there!

### 3. (Optional) Retrain the Double-DQN Neural Network from Scratch:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
ros2 run maze_dqn train_dqn --subgoal --episodes 2000
```

---

## Part 5: Custom Python A\* Path Planner (`custom_astar_navigator`)

**What this does:** Runs our standalone Python 8-connected Octile A\* planner with Obstacle Distance-Transform corridor centering and Pure-Pursuit tracking.

### Run in Terminal 1 (Launch Gazebo Maze World):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_world maze_world.launch.py
```

### Run in Terminal 2 (Start Custom A\* Node):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
ros2 run maze_navigation custom_astar_navigator --ros-args -p use_sim_time:=true
```

### Run in Terminal 3 (Run 3-Goal Benchmark):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
ros2 run goal_interface viva_demo --ros-args -p method:="Custom A*" -p controller:="astar"
```

---

## Part 6: Easy Interactive Menu & Automated Test Suite

### Option 1 — Interactive Numbered Menu (`1` to `9`):
If you don't want to type any `ros2 launch` commands at all, just run the interactive menu script:
```bash
cd ~/ie4060_assignment02
./scripts/start_menu.sh
```
*(Or double-click **`RUN_ASSIGNMENT.bat`** on Windows!)*

### Option 2 — Automated 10-Point Verification & Benchmark Table:
```bash
cd ~/ie4060_assignment02
./scripts/run_tests.sh
```

### Option 3 — If You Edit Code on Windows, Sync & Rebuild in WSL2:
```bash
cp -r "/mnt/c/Users/ROG STRIX/Desktop/Robotics_Assigment_02/src/"* ~/ie4060_assignment02/src/ && cd ~/ie4060_assignment02 && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
```

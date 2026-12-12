# IE4060 VIVA Session Demonstration Guide (18th October 2026)

This guide contains the exact terminal commands and talking points needed for the live VIVA demonstration:
> *"Show the robot navigating to at least three different clicked goal points in the maze."*

---

## Quick Pre-Demo Check (Run Once Before VIVA)

In your Ubuntu WSL2 terminal, ensure the latest workspace in `~/ie4060_assignment02` is built and sourced:
```bash
cd ~/ie4060_assignment02
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=burger
colcon build --symlink-install
source install/setup.bash
```

---

## Live Demonstration 1: Interactive Click-to-Goal Navigation (3+ Clicked Points in RViz2)

### Terminal 1 — Start Gazebo Harmonic Maze World
```bash
cd ~/ie4060_assignment02
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_world maze_world.launch.py
```

### Terminal 2 — Start Nav2 + RViz2 + Click-to-Goal Manager
```bash
cd ~/ie4060_assignment02
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch maze_navigation navigation.launch.py
```

### Clicking 3 Different Goal Points in RViz2:
Once the RViz2 window opens showing the $6 \times 6$ maze, the green robot footprint at `(-0.75, -1.25)`, and the red LiDAR scan:
1. Click **"Publish Point"** (single-click tool) OR **"Nav2 Goal" / "2D Goal Pose"** in the top RViz2 toolbar.
2. **Clicked Goal 1 (Bottom-Middle Corridor Junction):** Click near `(-0.25, -0.75)` -> Watch the green global path (`/plan`) appear and the TurtleBot3 Burger navigate smoothly to Goal 1.
3. **Clicked Goal 2 (Upper-Right Central Passage):** Click near `(0.75, 0.75)` -> Watch the robot rotate in place at $90^\circ$ intersections and follow the corridor centerline to Goal 2.
4. **Clicked Goal 3 (Far Top-Right Maze Corner):** Click near `(1.25, 1.25)` -> Watch the robot complete the final leg to the top-right destination with zero wall collisions.

---

## Live Demonstration 2: Automated 3-Goal Benchmark & Summary Table

If the examiner asks to see quantitative travel time, path length, and collision metrics across the 3 goals automatically, keep Terminal 1 and Terminal 2 running and run in **Terminal 3**:
```bash
cd ~/ie4060_assignment02
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (Dijkstra)" -p controller:="nav2" -p trials:=1
```

---

## Live Demonstration 3: Switching to A\*, Custom A\*, or Deep Q-Learning (DQN)

- **To demonstrate Nav2 with A\* Global Planner:**
  ```bash
  ros2 launch maze_navigation navigation.launch.py use_astar:=true
  ```
- **To demonstrate the Custom A\* Path Planning Node (`custom_astar_navigator`):**
  Stop Terminal 2 (`Ctrl+C`) and run:
  ```bash
  ros2 run maze_navigation custom_astar_navigator --ros-args -p use_sim_time:=true
  ```
- **To demonstrate the Deep Q-Learning (Double DQN) Agent (`dqn_navigation`):**
  Stop Terminal 2 (`Ctrl+C`) and run:
  ```bash
  ros2 launch maze_dqn dqn_navigation.launch.py subgoal_mode:=true
  ```
  Then in Terminal 3:
  ```bash
  ros2 run goal_interface viva_demo --ros-args -p method:="Deep Q-Learning (DQN)" -p controller:="dqn" -p trials:=1
  ```

---

## Key VIVA Questions & Answers

1. **How was the Figure 1 Maze constructed in Gazebo?**
   - The maze is a $6 \times 6$ grid of $0.5\text{ m} \times 0.5\text{ m}$ cells ($3.0\text{ m} \times 3.0\text{ m}$ arena centered at the origin, $x, y \in [-1.5, +1.5]\text{ m}$). It comprises 18 static box links (`h_wall_1`–`h_wall_7` and `v_wall_1`–`v_wall_11`) with $0.04\text{ m}$ thickness and $0.50\text{ m}$ height inside `maze.world` and `models/maze/model.sdf`.
2. **Why was a $0.02\text{ m/pixel}$ map resolution and `RegulatedPurePursuitController` chosen?**
   - At the default $0.05\text{ m}$ resolution, a $0.46\text{ m}$ clear corridor is only 8–9 pixels wide, causing obstacle inflation to pinch corridors shut when LiDAR scans jitter by 1 pixel. Increasing resolution to $0.02\text{ m/pixel}$ provides 23 cells per corridor. Furthermore, `RegulatedPurePursuitController` with `use_rotate_to_heading: true` allows the differential-drive TurtleBot3 Burger to stop and rotate in place at sharp $90^\circ$ maze intersections instead of clipping walls along wide arcs.
3. **How does the Deep Q-Learning (DQN) architecture work?**
   - It uses a Double-DQN 4-layer MLP (`39 -> 128 -> 128 -> 64 -> 5`) taking 36 min-pooled $10^\circ$ LiDAR sectors, normalized distance to target, relative target bearing, and previous action index, and outputting Q-values over 5 discrete motion primitives (Forward, Rotate Left, Rotate Right, Soft Left, Soft Right). It is trained with Huber loss, Adam ($\text{lr}=5\times 10^{-4}$), experience replay ($N=100{,}000$), and curriculum learning.

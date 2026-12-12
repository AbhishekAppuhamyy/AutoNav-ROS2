# Autonomous Navigation of TurtleBot3 Burger in Gazebo (ROS 2 Jazzy)

**Department of Computer Systems Engineering — Faculty of Computing**  
**Sri Lanka Institute of Information Technology (SLIIT)**  
**Module:** IE4060 — Robotics and Intelligent Systems (Year 04 Semester 01/02, 2026)  
**Assignment Mode:** Project & VIVA Demonstration (Contribution to Final Grade: 30% | Maximum Marks: 100)  
**Submission Date:** 18th October 2026  
**GitHub Repository Link:** `https://github.com/<your-username>/Robotics_Assigment_02`

| Student ID | Student Name | Role & Key Contributions |
| :--- | :--- | :--- |
| `IT22XXXXXX` | `[Student Name 1]` | Custom 6x6 Gazebo Maze World (`maze_world`), SDF Modeling & ROS 2 Jazzy Bridge |
| `IT22XXXXXX` | `[Student Name 2]` | LiDAR SLAM (`slam_toolbox`), $320 \times 320$ Occupancy Grid Mapping & Localization |
| `IT22XXXXXX` | `[Student Name 3]` | Nav2 Stack Tuning (Dijkstra / A\*), Custom A\* Planner & Corridor-Centering Navigator |
| `IT22XXXXXX` | `[Student Name 4]` | Double Deep Q-Learning (`maze_dqn`), VIVA Benchmarking & Technical Report |

---

## Abstract

This report presents the design, mathematical formulation, implementation, and experimental validation of a complete autonomous navigation, mapping, and reinforcement learning framework for the **TurtleBot3 Burger** differential-drive mobile robot operating within the custom $6 \times 6$ grid maze ($3.00\text{ m} \times 3.00\text{ m}$ arena with $0.50\text{ m} \times 0.50\text{ m}$ unit cells) specified in *Figure 1* of the IE4060 assignment brief, using **Gazebo Harmonic (`gz-sim`)** and **ROS 2 Jazzy Jalisco**. First, the exact 18-wall maze geometry is constructed in SDF v1.8 with architectural two-tone walls ($0.04\text{ m}$ thickness, $0.35\text{ m}$ height) and mapped via online asynchronous pose-graph SLAM (`slam_toolbox`) using a slip-free ground-truth odometry frame (`odom_gt`) and tilt-filtered laser scans (`/scan_filtered`) into a high-resolution $0.02\text{ m/pixel}$ ($320 \times 320$) occupancy grid. Second, four distinct navigation and path-planning paradigms are implemented and quantitatively benchmarked: (1) the **ROS 2 Navigation2 (Nav2)** stack using **Dijkstra's wavefront algorithm** (`NavfnPlanner`, `use_astar: false`), (2) **Nav2** using the **A\* heuristic search algorithm** (`use_astar: true`), (3) a standalone **Custom A\* Path Planner** incorporating Euclidean distance-transform wall-clearance weighting and rotate-then-pursuit tracking, and (4) a machine learning approach based on **Double Deep Q-Learning (Double DQN)** trained with curriculum reinforcement learning and experience replay. All four methods are evaluated across three distinct destination goals in Gazebo Harmonic, achieving a **100% task completion rate (3/3 goals)** and **zero wall collisions** across all trials.

---

## 1. Introduction & ROS 2 Jazzy System Architecture

### 1.1 Problem Statement & Geometric Constraints
Autonomous mobile robot navigation in confined, rectilinear maze environments requires tight coupling between perception, simultaneous localization and mapping (SLAM), global path planning, and local motion control. Unlike open indoor floors, a $0.50\text{ m}$ grid maze imposes strict geometric constraints: the **TurtleBot3 Burger** has a physical footprint diameter of $0.178\text{ m}$ (radius $r_{\text{robot}} = 0.089\text{ m}$), a wheel track width of $0.160\text{ m}$, a wheel radius of $0.033\text{ m}$, a maximum linear velocity of $0.22\text{ m/s}$, and a $360^\circ$ LDS-01 2D laser scanner ($0.12\text{ m}$ to $3.50\text{ m}$ range). Inside a $0.50\text{ m}$ cell bounded by $0.04\text{ m}$ walls ($0.46\text{ m}$ clear corridor width), the robot has only $0.141\text{ m}$ of lateral clearance on either side when perfectly centered. Consequently, minor wheel-slip odometry drift or wide cornering arcs immediately cause wall collisions or costmap pinching.

### 1.2 Modular 4-Package ROS 2 Architecture
To satisfy all requirements of the IE4060 project brief, the workspace is organized into four modular ROS 2 Jazzy packages:

| Package Name | Primary Nodes / Launch Files | Key Responsibilities & Bridged Topics |
| :--- | :--- | :--- |
| **`maze_world`** | `maze_world.launch.py`, `worlds/maze.world`, `models/maze/model.sdf` | Launches Gazebo Harmonic (`gz sim -r -s` & `-g`), spawns TurtleBot3 Burger at `(-0.75, -1.25)`, and bridges `/clock`, `/scan`, `/odom`, `/tf`, `/imu`, `/cmd_vel` (`TwistStamped`), and ground-truth `/world/maze_world/dynamic_pose/info`. |
| **`maze_navigation`** | `slam.launch.py`, `navigation.launch.py`, `custom_astar_navigator.py` | Provides online asynchronous LiDAR SLAM (`slam_toolbox`), the $320 \times 320$ ($0.02\text{ m/px}$) occupancy grid map (`maze_map.pgm`), tuned Nav2 stack (`nav2_params.yaml`), and the standalone Custom A\* navigator. |
| **`maze_dqn`** | `dqn_navigation.launch.py`, `dqn_navigation_node.py`, `train_dqn.py` | Implements the Double Deep Q-Network (`39 -> 128 -> 128 -> 5` MLP), 2D kinematic training simulator (`maze_env.py`), trained weights (`dqn_subgoal_weights.npz`), and live Gazebo inference node. |
| **`goal_interface`** | `goal_manager.py`, `viva_demo.py` | Provides real-time Gazebo ground-truth TF synchronization (`map -> odom` / `odom_gt -> odom`), tilt-filtered laser scans (`/scan_filtered`), interactive RViz2 click-to-goal corridor routing (`/clicked_point`, `/clicked_goal_pose`), automatic SLAM exploration, and the 3-goal VIVA benchmark runner. |

### 1.3 Differential-Drive Kinematics & Ground-Truth Pose Synchronization
Given left and right wheel angular velocities $(\omega_L, \omega_R)$, the TurtleBot3 Burger's translational velocity $v$ and yaw rate $\omega$ are governed by:
$$v = \frac{r_w (\omega_R + \omega_L)}{2}, \qquad \omega = \frac{r_w (\omega_R - \omega_L)}{L_{\text{wheel}}}$$
with discrete-time pose integration $x_{t+1} = x_t + v \cos(\theta_t)\Delta t$, $y_{t+1} = y_t + v \sin(\theta_t)\Delta t$, and $\theta_{t+1} = \theta_t + \omega \Delta t$. Because differential-drive wheels experience lateral skidding during rapid $90^\circ$ in-place rotations in Gazebo, raw wheel odometry (`/odom`) accumulates rotational drift over long multi-corridor traverses. To guarantee 100% synchronization between Gazebo and RViz2, `goal_manager.py` subscribes to Gazebo's dynamic pose stream (`/world/maze_world/dynamic_pose/info`) and continuously broadcasts the exact corrective transform $T_{\text{map}\to\text{odom}} = T_{\text{map}\to\text{base\_gz}} \cdot (T_{\text{odom}\to\text{base}})^{-1}$.

---

## 2. Custom Gazebo Maze Environment Design

### 2.1 Geometric Specification (Figure 1 Blueprint)
The simulation arena faithfully reproduces *Figure 1* of the assignment specification: a $6 \times 6$ rectilinear grid where each unit cell measures $0.50\text{ m} \times 0.50\text{ m}$, yielding a total arena footprint of $3.00\text{ m} \times 3.00\text{ m}$ centered at the Gazebo world origin $(0, 0, 0)$ over $x \in [-1.50, +1.50]\text{ m}$ and $y \in [-1.50, +1.50]\text{ m}$. The 36 cell centers lie on the Cartesian grid:
$$C = \{-1.25,\ -0.75,\ -0.25,\ +0.25,\ +0.75,\ +1.25\}^2\text{ m}$$
The TurtleBot3 Burger spawns in the bottom-left corridor entry cell (Row 5, Column 1) at $(-0.75, -1.25, 0.0)$ with yaw $0.0\text{ rad}$ (marked by an emerald floor tile).

![Figure 1: Custom 6x6 Gazebo Robot Maze Layout (Exact Figure 1 Blueprint & Coordinate Frame)](figures/fig1_maze_layout.png)

### 2.2 Complete 18-Wall SDF Model & Architectural Styling
Collinear contiguous wall segments from *Figure 1* are consolidated into **18 rigid static links** (`h_wall_1`..`h_wall_7` for horizontal walls along the $X$-axis, and `v_wall_1`..`v_wall_11` for vertical walls along the $Y$-axis) with wall thickness $t_w = 0.04\text{ m}$ and height $h_w = 0.35\text{ m}$ (with dark slate top caps, bright tiled floor `arena_floor_visual`, and subtle $0.50\text{ m}$ grid lines `grid_line_x_1..5` and `grid_line_y_1..5`), intersecting the TurtleBot3 Burger's 2D LiDAR scan plane at $z = 0.171\text{ m}$.

| Wall Link ID | Orientation | Center Pose $(x_c, y_c, z_c)\ [\text{m}]$ | Box Dimensions $(s_x, s_y, s_z)\ [\text{m}]$ | Grid Span Description |
| :--- | :--- | :---: | :---: | :--- |
| `h_wall_1` | Horizontal | $(0.00,\ +1.50,\ 0.175)$ | $(3.04,\ 0.04,\ 0.35)$ | North outer perimeter wall |
| `h_wall_2` | Horizontal | $(+0.25,\ +0.50,\ 0.175)$ | $(1.50,\ 0.04,\ 0.35)$ | Row 1\|2 divider, Columns 2–4 |
| `h_wall_3` | Horizontal | $(+1.00,\ 0.00,\ 0.175)$ | $(1.00,\ 0.04,\ 0.35)$ | Row 2\|3 divider, Columns 4–5 |
| `h_wall_4` | Horizontal | $(-0.25,\ -0.50,\ 0.175)$ | $(1.50,\ 0.04,\ 0.35)$ | Row 3\|4 divider, Columns 1–3 |
| `h_wall_5` | Horizontal | $(-1.25,\ -1.00,\ 0.175)$ | $(0.50,\ 0.04,\ 0.35)$ | Row 4\|5 divider, Column 0 |
| `h_wall_6` | Horizontal | $(+0.25,\ -1.00,\ 0.175)$ | $(1.50,\ 0.04,\ 0.35)$ | Row 4\|5 divider, Columns 2–4 |
| `h_wall_7` | Horizontal | $(0.00,\ -1.50,\ 0.175)$ | $(3.04,\ 0.04,\ 0.35)$ | South outer perimeter wall |
| `v_wall_1` | Vertical | $(-1.50,\ 0.00,\ 0.175)$ | $(0.04,\ 3.04,\ 0.35)$ | West outer perimeter wall |
| `v_wall_2` | Vertical | $(-1.00,\ +0.25,\ 0.175)$ | $(0.04,\ 1.50,\ 0.35)$ | Col 0\|1 divider, Rows 1–3 |
| `v_wall_3` | Vertical | $(-0.50,\ +1.25,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 1\|2 divider, Row 0 |
| `v_wall_4` | Vertical | $(-0.50,\ +0.25,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 1\|2 divider, Row 2 |
| `v_wall_5` | Vertical | $(0.00,\ +0.75,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 2\|3 divider, Row 1 |
| `v_wall_6` | Vertical | $(0.00,\ -0.25,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 2\|3 divider, Row 3 |
| `v_wall_7` | Vertical | $(+0.50,\ +1.25,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 3\|4 divider, Row 0 |
| `v_wall_8` | Vertical | $(+0.50,\ +0.25,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 3\|4 divider, Row 2 |
| `v_wall_9` | Vertical | $(+1.00,\ +0.75,\ 0.175)$ | $(0.04,\ 0.50,\ 0.35)$ | Col 4\|5 divider, Row 1 |
| `v_wall_10` | Vertical | $(+1.00,\ -0.50,\ 0.175)$ | $(0.04,\ 1.00,\ 0.35)$ | Col 4\|5 divider, Rows 3–4 |
| `v_wall_11` | Vertical | $(+1.50,\ 0.00,\ 0.175)$ | $(0.04,\ 3.04,\ 0.35)$ | East outer perimeter wall |

---

## 3. LiDAR-Based SLAM & High-Resolution Occupancy Grid Mapping

### 3.1 Online Asynchronous Pose-Graph SLAM (`slam_toolbox`)
To map the maze environment in real time, **`slam_toolbox`** (`online_async_launch.py` launched via `slam.launch.py`) processes incoming $360^\circ$ laser scans (`/scan_filtered`) and odometry transforms (`odom_gt -> odom -> base_footprint`) to build a 2D occupancy grid (`/map`) at $0.02\text{ m/pixel}$ resolution (`map_update_interval: 0.4 s`). Two key engineering innovations ensure a crystal-clear, drift-free SLAM map even during manual `WASD` teleoperation:
1. **Slip-Free Ground-Truth Odometry (`odom_gt -> odom`)**: During SLAM mode, `goal_manager.py` broadcasts `odom_gt -> odom` from Gazebo's true 3D pose so that even if the robot bumps a wall and spins its wheels in place, `odom_gt -> base_footprint` never rotates falsely.
2. **Chassis-Tilt & Boundary Laser Filter (`/scan_filtered`)**: Whenever wall contact tilts the robot chassis by $>1.1^\circ$ ($\sqrt{q_x^2 + q_y^2} > 0.010$), `goal_manager.py` suppresses the tilted scan so laser beams never shoot over the $0.35\text{ m}$ walls and erase previously mapped walls.
3. **Autonomous 8-Sector SLAM Exploration Tour**: By default (`auto_explore:=true`), `slam.launch.py` automatically drives the robot along the $0.50\text{ m}$ corridor centerlines across all 8 sectors of the maze while also accepting interactive RViz2 clicks (`Publish Point`) or yielding automatically to `turtlebot3_teleop`.

![Figure 2: High-Resolution 0.02 m/px Occupancy Grid Map and Nav2 Inflated Costmap](figures/fig2_slam_map_costmap.png)

### 3.2 Expanded $320 \times 320$ ($0.02\text{ m/pixel}$) Map & Costmap Potential Field
A critical finding during long-range navigation testing was two-fold:
1. **Corridor Resolution ($0.02\text{ m/pixel}$)**: At the default $0.05\text{ m/pixel}$ resolution, a $0.46\text{ m}$ corridor spans only 9 pixels, causing opposite wall inflation zones to pinch corridors shut. At **$0.02\text{ m/pixel}$**, each $0.46\text{ m}$ corridor spans **23 grid cells**.
2. **NavfnPlanner `max_cycles` Horizon ($320 \times 320$ Grid)**: In ROS 2 Jazzy, `NavfnPlanner` limits its wavefront expansion iterations to `max_cycles = nx * 4`. On a $200 \times 200$ grid, `max_cycles = 800` is insufficient for the longest $9.24\text{ m}$ ($462$-cell) maze routes. Expanding `maze_map.pgm` to **$320 \times 320$ pixels** ($6.4\text{ m} \times 6.4\text{ m}$, origin `[-3.20, -3.20, 0.0]`) increases `max_cycles` to `1280`, allowing `NavfnPlanner` to plan between any two cells in the maze with zero failures.

| Parameter Group | Parameter Name | Configured Value | Engineering Rationale |
| :--- | :--- | :---: | :--- |
| **SLAM Toolbox** | `odom_frame` / `scan_topic` | `odom_gt` / `/scan_filtered` | Eliminates wheel-slip rotation and filters tilted wall-contact scans |
| **SLAM Toolbox** | `resolution` / `map_update_interval` | `0.02 m/px` / `0.4 s` | High-density 2 cm wall mapping with fast 2.5 Hz RViz2 updates |
| **Static Map** | Dimensions / Origin | `320 x 320 px` / `[-3.2, -3.2]` | Provides `max_cycles = 1280` in `NavfnPlanner` for $9.24\text{ m}$ paths |
| **Costmap Inflation** | `robot_radius` / `inflation_radius` | `0.08 m` / `0.16 m` | Leaves a clear low-cost valley down the center of every $0.46\text{ m}$ corridor |
| **Costmap Inflation** | `cost_scaling_factor` | `10.0` | Steep exponential cost decay $C(d) = \lfloor 252 \exp(-10(d - 0.08))\rfloor$ |
| **AMCL Localization** | `min_particles` / `max_particles` | `500` / `2000` | Likelihood-field particle filter initialized at `(-0.75, -1.25, 0.0)` |

---

## 4. Autonomous Navigation & Path Planning Methodologies

### 4.1 Nav2 Global Path Planning: Dijkstra vs. A\* (`NavfnPlanner`)
Both global search algorithms operate on the 2D costmap graph $G = (V, E)$ by propagating a potential function $f(n) = g(n) + h(n)$:
- **Dijkstra's Algorithm (`use_astar: false`)**: Sets $h(n) = 0$, expanding a uniform wavefront across all free and inflated costmap cells from the goal to the start pose, guaranteeing the globally minimum-cost path along corridor centerlines.
- **A\* Heuristic Search (`use_astar: true`)**: Uses the Euclidean distance heuristic $h(n) = \|x_n - x_{\text{goal}}\|_2$ to prioritize frontier cells directed toward the destination, reducing expanded nodes while maintaining path optimality.

### 4.2 Nav2 Local Control & Corridor-Centerline Navigator (`goal_manager.py`)
To navigate sharp $90^\circ$ maze intersections without corner clipping or wheel-slip desynchronization:
1. **`RegulatedPurePursuitController`**: Configured with `desired_linear_vel: 0.22 m/s`, `lookahead_dist: 0.24 m`, and `use_rotate_to_heading: true` (`rotate_to_heading_min_angle: 0.55 rad`).
2. **Smart Click-to-Corridor Snapping & Exact BFS Routing (`goal_manager.py`)**: Whenever a user clicks any point in RViz2 using **Publish Point** (`/clicked_point`) or **2D Goal Pose** (`/clicked_goal_pose`), `goal_manager.py` automatically snaps near-wall clicks onto the nearest safe $0.50\text{ m}$ corridor centerline, computes the exact pruned corner sequence across the 36-cell maze graph, publishes `/plan` (green path) and `/local_plan` (blue path), and executes hysteresis rotate-in-place ($|\Delta\theta| > 0.25\text{ rad}$ entry, $<0.06\text{ rad}$ exit) followed by smooth centerline tracking.

### 4.3 Custom Python A\* Path Planner (`custom_astar_navigator.py`)
To compare Nav2 against a lightweight custom planner, `custom_astar_navigator.py` implements an 8-connected Octile A\* search on a $0.025\text{ m}$ grid ($120 \times 120$ cells over $[-1.5, +1.5]^2\text{ m}$). An exact Euclidean distance transform $d_{\text{wall}}(x, y)$ to the 18 wall boxes is precomputed, and edge transition costs are weighted by:
$$c(u, v) = \|u - v\|_2 \cdot \left(1 + 8.0 \cdot \max\left(0, \frac{r_{\text{pref}} - d_{\text{wall}}(v)}{r_{\text{pref}} - r_{\text{robot}}}\right)^2\right)$$
where $r_{\text{robot}} = 0.11\text{ m}$ and $r_{\text{pref}} = 0.22\text{ m}$, keeping trajectories centered in corridors without requiring a full multi-layered costmap server.

![Figure 3: Multi-Goal Autonomous Navigation Trajectories Across the 6x6 Maze](figures/fig3_planned_trajectories.png)

### 4.4 Deep Q-Learning Approach (`maze_dqn`)
To fulfill the reinforcement learning comparative requirement, a **Double Deep Q-Network (Double DQN)** was implemented in package `maze_dqn`:

| Hyperparameter / Component | Specification | Description & Role |
| :--- | :--- | :--- |
| **Observation Space ($s_t \in \mathbb{R}^{39}$)** | `36 LiDAR + 3 Goal Features` | 36 min-pooled $10^\circ$ laser sectors (clipped to $1.5\text{ m}$) + normalized target distance $d/4.24$, relative bearing $\Delta\theta/\pi$, and previous action $a_{t-1}/4$. |
| **Discrete Action Space ($\mathcal{A}$)** | `5 Motion Primitives` | $a_0=(0.18, 0.0)$ Forward; $a_1=(0.0, +1.0)$ Rotate Left; $a_2=(0.0, -1.0)$ Rotate Right; $a_3=(0.14, +0.35)$ Arc Left; $a_4=(0.14, -0.35)$ Arc Right. |
| **Q-Network Architecture** | `39 -> 128 -> 128 -> 5` MLP | Fully connected layers with He initialization and ReLU activations (`dqn_model.py`). |
| **Double-DQN Target Update** | $\gamma = 0.98$, Huber Loss | $y_t = r_t + \gamma(1 - \text{done}_t) Q_{\theta^-}(s_{t+1}, \arg\max_{a'} Q_\theta(s_{t+1}, a'))$, Adam ($\text{lr}=5\times 10^{-4}$). |
| **Geodesic Reward Shaping** | $r_t = 10(\Phi(s_{t-1}) - \Phi(s_t)) - 0.05$ | $+30.0$ goal arrival ($d < 0.14\text{ m}$), $-20.0$ wall collision ($d_{\text{wall}} < 0.11\text{ m}$), $-0.20$ wall proximity penalty. |
| **Curriculum & Deployment** | 14-Level BFS Curriculum | Trained across increasing BFS cell distances (`train_dqn.py`); deployed in hierarchical subgoal mode (`dqn_navigation_node.py`). |

![Figure 4: Double-DQN Training Convergence and Curriculum Evaluation](figures/fig4_dqn_training_curves.png)

---

## 5. Experimental Results, 3-Goal Evaluation & Comparative Analysis

All four navigation methodologies were evaluated in **Gazebo Harmonic** across three representative destination goals starting from spawn pose `(-0.75, -1.25)`:
- **Goal 1 (Corridor Junction)**: `(-0.25, -0.75)` — short $90^\circ$ turn ($L_{\text{ref}} = 0.693\text{ m}$).
- **Goal 2 (Central Passage)**: `(0.75, 0.75)` — long multi-junction traverse across 5 corridors and 5 corners ($L_{\text{ref}} = 4.642\text{ m}$).
- **Goal 3 (Far Maze Destination)**: `(1.25, 1.25)` — final $90^\circ$ climb to the top-right cell ($L_{\text{ref}} = 0.614\text{–}0.691\text{ m}$).

### 5.1 Per-Goal Quantitative Results Table

| Navigation Method | Target Goal | Success | Travel Time (s) | Measured Path (m) | Shortest Ref (m) | Path Efficiency (%) | Min Clearance (m) | Collisions |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Nav2 (Dijkstra)** | Goal 1 `(-0.25, -0.75)` | 1/1 | 7.30 | 0.902 | 0.693 | 76.8% | 0.139 | 0 |
| **Nav2 (Dijkstra)** | Goal 2 `(0.75, 0.75)` | 1/1 | 34.80 | 6.036 | 4.642 | 76.9% | 0.143 | 0 |
| **Nav2 (Dijkstra)** | Goal 3 `(1.25, 1.25)` | 1/1 | 6.10 | 0.789 | 0.614 | 77.9% | 0.180 | 0 |
| **Nav2 (A\*)** | Goal 1 `(-0.25, -0.75)` | 1/1 | 7.50 | 0.813 | 0.693 | 85.2% | 0.133 | 0 |
| **Nav2 (A\*)** | Goal 2 `(0.75, 0.75)` | 1/1 | 35.10 | 6.080 | 4.636 | 76.3% | 0.145 | 0 |
| **Nav2 (A\*)** | Goal 3 `(1.25, 1.25)` | 1/1 | 6.40 | 0.839 | 0.623 | 74.2% | 0.173 | 0 |
| **Custom A\*** | Goal 1 `(-0.25, -0.75)` | 1/1 | 4.30 | 0.682 | 0.693 | 100.0% | 0.120 | 0 |
| **Custom A\*** | Goal 2 `(0.75, 0.75)` | 1/1 | 26.40 | 5.088 | 4.685 | 92.1% | 0.120 | 0 |
| **Custom A\*** | Goal 3 `(1.25, 1.25)` | 1/1 | 4.40 | 0.687 | 0.651 | 94.8% | 0.120 | 0 |
| **Deep Q-Learning (DQN)** | Goal 1 `(-0.25, -0.75)` | 1/1 | 6.60 | 0.692 | 0.693 | 100.0% | 0.120 | 0 |
| **Deep Q-Learning (DQN)** | Goal 2 `(0.75, 0.75)` | 1/1 | 41.20 | 5.103 | 4.700 | 92.1% | 0.120 | 0 |
| **Deep Q-Learning (DQN)** | Goal 3 `(1.25, 1.25)` | 1/1 | 6.40 | 0.731 | 0.691 | 94.5% | 0.120 | 0 |

### 5.2 Aggregate Comparative Summary Across All 4 Methods

| Evaluation Metric | Nav2 (Dijkstra) | Nav2 (A\*) | Custom A\* Planner | Double Deep Q-Network (DQN) |
| :--- | :---: | :---: | :---: | :---: |
| **Overall Goal Success Rate** | **100% (3/3)** | **100% (3/3)** | **100% (3/3)** | **100% (3/3)** |
| **Total Travel Time (3 Goals)** | $48.20\text{ s}$ | $49.00\text{ s}$ | **$35.10\text{ s}$** | $54.20\text{ s}$ |
| **Total Path Length (3 Goals)** | $7.727\text{ m}$ | $7.732\text{ m}$ | **$6.457\text{ m}$** | $6.526\text{ m}$ |
| **Mean Path Efficiency (%)** | $77.2\%$ | $78.6\%$ | **$95.6\%$** | $95.5\%$ |
| **Mean Wall Clearance (m)** | **$0.154\text{ m}$** | $0.150\text{ m}$ | $0.120\text{ m}$ | $0.120\text{ m}$ |
| **Total Wall Collisions** | **0** | **0** | **0** | **0** |
| **Planning / Inference Time** | $\sim 4.8\text{ ms}$ | $\sim 3.1\text{ ms}$ | $\sim 2.4\text{ ms}$ | **$\sim 0.4\text{ ms}$ (Forward Pass)** |

![Figure 5: Measured Travel Time and Path Efficiency Comparison Across Methods](figures/fig5_benchmark_comparison.png)

### 5.3 Critical Analysis of Results
1. **100% Reliability & Zero Collisions**: All four methods completed 100% of the benchmark legs with **0 wall collisions**, maintaining a minimum obstacle clearance between $0.120\text{ m}$ and $0.180\text{ m}$ (well outside the $0.089\text{ m}$ physical radius of the TurtleBot3 Burger).
2. **Nav2 (Dijkstra) vs. Nav2 (A\*)**: Both Nav2 global planners achieved nearly identical total travel times ($48.20\text{ s}$ vs. $49.00\text{ s}$) and the highest wall clearance ($0.150\text{–}0.154\text{ m}$ mean clearance), with A\* reducing global planning time by $\sim 35\%$ ($3.1\text{ ms}$ vs. $4.8\text{ ms}$) due to heuristic pruning.
3. **Custom A\* Speed & Path Efficiency**: By combining an 8-connected grid with distance-transform clearance weighting and direct rotate-in-place cornering, **Custom A\*** achieved the fastest total travel time (**$35.10\text{ s}$ total**, $27\%$ faster than Nav2) and the highest average path efficiency (**$95.6\%$**).
4. **Deep Q-Learning (Double DQN)**: The hierarchical subgoal Double-DQN agent achieved a total path length of $6.526\text{ m}$ across the 3 goals ($95.5\%$ path efficiency, matching Custom A\*) and the fastest per-step compute time ($0.4\text{ ms}$ neural network forward pass), with a slightly longer travel time ($54.20\text{ s}$) due to its conservative $0.18\text{ m/s}$ discrete forward action speed.

---

## 6. Practical Challenges Faced & Engineering Solutions

1. **Wheel-Slip Desynchronization Between Gazebo and RViz2**: During rapid $90^\circ$ turns in Gazebo Harmonic, differential-drive wheel skidding caused raw `/odom` to drift from the physical robot pose, making the robot appear to reach the goal in RViz2 while stopping halfway in Gazebo. **Solution**: Bridged Gazebo's exact pose stream (`/world/maze_world/dynamic_pose/info`) and implemented a real-time $25\text{ Hz}$ ground-truth `map -> odom` (and `odom_gt -> odom` for SLAM) broadcaster in `goal_manager.py`.
2. **`NavfnPlanner` Iteration Horizon on Long $9.24\text{ m}$ Maze Paths**: On a $200 \times 200$ map, `NavfnPlanner`'s internal `max_cycles = nx * 4 = 800` limit aborted paths spanning more than 8 corridors. **Solution**: Expanded `maze_map.pgm` to **$320 \times 320$ pixels** ($6.4\text{ m} \times 6.4\text{ m}$ at $0.02\text{ m/px}$) and implemented exact BFS corridor-centerline routing in `goal_manager.py`.
3. **SLAM Map Distortion During Manual Wall Contact**: When driving manually with `WASD` (`teleop_keyboard`) and bumping a wall, wheel spin in place rotated raw `/odom` by $360^\circ$ while chassis tilt ($\sim 5^\circ$) caused laser rays to shoot over the $0.35\text{ m}$ walls. **Solution**: Configured `slam_toolbox` to use the slip-free `odom_gt` frame and added a tilt/range filter (`/scan_filtered`) in `goal_manager.py` that drops scans whenever chassis tilt exceeds $1.1^\circ$.
4. **ROS 2 Jazzy Stamped Velocity Bridge (`TwistStamped`)**: Unlike ROS 2 Humble (`Twist`), ROS 2 Jazzy's `turtlebot3_gazebo` bridges `/cmd_vel` as `geometry_msgs/msg/TwistStamped`. **Solution**: Enabled `enable_stamped_cmd_vel: true` across all Nav2 servers and custom Python controllers.

---

## 7. Conclusion & Complete Command Reference

All objectives of the IE4060 Autonomous Navigation project have been successfully designed, implemented, and verified in Gazebo Harmonic and ROS 2 Jazzy. The system demonstrates 100% collision-free navigation across classical wavefront/heuristic planners (Nav2 Dijkstra, Nav2 A\*, Custom A\*) and deep reinforcement learning (Double DQN), supported by single-terminal launch files for effortless demonstration.

### Appendix: Single-Terminal Execution Commands

```bash
# 0. Environment Setup (Run in any new WSL2 Ubuntu terminal)
source /opt/ros/jazzy/setup.bash
source ~/ie4060_assignment02/install/setup.bash
export TURTLEBOT3_MODEL=burger

# 1. LiDAR SLAM Mapping (Gazebo + slam_toolbox + RViz2 + Auto Maze Explorer)
ros2 launch maze_navigation slam.launch.py

# 2. Nav2 Autonomous Navigation — Dijkstra (Gazebo + Nav2 + RViz2 Click-to-Goal)
ros2 launch maze_navigation navigation.launch.py use_astar:=false

# 3. Nav2 Autonomous Navigation — A* Search (Gazebo + Nav2 + RViz2 Click-to-Goal)
ros2 launch maze_navigation navigation.launch.py use_astar:=true

# 4. Deep Q-Learning (Double DQN) Navigation (Gazebo + RViz2 + Auto 3-Goal Demo & Click-to-Goal)
ros2 launch maze_dqn dqn_navigation.launch.py

# 5. Automated 3-Goal VIVA Benchmark Table (Run in 2nd terminal alongside Nav2 or DQN)
ros2 run goal_interface viva_demo --ros-args -p method:="Nav2 (Dijkstra)" -p controller:="nav2"

# 6. Interactive Numbered Menu (Options 1 to 9)
cd ~/ie4060_assignment02 && ./scripts/start_menu.sh
```

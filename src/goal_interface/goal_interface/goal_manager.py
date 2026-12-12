#!/usr/bin/env python3
"""
Interactive RViz2 Click-to-Goal Manager & Ground-Truth Corridor Navigator
for IE4060 Assignment 02 (ROS 2 Jazzy).

Key Features:
  1. Real-Time Gazebo Ground-Truth Synchronization (`map -> odom` TF broadcaster):
     - Subscribes to `/world/maze_world/dynamic_pose/info` (Gazebo's exact 3D pose of `burger`)
       and `/odom` (wheel odometry), continuously broadcasting `map -> odom` so that
       `map -> odom -> base_footprint` in RViz2 is 100% identical to Gazebo at all times,
       completely eliminating wheel-slip desynchronization.
  2. Smart Corridor Centering & Exact BFS Maze Routing:
     - Accepts clicks from RViz2 "Publish Point" (`/clicked_point`), "2D Goal Pose"
       (`/clicked_goal_pose`), and `/goal_pose`.
     - Automatically snaps near-wall clicks onto the nearest safe 0.50 m corridor centerline
       `{-1.25, -0.75, -0.25, +0.25, +0.75, +1.25}`.
     - Computes the exact shortest corridor-centerline route across all 36 maze cells,
       publishes `/plan` (green path in RViz2) and `/local_plan` (blue path in RViz2),
       and executes precision rotate-at-intersection + centerline tracking so the robot
       never clips a corner or stops halfway in Gazebo.
"""

from collections import deque
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


# Exact 18-wall specification (center_x, center_y, size_x, size_y) from Figure 1 maze
MAZE_WALLS = [
    (0.00, 1.50, 3.04, 0.04),
    (0.25, 0.50, 1.50, 0.04),
    (1.00, 0.00, 1.00, 0.04),
    (-0.25, -0.50, 1.50, 0.04),
    (-1.25, -1.00, 0.50, 0.04),
    (0.25, -1.00, 1.50, 0.04),
    (0.00, -1.50, 3.04, 0.04),
    (-1.50, 0.00, 0.04, 3.04),
    (-1.00, 0.25, 0.04, 1.50),
    (-0.50, 1.25, 0.04, 0.50),
    (-0.50, 0.25, 0.04, 0.50),
    (0.00, 0.75, 0.04, 0.50),
    (0.00, -0.25, 0.04, 0.50),
    (0.50, 1.25, 0.04, 0.50),
    (0.50, 0.25, 0.04, 0.50),
    (1.00, 0.75, 0.04, 0.50),
    (1.00, -0.50, 0.04, 1.00),
    (1.50, 0.00, 0.04, 3.04),
]

CELL_CENTERS = [-1.25, -0.75, -0.25, 0.25, 0.75, 1.25]


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def min_wall_clearance(x: float, y: float) -> float:
    min_d = 10.0
    for wx, wy, sx, sy in MAZE_WALLS:
        dx = max(abs(x - wx) - sx * 0.5, 0.0)
        dy = max(abs(y - wy) - sy * 0.5, 0.0)
        d = math.hypot(dx, dy)
        if d < min_d:
            min_d = d
    return min_d


def segment_clear_of_walls(x1: float, y1: float, x2: float, y2: float, clearance: float = 0.14) -> bool:
    steps = max(4, int(math.hypot(x2 - x1, y2 - y1) / 0.02))
    for i in range(steps + 1):
        t = i / float(steps)
        px = x1 + t * (x2 - x1)
        py = y1 + t * (y2 - y1)
        if min_wall_clearance(px, py) < clearance:
            return False
    return True


def nearest_cell_indices(x: float, y: float):
    ix = min(range(6), key=lambda i: abs(CELL_CENTERS[i] - x))
    iy = min(range(6), key=lambda i: abs(CELL_CENTERS[i] - y))
    return ix, iy


def snap_to_safe_corridor(x: float, y: float, min_clearance: float = 0.20):
    x_clamped = max(-1.30, min(1.30, float(x)))
    y_clamped = max(-1.30, min(1.30, float(y)))
    ix, iy = nearest_cell_indices(x_clamped, y_clamped)
    cx, cy = CELL_CENTERS[ix], CELL_CENTERS[iy]
    if min_wall_clearance(cx, cy) >= min_clearance:
        return cx, cy
    candidates = [(cx, y_clamped), (x_clamped, cy), (cx, cy)]
    return max(candidates, key=lambda pt: min_wall_clearance(pt[0], pt[1]))


def compute_corridor_corner_waypoints(start_xy, goal_xy):
    """
    Compute the exact shortest path through the 6x6 maze cell graph from `start_xy`
    to `goal_xy`, returning the pruned sequence of corner/turn waypoints along the
    exact 0.50 m corridor centerlines.
    """
    s_cell = nearest_cell_indices(start_xy[0], start_xy[1])
    g_cell = nearest_cell_indices(goal_xy[0], goal_xy[1])

    queue = deque([s_cell])
    came_from = {s_cell: None}

    while queue:
        curr = queue.popleft()
        if curr == g_cell:
            break
        cx, cy = curr
        x1, y1 = CELL_CENTERS[cx], CELL_CENTERS[cy]
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < 6 and 0 <= ny < 6 and (nx, ny) not in came_from:
                x2, y2 = CELL_CENTERS[nx], CELL_CENTERS[ny]
                if segment_clear_of_walls(x1, y1, x2, y2, clearance=0.18):
                    came_from[(nx, ny)] = curr
                    queue.append((nx, ny))

    if g_cell not in came_from:
        return [goal_xy]

    cells = []
    curr = g_cell
    while curr is not None:
        cells.append((CELL_CENTERS[curr[0]], CELL_CENTERS[curr[1]]))
        curr = came_from[curr]
    cells.reverse()

    # Keep only corner/turning cells (prune collinear intermediate cells)
    if len(cells) <= 2:
        corners = list(cells)
    else:
        corners = [cells[0]]
        for i in range(1, len(cells) - 1):
            px, py = corners[-1]
            cx, cy = cells[i]
            nx, ny = cells[i + 1]
            # Check if direction changes at (cx, cy)
            dx1, dy1 = cx - px, cy - py
            dx2, dy2 = nx - cx, ny - cy
            if abs(dx1 * dy2 - dy1 * dx2) > 1e-4 or (dx1 * dx2 + dy1 * dy2) < 0:
                corners.append((cx, cy))
        corners.append(cells[-1])

    # If the robot is already close to corners[0] or already between corners[0] and corners[1], skip corners[0]
    if len(corners) >= 2:
        sx, sy = start_xy
        x0, y0 = corners[0]
        x1, y1 = corners[1]
        if math.hypot(sx - x0, sy - y0) < 0.12:
            corners.pop(0)
        elif segment_clear_of_walls(sx, sy, x1, y1, clearance=0.16):
            # Check if (sx, sy) lies on the segment from corners[0] to corners[1]
            seg_len = math.hypot(x1 - x0, y1 - y0)
            if seg_len > 1e-3:
                proj = ((sx - x0) * (x1 - x0) + (sy - y0) * (y1 - y0)) / (seg_len * seg_len)
                if 0.0 <= proj <= 1.0:
                    corners.pop(0)

    corners[-1] = goal_xy
    return corners


def interpolate_dense_path(points, spacing: float = 0.04):
    if not points:
        return []
    dense = [points[0]]
    for i in range(len(points) - 1):
        x1, y1 = points[i]
        x2, y2 = points[i + 1]
        dist = math.hypot(x2 - x1, y2 - y1)
        steps = max(1, int(math.ceil(dist / spacing)))
        for s in range(1, steps + 1):
            t = s / float(steps)
            dense.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return dense


# Full-coverage corridor tour for automatic SLAM mapping of the 6x6 maze
SLAM_EXPLORE_TOUR = [
    (1.25, -1.25),   # Bottom-right corner
    (-1.25, -0.25),  # Left vertical corridor
    (-1.25, 1.25),   # Top-left pocket
    (-0.75, 1.25),   # Top-left main corridor
    (1.25, 1.25),    # Top-right corner
    (1.25, 0.25),    # Right middle pocket
    (0.25, -0.25),   # Center maze junction
    (-0.75, -1.25),  # Return to start cell
]


class GoalManager(Node):
    def __init__(self):
        super().__init__("goal_manager")
        self.declare_parameter("spawn_x", -0.75)
        self.declare_parameter("spawn_y", -1.25)
        self.declare_parameter("spawn_yaw", 0.0)
        self.declare_parameter("broadcast_tf", True)
        self.declare_parameter("auto_explore", False)

        self.spawn_pose = (
            float(self.get_parameter("spawn_x").value),
            float(self.get_parameter("spawn_y").value),
            float(self.get_parameter("spawn_yaw").value),
        )
        self.broadcast_tf = bool(self.get_parameter("broadcast_tf").value)
        self.auto_explore_active = bool(self.get_parameter("auto_explore").value)
        self.tour_index = 0
        self.teleop_yield_logged = False

        # True robot pose in Gazebo world/map frame, and wheel odometry pose in odom frame
        self.gz_pose = self.spawn_pose
        self.gz_tilt = 0.0
        self.odom_pose = (0.0, 0.0, 0.0)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.local_plan_pub = self.create_publisher(Path, "/local_plan", 10)
        self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan_filtered", 10)

        self.create_subscription(
            TFMessage,
            "/world/maze_world/dynamic_pose/info",
            self.gz_pose_callback,
            20,
        )
        self.create_subscription(Odometry, "/odom", self.odom_callback, 20)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.create_subscription(PointStamped, "/clicked_point", self.clicked_point_callback, 10)
        self.create_subscription(PoseStamped, "/clicked_goal_pose", self.clicked_goal_pose_callback, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.clicked_goal_pose_callback, 10)

        self.corner_waypoints = []
        self.dense_path = []
        self.final_goal = None
        self.rotating_in_place = False
        self.step_count = 0

        # 25 Hz control & TF synchronization loop
        self.timer = self.create_timer(0.04, self.control_and_tf_loop)
        self.get_logger().info(
            f"Goal Manager active (broadcast_tf={self.broadcast_tf}, auto_explore={self.auto_explore_active})."
        )

    def gz_pose_callback(self, msg: TFMessage):
        if not msg.transforms:
            return
        # transforms[0] in /world/maze_world/dynamic_pose/info is the root model `burger`
        t = msg.transforms[0].transform
        self.gz_pose = (
            float(t.translation.x),
            float(t.translation.y),
            yaw_from_quat(t.rotation),
        )
        self.gz_tilt = math.hypot(float(t.rotation.x), float(t.rotation.y))

    def scan_callback(self, msg: LaserScan):
        # Drop scans when the robot is tilted (>1.1 deg) from bumping a wall so rays never shoot over 0.35m walls
        if self.gz_tilt > 0.010:
            return
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = msg.range_min
        filtered.range_max = 3.05
        # Clamp any ray > 3.02m (escaped 3x3m maze boundary) to inf so slam_toolbox never raytraces outside the maze
        filtered.ranges = [
            float("inf") if (math.isinf(r) or math.isnan(r) or r > 3.02) else float(r)
            for r in msg.ranges
        ]
        filtered.intensities = msg.intensities
        self.scan_pub.publish(filtered)

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.odom_pose = (float(p.x), float(p.y), yaw_from_quat(q))

    def broadcast_ground_truth_map_to_odom(self):
        """
        Compute and broadcast T_{parent->odom} = T_{world->base_gz} * (T_{odom->base})^{-1}
        - In Nav2 mode (broadcast_tf=True), parent frame is 'map'.
        - In SLAM mode (broadcast_tf=False), parent frame is 'odom_gt' so slam_toolbox
          (map -> odom_gt -> odom -> base_footprint) gets 100% slip-free poses even on wall collisions.
        """
        gx, gy, gyaw = self.gz_pose
        ox, oy, oyaw = self.odom_pose

        dyaw = wrap_angle(gyaw - oyaw)
        cos_d = math.cos(dyaw)
        sin_d = math.sin(dyaw)

        tx = gx - (ox * cos_d - oy * sin_d)
        ty = gy - (ox * sin_d + oy * cos_d)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map" if self.broadcast_tf else "odom_gt"
        t.child_frame_id = "odom"
        t.transform.translation.x = float(tx)
        t.transform.translation.y = float(ty)
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(dyaw * 0.5)
        t.transform.rotation.w = math.cos(dyaw * 0.5)
        self.tf_broadcaster.sendTransform(t)

    def is_valid_coordinate(self, x: float, y: float) -> bool:
        if abs(x) > 1.48 or abs(y) > 1.48:
            self.get_logger().warn(
                f"Clicked goal ({x:.2f}, {y:.2f}) is outside the 3.0m x 3.0m maze boundary [-1.48, +1.48]."
            )
            return False
        return True

    def clicked_point_callback(self, msg: PointStamped):
        self.auto_explore_active = False
        self.start_corridor_navigation(msg.point.x, msg.point.y)

    def clicked_goal_pose_callback(self, msg: PoseStamped):
        self.auto_explore_active = False
        self.start_corridor_navigation(msg.pose.position.x, msg.pose.position.y)

    def start_corridor_navigation(self, raw_x: float, raw_y: float):
        if not self.is_valid_coordinate(raw_x, raw_y):
            return

        safe_x, safe_y = snap_to_safe_corridor(raw_x, raw_y)
        if math.hypot(safe_x - raw_x, safe_y - raw_y) > 0.01:
            self.get_logger().info(
                f"Centered click ({raw_x:.2f}, {raw_y:.2f}) -> corridor centerline ({safe_x:.2f}, {safe_y:.2f})"
            )

        rx, ry, _ = self.gz_pose
        corners = compute_corridor_corner_waypoints((rx, ry), (safe_x, safe_y))
        self.corner_waypoints = corners
        self.final_goal = (safe_x, safe_y)
        self.rotating_in_place = True

        full_pts = [(rx, ry)] + corners
        self.dense_path = interpolate_dense_path(full_pts, spacing=0.04)
        self.publish_paths(rx, ry)

        total_len = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(full_pts[:-1], full_pts[1:])
        )
        self.get_logger().info(
            f"Navigating from ({rx:.2f}, {ry:.2f}) to ({safe_x:.2f}, {safe_y:.2f}) "
            f"via {len(corners)} corridor waypoints (path length: {total_len:.2f} m)..."
        )

    def publish_paths(self, rx: float, ry: float):
        if not self.dense_path:
            return
        now_msg = self.get_clock().now().to_msg()

        path_msg = Path()
        path_msg.header.stamp = now_msg
        path_msg.header.frame_id = "map"
        for px, py in self.dense_path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.plan_pub.publish(path_msg)

        # Publish remaining path on /local_plan as well
        local_msg = Path()
        local_msg.header = path_msg.header
        remaining = [(rx, ry)] + list(self.corner_waypoints)
        for px, py in interpolate_dense_path(remaining, spacing=0.04):
            ps = PoseStamped()
            ps.header = local_msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            local_msg.poses.append(ps)
        self.local_plan_pub.publish(local_msg)

    def publish_cmd(self, v: float, w: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def control_and_tf_loop(self):
        self.broadcast_ground_truth_map_to_odom()
        self.step_count += 1

        # In SLAM mode (broadcast_tf=False), if teleop_keyboard is running in another terminal,
        # yield /cmd_vel completely so WASD keyboard teleop never conflicts with goal_manager.
        if not self.broadcast_tf and self.count_publishers("/cmd_vel") > 1:
            if not self.teleop_yield_logged:
                self.get_logger().info(
                    "Detected teleop_keyboard on /cmd_vel — yielding control to WASD keyboard teleop! "
                    "(Close teleop_keyboard with Ctrl+C to resume RViz2 click-to-move / auto-exploration.)"
                )
                self.teleop_yield_logged = True
            self.auto_explore_active = False
            self.corner_waypoints = []
            self.final_goal = None
            return
        else:
            self.teleop_yield_logged = False

        # Automatically start next SLAM exploration leg if auto_explore is enabled
        if self.final_goal is None and self.auto_explore_active and self.step_count >= 90:
            wx, wy = SLAM_EXPLORE_TOUR[self.tour_index % len(SLAM_EXPLORE_TOUR)]
            self.tour_index += 1
            self.get_logger().info(
                f"[SLAM Auto-Explorer] Mapping tour waypoint {(self.tour_index - 1) % len(SLAM_EXPLORE_TOUR) + 1}"
                f"/{len(SLAM_EXPLORE_TOUR)} -> ({wx:.2f}, {wy:.2f})"
            )
            self.start_corridor_navigation(wx, wy)

        if self.final_goal is None or not self.corner_waypoints:
            return

        rx, ry, ryaw = self.gz_pose
        gx, gy = self.final_goal
        dist_to_final = math.hypot(gx - rx, gy - ry)

        if dist_to_final <= 0.08 and len(self.corner_waypoints) <= 1:
            self.publish_cmd(0.0, 0.0)
            self.get_logger().info(
                f">>> SUCCESS: TurtleBot3 Burger reached destination ({gx:.2f}, {gy:.2f})! <<<"
            )
            self.corner_waypoints = []
            self.final_goal = None
            return

        # Advance intermediate corner waypoint when within 0.06 m of the intersection center
        while len(self.corner_waypoints) > 1 and math.hypot(
            self.corner_waypoints[0][0] - rx, self.corner_waypoints[0][1] - ry
        ) <= 0.06:
            reached = self.corner_waypoints.pop(0)
            self.rotating_in_place = True
            self.get_logger().info(
                f"Reached corridor junction ({reached[0]:.2f}, {reached[1]:.2f}); "
                f"{len(self.corner_waypoints)} segment(s) remaining..."
            )

        tx, ty = self.corner_waypoints[0]
        seg_dist = math.hypot(tx - rx, ty - ry)
        target_yaw = math.atan2(ty - ry, tx - rx)
        yaw_err = wrap_angle(target_yaw - ryaw)

        # Hysteresis rotate-in-place: enter rotation if |yaw_err| > 0.25 rad (~14 deg),
        # exit rotation only when aligned within 0.06 rad (~3.4 deg)
        if abs(yaw_err) > 0.25:
            self.rotating_in_place = True
        elif abs(yaw_err) < 0.06:
            self.rotating_in_place = False

        max_rot_w = 1.0 if self.broadcast_tf else 0.55
        max_lin_v = 0.20 if self.broadcast_tf else 0.16

        if self.rotating_in_place:
            v = 0.0
            w = max(-max_rot_w, min(max_rot_w, 1.8 * yaw_err))
            if abs(w) < 0.12:
                w = math.copysign(0.12, yaw_err)
        else:
            # Smooth approach speed toward the corner / final goal
            v = min(max_lin_v, max(0.06, 0.85 * seg_dist)) * math.cos(yaw_err)
            w = max(-max_rot_w, min(max_rot_w, 2.0 * yaw_err))

        self.publish_cmd(v, w)

        if self.step_count % 15 == 0:
            self.publish_paths(rx, ry)
        if self.step_count % 50 == 0:
            self.get_logger().info(f"Navigating... Distance to current corner: {seg_dist:.2f} m (Goal: {gx:.2f}, {gy:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = GoalManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

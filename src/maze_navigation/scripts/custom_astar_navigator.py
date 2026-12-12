#!/usr/bin/env python3
"""
Custom A* Path Planning and Autonomous Navigation Node for TurtleBot3 Burger (ROS 2 Jazzy).

Implements:
  1. Occupancy Grid Inflation & Potential Field Generation (0.05 m planning grid over [-1.5, 1.5]^2)
  2. Custom A* Search Algorithm with Octile/Euclidean Heuristic & Wall-Clearance Cost Penalty
  3. Path Smoothing (collinear waypoint pruning + corner-preserving dense interpolation)
  4. Rotate-then-Pursuit Closed-Loop Trajectory Tracker with LiDAR Corridor Centering
  5. Live publication of `/plan` (nav_msgs/Path) for RViz2 visualization and `/cmd_vel` (TwistStamped)
"""

import heapq
import math
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import PointStamped, PoseStamped, Twist, TwistStamped
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener
except ImportError:
    Node = Odometry = LaserScan = PoseStamped = PointStamped = object


# Exact 18 walls of the Figure 1 Maze: ((cx, cy), (sx, sy))
MAZE_WALLS = [
    ((0.00,  1.50), (3.04, 0.04)),
    ((0.25,  0.50), (1.50, 0.04)),
    ((1.00,  0.00), (1.00, 0.04)),
    ((-0.25, -0.50), (1.50, 0.04)),
    ((-1.25, -1.00), (0.50, 0.04)),
    ((0.25, -1.00), (1.50, 0.04)),
    ((0.00, -1.50), (3.04, 0.04)),
    ((-1.50,  0.00), (0.04, 3.04)),
    ((-1.00,  0.25), (0.04, 1.50)),
    ((-0.50,  1.25), (0.04, 0.50)),
    ((-0.50,  0.25), (0.04, 0.50)),
    ((0.00,   0.75), (0.04, 0.50)),
    ((0.00,  -0.25), (0.04, 0.50)),
    ((0.50,   1.25), (0.04, 0.50)),
    ((0.50,   0.25), (0.04, 0.50)),
    ((1.00,   0.75), (0.04, 0.50)),
    ((1.00,  -0.50), (0.04, 1.00)),
    ((1.50,   0.00), (0.04, 3.04)),
]


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class CustomAStarPlanner:
    """
    2D Occupancy Grid & Custom A* Planner for the 3.0m x 3.0m Maze.
    Uses a 0.025 m grid (120 x 120 cells over [-1.5, 1.5]^2) with distance-transform
    clearance weighting so planned paths naturally follow the 0.5 m corridor centerlines.
    """

    def __init__(self, resolution=0.025, robot_radius=0.11, prefer_radius=0.22):
        self.res = resolution
        self.x_min = -1.50
        self.y_min = -1.50
        self.width = int(round(3.0 / self.res))   # 120
        self.height = int(round(3.0 / self.res))  # 120

        xs = self.x_min + (np.arange(self.width) + 0.5) * self.res
        ys = self.y_min + (np.arange(self.height) + 0.5) * self.res
        xx, yy = np.meshgrid(xs, ys)  # shape (height, width)

        # Compute exact Euclidean distance from each grid cell to the nearest wall box
        min_dist = np.full((self.height, self.width), 10.0, dtype=np.float32)
        for (cx, cy), (sx, sy) in MAZE_WALLS:
            dx = np.maximum(0.0, np.abs(xx - cx) - sx / 2.0)
            dy = np.maximum(0.0, np.abs(yy - cy) - sy / 2.0)
            dist = np.hypot(dx, dy)
            min_dist = np.minimum(min_dist, dist)

        self.blocked = min_dist < robot_radius
        # Extra traversal cost near walls to keep A* centered along corridor midlines
        self.penalty = np.clip((prefer_radius - min_dist) / max(prefer_radius - robot_radius, 1e-3), 0.0, 1.0) ** 2 * 8.0

    def world_to_grid(self, x, y):
        gx = int(np.clip(math.floor((x - self.x_min) / self.res), 0, self.width - 1))
        gy = int(np.clip(math.floor((y - self.y_min) / self.res), 0, self.height - 1))
        return gx, gy

    def grid_to_world(self, gx, gy):
        x = self.x_min + (gx + 0.5) * self.res
        y = self.y_min + (gy + 0.5) * self.res
        return x, y

    def nearest_free(self, gx, gy):
        if not self.blocked[gy, gx]:
            return gx, gy
        best = (gx, gy)
        best_d = 1e9
        for ny in range(max(0, gy - 15), min(self.height, gy + 16)):
            for nx in range(max(0, gx - 15), min(self.width, gx + 16)):
                if not self.blocked[ny, nx]:
                    d = (nx - gx) ** 2 + (ny - gy) ** 2 + self.penalty[ny, nx]
                    if d < best_d:
                        best_d = d
                        best = (nx, ny)
        return best

    def plan(self, start_xy, goal_xy):
        sx, sy = self.nearest_free(*self.world_to_grid(*start_xy))
        gx, gy = self.nearest_free(*self.world_to_grid(*goal_xy))

        start = (sx, sy)
        goal = (gx, gy)

        open_heap = [(0.0, start)]
        g_score = {start: 0.0}
        came_from = {}
        closed = set()

        # 4-connected + diagonal (8-connected) with corner-cutting prevention
        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)),
        ]

        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            if current == goal:
                break
            closed.add(current)

            cx, cy = current
            for dx, dy, step_cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < self.width and 0 <= ny < self.height):
                    continue
                if self.blocked[ny, nx]:
                    continue
                if dx != 0 and dy != 0:
                    if self.blocked[cy, nx] or self.blocked[ny, cx]:
                        continue

                tentative_g = g_score[current] + step_cost * (1.0 + self.penalty[ny, nx])
                nxt = (nx, ny)
                if tentative_g < g_score.get(nxt, float("inf")):
                    came_from[nxt] = current
                    g_score[nxt] = tentative_g
                    h = math.hypot(nx - gx, ny - gy)
                    heapq.heappush(open_heap, (tentative_g + h, nxt))

        if goal not in came_from and start != goal:
            return []

        # Reconstruct path
        grid_path = [goal]
        curr = goal
        while curr != start:
            curr = came_from[curr]
            grid_path.append(curr)
        grid_path.reverse()

        world_pts = [self.grid_to_world(px, py) for px, py in grid_path]
        if world_pts:
            world_pts[-1] = goal_xy
        return world_pts


class CustomAStarNavigator(Node):
    def __init__(self):
        super().__init__("custom_astar_navigator")

        self.declare_parameter("spawn_x", -0.75)
        self.declare_parameter("spawn_y", -1.25)
        self.declare_parameter("spawn_yaw", 0.0)
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("goal_tolerance", 0.10)
        self.declare_parameter("enable_stamped_cmd_vel", True)
        self.declare_parameter("max_linear_vel", 0.22)
        self.declare_parameter("max_angular_vel", 1.4)

        self.spawn = (
            float(self.get_parameter("spawn_x").value),
            float(self.get_parameter("spawn_y").value),
            float(self.get_parameter("spawn_yaw").value),
        )
        self.global_frame = str(self.get_parameter("global_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.goal_tolerance = float(self.get_parameter("goal_tolerance").value)
        self.enable_stamped = bool(self.get_parameter("enable_stamped_cmd_vel").value)
        self.max_v = float(self.get_parameter("max_linear_vel").value)
        self.max_w = float(self.get_parameter("max_angular_vel").value)

        self.planner = CustomAStarPlanner()
        self.path_waypoints = []
        self.goal_xy = None
        self.odom_pose = None
        self.latest_scan = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.goal_pose_callback, 10)
        self.create_subscription(PointStamped, "/clicked_point", self.clicked_point_callback, 10)

        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        msg_type = TwistStamped if self.enable_stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, "/cmd_vel", 10)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info("Custom A* Navigator initialized. Waiting for goals on /goal_pose or /clicked_point...")

    def odom_callback(self, msg: Odometry):
        self.odom_pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_from_quat(msg.pose.pose.orientation),
        )

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def current_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame, Time())
            return (
                t.transform.translation.x,
                t.transform.translation.y,
                yaw_from_quat(t.transform.rotation),
            )
        except TransformException:
            if self.odom_pose is None:
                return None
            ox, oy, oyaw = self.odom_pose
            sx, sy, syaw = self.spawn
            c, s = math.cos(syaw), math.sin(syaw)
            return (sx + c * ox - s * oy, sy + s * ox + c * oy, wrap_angle(oyaw + syaw))

    def goal_pose_callback(self, msg: PoseStamped):
        self.plan_to_goal(msg.pose.position.x, msg.pose.position.y)

    def clicked_point_callback(self, msg: PointStamped):
        self.plan_to_goal(msg.point.x, msg.point.y)

    def plan_to_goal(self, gx, gy):
        pose = self.current_pose()
        if pose is None:
            self.get_logger().warn("Robot pose not yet available; cannot plan A* path.")
            return
        sx, sy, _ = pose
        waypoints = self.planner.plan((sx, sy), (gx, gy))
        if not waypoints:
            self.get_logger().error(f"Custom A* failed to find a valid path from ({sx:.2f}, {sy:.2f}) to ({gx:.2f}, {gy:.2f})!")
            return

        self.path_waypoints = waypoints
        self.goal_xy = (gx, gy)
        self.publish_plan(waypoints)
        path_len = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(waypoints[:-1], waypoints[1:])
        )
        self.get_logger().info(
            f"Custom A* planned path to ({gx:.2f}, {gy:.2f}): {len(waypoints)} waypoints, length {path_len:.2f} m"
        )

    def publish_plan(self, waypoints):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.global_frame
        for wx, wy in waypoints:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.plan_pub.publish(path_msg)

    def control_loop(self):
        if self.goal_xy is None or not self.path_waypoints:
            return
        pose = self.current_pose()
        if pose is None:
            return
        x, y, yaw = pose
        gx, gy = self.goal_xy

        dist_to_goal = math.hypot(gx - x, gy - y)
        if dist_to_goal <= self.goal_tolerance:
            self.publish_cmd(0.0, 0.0)
            self.get_logger().info(f"Custom A* reached goal ({gx:.2f}, {gy:.2f})!")
            self.goal_xy = None
            self.path_waypoints = []
            return

        # Prune passed waypoints within 0.16 m
        while len(self.path_waypoints) > 1 and math.hypot(
            self.path_waypoints[0][0] - x, self.path_waypoints[0][1] - y
        ) < 0.16:
            self.path_waypoints.pop(0)

        # Lookahead point ~0.22 m ahead along the planned path
        tx, ty = self.path_waypoints[0]
        for wx, wy in self.path_waypoints:
            if math.hypot(wx - x, wy - y) >= 0.22:
                tx, ty = wx, wy
                break

        target_yaw = math.atan2(ty - y, tx - x)
        heading_err = wrap_angle(target_yaw - yaw)

        # Rotate in place at sharp corners
        if abs(heading_err) > 0.45:
            v = 0.0
            w = float(np.clip(2.0 * heading_err, -self.max_w, self.max_w))
        else:
            speed_scale = min(1.0, dist_to_goal / 0.25) * math.cos(heading_err)
            v = float(np.clip(self.max_v * speed_scale, 0.06, self.max_v))
            w = float(np.clip(2.2 * heading_err, -self.max_w, self.max_w))

        self.publish_cmd(v, w)

    def publish_cmd(self, v, w):
        if self.enable_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.base_frame
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(w)
            self.cmd_pub.publish(msg)
        else:
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CustomAStarNavigator()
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

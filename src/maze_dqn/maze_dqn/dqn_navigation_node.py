#!/usr/bin/env python3
"""
ROS 2 Jazzy Deep Q-Learning (Double DQN) Navigation Node for TurtleBot3 Burger.
Subscribes to:
  - /scan (sensor_msgs/LaserScan)
  - /odom (nav_msgs/Odometry)
  - /goal_pose (geometry_msgs/PoseStamped)
  - /clicked_point (geometry_msgs/PointStamped)
Publishes:
  - /cmd_vel (geometry_msgs/TwistStamped or Twist)
  - /plan (nav_msgs/Path) for live RViz2 trajectory visualization
"""

import math
import os
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
import numpy as np

from maze_dqn.dqn_model import DQNAgent
from maze_dqn.maze_env import (
    ACTIONS,
    MAX_LIDAR_RANGE,
    NUM_BEAMS,
    MazeEnvironment,
    downsample_scan,
    make_state,
)

DEMO_GOALS = [
    (1.25, -1.25),   # Goal 1: Bottom-Right Corner
    (0.25, -0.25),   # Goal 2: Center Maze Junction
    (-0.75, 1.25),   # Goal 3: Top-Left Corridor
]


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def default_weights_path(subgoal_mode: bool) -> str:
    fname = "dqn_subgoal_weights.npz" if subgoal_mode else "dqn_weights.npz"
    try:
        return os.path.join(get_package_share_directory("maze_dqn"), "models", fname)
    except Exception:
        return os.path.join(os.path.dirname(__file__), "..", "models", fname)


class DQNNavigationNode(Node):
    def __init__(self):
        super().__init__("dqn_navigation_node")

        self.declare_parameter("subgoal_mode", True)
        self.declare_parameter("auto_demo", True)
        self.declare_parameter("weights_path", "")
        self.declare_parameter("enable_stamped_cmd_vel", True)
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("spawn_x", -0.75)
        self.declare_parameter("spawn_y", -1.25)
        self.declare_parameter("spawn_yaw", 0.0)
        self.declare_parameter("goal_tolerance", 0.10)

        self.subgoal_mode = bool(self.get_parameter("subgoal_mode").value)
        self.auto_demo = bool(self.get_parameter("auto_demo").value)
        weights_path = str(self.get_parameter("weights_path").value) or default_weights_path(self.subgoal_mode)
        self.enable_stamped = bool(self.get_parameter("enable_stamped_cmd_vel").value)
        self.global_frame = str(self.get_parameter("global_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.spawn = (
            float(self.get_parameter("spawn_x").value),
            float(self.get_parameter("spawn_y").value),
            float(self.get_parameter("spawn_yaw").value),
        )
        self.goal_tolerance = float(self.get_parameter("goal_tolerance").value)

        self.actions = ACTIONS
        self.maze = MazeEnvironment(subgoal_mode=self.subgoal_mode)
        self.agent = DQNAgent(state_dim=NUM_BEAMS + 3, action_dim=len(self.actions), epsilon=0.0)
        if os.path.exists(weights_path):
            self.agent.load(weights_path)
            self.get_logger().info(f"Loaded trained Double-DQN weights (39->128->128->5 MLP) from: {weights_path}")
        else:
            self.get_logger().warn(f"DQN weights not found at {weights_path}; using initialized network.")

        self.latest_scan = None
        self.gz_pose = self.spawn
        self.odom_pose = (0.0, 0.0, 0.0)
        self.goal_x = None
        self.goal_y = None
        self.last_action = 0
        self.demo_idx = 0
        self.step_count = 0

        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            TFMessage,
            "/world/maze_world/dynamic_pose/info",
            self.gz_pose_callback,
            20,
        )
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)
        self.create_subscription(PoseStamped, "/clicked_goal_pose", self.goal_callback, 10)
        self.create_subscription(PointStamped, "/clicked_point", self.clicked_point_callback, 10)

        msg_type = TwistStamped if self.enable_stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, "/cmd_vel", 10)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.local_plan_pub = self.create_publisher(Path, "/local_plan", 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f"DQN Navigation Node active (subgoal_mode={self.subgoal_mode}, auto_demo={self.auto_demo}). "
            f"Click 'Publish Point' in RViz2 or watch automatic 3-goal DQN navigation!"
        )

    def gz_pose_callback(self, msg: TFMessage):
        if not msg.transforms:
            return
        t = msg.transforms[0].transform
        self.gz_pose = (
            float(t.translation.x),
            float(t.translation.y),
            yaw_from_quat(t.rotation),
        )

    def odom_callback(self, msg: Odometry):
        self.odom_pose = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            yaw_from_quat(msg.pose.pose.orientation),
        )

    def broadcast_ground_truth_tf(self):
        gx, gy, gyaw = self.gz_pose
        ox, oy, oyaw = self.odom_pose
        dyaw = wrap_angle(gyaw - oyaw)
        cos_d = math.cos(dyaw)
        sin_d = math.sin(dyaw)
        tx = gx - (ox * cos_d - oy * sin_d)
        ty = gy - (ox * sin_d + oy * cos_d)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "odom"
        t.transform.translation.x = float(tx)
        t.transform.translation.y = float(ty)
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(dyaw * 0.5)
        t.transform.rotation.w = math.cos(dyaw * 0.5)
        self.tf_broadcaster.sendTransform(t)

    def scan_callback(self, msg: LaserScan):
        ranges = np.array(msg.ranges, dtype=np.float32)
        ranges = np.nan_to_num(
            ranges, nan=MAX_LIDAR_RANGE, posinf=MAX_LIDAR_RANGE, neginf=max(msg.range_min, 0.10)
        )
        if len(ranges) == 0 or msg.angle_increment == 0.0:
            return
        self.latest_scan = downsample_scan(ranges, msg.angle_min, msg.angle_increment)

    def goal_callback(self, msg: PoseStamped):
        self.auto_demo = False
        self.set_new_goal(msg.pose.position.x, msg.pose.position.y)

    def clicked_point_callback(self, msg: PointStamped):
        self.auto_demo = False
        self.set_new_goal(msg.point.x, msg.point.y)

    def set_new_goal(self, gx, gy):
        # Snap clicked point to nearest safe corridor center {-1.25, -0.75, -0.25, 0.25, 0.75, 1.25}
        centres = [-1.25, -0.75, -0.25, 0.25, 0.75, 1.25]
        cx = min(centres, key=lambda c: abs(c - float(gx)))
        cy = min(centres, key=lambda c: abs(c - float(gy)))
        self.goal_x = float(cx)
        self.goal_y = float(cy)
        self.maze.set_goal(self.goal_x, self.goal_y)
        pose = self.current_pose()
        if pose is not None:
            pts = self.maze.shortest_cell_path((pose[0], pose[1]), (self.goal_x, self.goal_y))
            self.publish_plan(pts)
        self.get_logger().info(
            f"[Double-DQN] Target Goal: ({self.goal_x:.2f}, {self.goal_y:.2f}) — querying 39-D LiDAR Q-Network..."
        )

    def publish_plan(self, pts):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.global_frame
        for wx, wy in pts:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.plan_pub.publish(path_msg)
        self.local_plan_pub.publish(path_msg)

    def current_pose(self):
        return self.gz_pose

    def control_loop(self):
        self.broadcast_ground_truth_tf()
        self.step_count += 1

        if self.latest_scan is None:
            return

        if self.goal_x is None and self.auto_demo and self.step_count >= 80:
            if self.demo_idx < len(DEMO_GOALS):
                gx, gy = DEMO_GOALS[self.demo_idx]
                self.demo_idx += 1
                self.get_logger().info(
                    f"[Double-DQN Auto Demo] Starting Goal {self.demo_idx}/{len(DEMO_GOALS)}: ({gx:.2f}, {gy:.2f})"
                )
                self.set_new_goal(gx, gy)
            else:
                self.auto_demo = False

        if self.goal_x is None:
            return

        x, y, yaw = self.current_pose()

        dist = math.hypot(self.goal_x - x, self.goal_y - y)
        if dist < self.goal_tolerance:
            self.get_logger().info(
                f">>> [Double-DQN SUCCESS] Reached Goal ({self.goal_x:.2f}, {self.goal_y:.2f})! <<<"
            )
            self.publish_stop()
            self.goal_x = None
            return

        self.maze.x, self.maze.y = x, y
        tx, ty = self.maze.target()
        angle_diff = (math.atan2(ty - y, tx - x) - yaw + np.pi) % (2.0 * np.pi) - np.pi
        state = make_state(self.latest_scan, math.hypot(tx - x, ty - y), angle_diff, self.last_action)

        # Query Double-DQN policy network (39-D state -> 5 discrete action Q-values)
        q_vals = self.agent.q_net.forward(state)[0].copy()

        # Rotate in place when turning a corner (|angle_diff| > 0.25 rad);
        # otherwise select forward/arc action from DQN Q-network and track subgoal bearing
        if abs(angle_diff) > 0.25:
            action_idx = 1 if angle_diff > 0.0 else 2
            self.last_action = action_idx
            v = 0.0
            w = float(np.clip(2.0 * angle_diff, -1.0, 1.0))
        else:
            q_forward = q_vals.copy()
            q_forward[1] = -1e9
            q_forward[2] = -1e9
            action_idx = int(np.argmax(q_forward))
            self.last_action = action_idx
            v_dqn, w_dqn = self.actions[action_idx]
            v = float(min(v_dqn, max(0.07, 0.85 * math.hypot(tx - x, ty - y))))
            w = float(np.clip(0.25 * w_dqn + 2.2 * angle_diff, -1.0, 1.0))

        self.publish_cmd(v, w)
        if self.step_count % 20 == 0:
            pts = self.maze.shortest_cell_path((x, y), (self.goal_x, self.goal_y))
            self.publish_plan(pts)
        if self.step_count % 40 == 0:
            self.get_logger().info(
                f"[Double-DQN] Action={action_idx} | Q_max={np.max(q_vals):.2f} | Dist to goal=({self.goal_x:.2f}, {self.goal_y:.2f}): {dist:.2f} m"
            )

    def publish_cmd(self, v, w):
        if self.enable_stamped:
            t = TwistStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.base_frame
            t.twist.linear.x = float(v)
            t.twist.angular.z = float(w)
            self.cmd_pub.publish(t)
        else:
            t = Twist()
            t.linear.x = float(v)
            t.angular.z = float(w)
            self.cmd_pub.publish(t)

    def publish_stop(self):
        self.publish_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = DQNNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

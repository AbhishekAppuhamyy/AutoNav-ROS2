#!/usr/bin/env python3
"""
Automated VIVA Demonstration & Multi-Goal Benchmark Node for IE4060 Assignment 02 (ROS 2 Jazzy).

Dispatches three distinct goal locations across the Figure 1 Maze:
  1. Goal 1 (Corridor Junction):    (-0.25, -0.75)
  2. Goal 2 (Central Passage):      ( 0.75,  0.75)
  3. Goal 3 (Far Maze Destination): ( 1.25,  1.25)

Records real-time simulation metrics from Gazebo Harmonic (/clock, /odom, /scan, /tf):
  - Travel Time (s)
  - Odometry Path Length (m)
  - Minimum Obstacle Clearance (m)
  - Collision Count
Saves per-trial rows to CSV (e.g. docs/raw_trials.csv) and prints a formatted VIVA summary table.
"""

import csv
import math
import os
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


CSV_FIELDS = [
    "Method",
    "Trial",
    "Goal",
    "Goal_x",
    "Goal_y",
    "Start_x",
    "Start_y",
    "Success",
    "Status",
    "Time_s",
    "Path_Length_m",
    "Collisions",
    "Min_Clearance_m",
]


class VivaDemo(Node):
    def __init__(self):
        super().__init__(
            "viva_demo_node",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.declare_parameter("method", "Nav2 (Dijkstra)")
        self.declare_parameter("controller", "nav2")  # 'nav2', 'dqn', or 'astar'
        self.declare_parameter("trials", 1)
        self.declare_parameter("results_csv", "")
        self.declare_parameter("goal_timeout_sec", 90.0)
        self.declare_parameter("pause_between_goals_sec", 2.0)
        self.declare_parameter("collision_range_m", 0.105)
        self.declare_parameter("goal_tolerance_m", 0.15)
        self.declare_parameter("spawn_x", -0.75)
        self.declare_parameter("spawn_y", -1.25)

        self.method = str(self.get_parameter("method").value)
        self.controller = str(self.get_parameter("controller").value).lower()
        self.trials = int(self.get_parameter("trials").value)
        self.results_csv = str(self.get_parameter("results_csv").value)
        self.goal_timeout = float(self.get_parameter("goal_timeout_sec").value)
        self.pause = float(self.get_parameter("pause_between_goals_sec").value)
        self.collision_threshold = float(self.get_parameter("collision_range_m").value)
        self.goal_tolerance = float(self.get_parameter("goal_tolerance_m").value)

        self._action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.create_subscription(Odometry, "/odom", self.odom_callback, 20)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 20)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goals = [
            {"name": "Goal 1 (Corridor Junction)",     "x": -0.25, "y": -0.75, "yaw": 0.0},
            {"name": "Goal 2 (Central Passage)",       "x":  0.75, "y":  0.75, "yaw": 1.57},
            {"name": "Goal 3 (Far Maze Destination)",  "x":  1.25, "y":  1.25, "yaw": 0.0},
        ]
        self.queue = [(t + 1, g) for t in range(self.trials) for g in self.goals]
        self.results = []
        self.done = False

        self.active = False
        self.goal_handle = None
        self.next_send_time = None
        self.leg = None
        self.last_odom_xy = None

        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f"VIVA Demo initialized: method='{self.method}', controller='{self.controller}', trials={self.trials}"
        )

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        if self.active and self.last_odom_xy is not None:
            step_d = math.hypot(p.x - self.last_odom_xy[0], p.y - self.last_odom_xy[1])
            if step_d < 0.5:
                self.leg["path"] += step_d
        self.last_odom_xy = (p.x, p.y)

    def scan_callback(self, msg: LaserScan):
        if not self.active:
            return
        r_min = max(msg.range_min, 0.08)
        valid = [r for r in msg.ranges if math.isfinite(r) and r_min <= r <= msg.range_max]
        if not valid:
            return
        m = min(valid)
        self.leg["min_clear"] = min(self.leg["min_clear"], m)
        colliding = m < self.collision_threshold
        if colliding and not self.leg["in_collision"]:
            self.leg["collisions"] += 1
            self.get_logger().warn(f"Wall contact detected: min scan = {m:.3f} m")
        self.leg["in_collision"] = colliding

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
            return t.transform.translation.x, t.transform.translation.y
        except TransformException:
            if self.last_odom_xy is None:
                return float("nan"), float("nan")
            return (
                float(self.get_parameter("spawn_x").value) + self.last_odom_xy[0],
                float(self.get_parameter("spawn_y").value) + self.last_odom_xy[1],
            )

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if self.done or self.sim_now() <= 0.0:
            return

        if self.active and self.controller in ("dqn", "astar", "topic"):
            x, y = self.robot_xy()
            if self.leg["path"] < 0.02 and (self.sim_now() - self.leg["last_pub"]) > 1.0:
                self.goal_pub.publish(self.leg["pose_msg"])
                self.leg["last_pub"] = self.sim_now()
            if math.hypot(self.leg["target"]["x"] - x, self.leg["target"]["y"] - y) <= self.goal_tolerance:
                self.finish_leg(GoalStatus.STATUS_SUCCEEDED)
            elif self.sim_now() - self.leg["t0"] > self.goal_timeout:
                self.get_logger().warn(f"{self.controller.upper()} goal timed out after {self.goal_timeout:.1f}s.")
                self.finish_leg(GoalStatus.STATUS_ABORTED)
            return

        if self.active:
            # Also check if robot physically entered goal tolerance even while controller finishes yaw alignment
            x, y = self.robot_xy()
            if (
                math.isfinite(x)
                and math.hypot(self.leg["target"]["x"] - x, self.leg["target"]["y"] - y) <= self.goal_tolerance
                and self.sim_now() - self.leg["t0"] > 1.0
            ):
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                    self.goal_handle = None
                self.finish_leg(GoalStatus.STATUS_SUCCEEDED)
                return

            if self.sim_now() - self.leg["t0"] > self.goal_timeout and self.goal_handle is not None:
                self.get_logger().warn("Nav2 goal timed out, cancelling.")
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
                self.finish_leg(GoalStatus.STATUS_ABORTED)
            return

        if self.next_send_time is not None and self.sim_now() < self.next_send_time:
            return
        if not self.queue:
            self.display_summary()
            self.done = True
            return
        if self.controller == "nav2" and not self._action_client.server_is_ready():
            self.get_logger().info("Waiting for Nav2 NavigateToPose action server...", throttle_duration_sec=3.0)
            return
        if not math.isfinite(self.robot_xy()[0]):
            self.get_logger().info("Waiting for initial /odom or TF...", throttle_duration_sec=3.0)
            return

        self.send_goal(*self.queue.pop(0))

    def send_goal(self, trial, target):
        self.get_logger().info(
            f"--- [{self.method}] Trial {trial}: Navigating to {target['name']} ({target['x']:.2f}, {target['y']:.2f}) ---"
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(target["x"])
        goal_msg.pose.pose.position.y = float(target["y"])
        goal_msg.pose.pose.position.z = 0.0

        yaw = float(target["yaw"])
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        sx, sy = self.robot_xy()
        self.leg = {
            "trial": trial,
            "target": target,
            "t0": self.sim_now(),
            "last_pub": self.sim_now(),
            "pose_msg": goal_msg.pose,
            "path": 0.0,
            "collisions": 0,
            "in_collision": False,
            "min_clear": 0.22,
            "start": (sx, sy),
        }
        self.active = True

        if self.controller in ("dqn", "astar", "topic"):
            self.goal_pub.publish(goal_msg.pose)
            return

        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

    def feedback_callback(self, feedback_msg):
        dist = feedback_msg.feedback.distance_remaining
        self.get_logger().info(f"Distance remaining: {dist:.2f} m", throttle_duration_sec=2.0)

    def goal_response_callback(self, future):
        if not self.active:
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal {self.leg['target']['name']} rejected by Nav2!")
            self.finish_leg(GoalStatus.STATUS_ABORTED)
            return
        self.goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        if not self.active:
            return
        status = future.result().status
        # Check if robot reached within goal_tolerance even if canceled/preempted
        x, y = self.robot_xy()
        if math.hypot(self.leg["target"]["x"] - x, self.leg["target"]["y"] - y) <= self.goal_tolerance + 0.05:
            status = GoalStatus.STATUS_SUCCEEDED
        self.finish_leg(status)

    def finish_leg(self, status):
        if not self.active:
            return
        self.active = False
        self.goal_handle = None
        leg = self.leg
        elapsed = max(0.01, self.sim_now() - leg["t0"])
        success = status == GoalStatus.STATUS_SUCCEEDED
        row = {
            "Method": self.method,
            "Trial": leg["trial"],
            "Goal": leg["target"]["name"],
            "Goal_x": leg["target"]["x"],
            "Goal_y": leg["target"]["y"],
            "Start_x": f"{leg['start'][0]:.3f}",
            "Start_y": f"{leg['start'][1]:.3f}",
            "Success": int(success),
            "Status": int(status),
            "Time_s": f"{elapsed:.2f}",
            "Path_Length_m": f"{leg['path']:.3f}",
            "Collisions": leg["collisions"],
            "Min_Clearance_m": f"{leg['min_clear']:.3f}",
        }
        self.results.append(row)
        self.write_csv(row)
        if success:
            self.get_logger().info(
                f"SUCCESS: {leg['target']['name']} reached in {elapsed:.2f} s | "
                f"Path: {leg['path']:.2f} m | Collisions: {leg['collisions']} | "
                f"Min Clearance: {leg['min_clear']:.3f} m"
            )
        else:
            self.get_logger().warn(f"FAILED: {leg['target']['name']} (status {status}) after {elapsed:.2f} s.")
        self.next_send_time = self.sim_now() + self.pause

    def write_csv(self, row):
        if not self.results_csv:
            return
        path = os.path.expanduser(self.results_csv)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        new_file = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            if new_file:
                writer.writeheader()
            writer.writerow(row)

    def display_summary(self):
        print("\n" + "=" * 96)
        print(f"       IE4060 VIVA DEMONSTRATION SUMMARY — {self.method}")
        print("=" * 96)
        print(
            f"{'Trial':<6} | {'Goal Target':<30} | {'Status':<8} | {'Time (s)':<9} | "
            f"{'Path (m)':<9} | {'MinClear (m)':<12} | {'Collisions':<10}"
        )
        print("-" * 96)
        for r in self.results:
            st = "SUCCESS" if r["Success"] else "FAILED"
            print(
                f"{r['Trial']:<6} | {r['Goal']:<30} | {st:<8} | {r['Time_s']:<9} | "
                f"{r['Path_Length_m']:<9} | {r['Min_Clearance_m']:<12} | {r['Collisions']:<10}"
            )
        print("=" * 96 + "\n")


def main(args=None):
    rclpy.init(args=args)
    demo = VivaDemo()
    try:
        while rclpy.ok() and not demo.done:
            rclpy.spin_once(demo, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        demo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

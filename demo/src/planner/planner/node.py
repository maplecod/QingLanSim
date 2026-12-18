"""订阅局部栅格、车体位姿和目标位姿，发布路径与速度。"""
from __future__ import annotations

import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Empty

from planner.cycle import global_path, yaw_of_pose
from planner.goal import read_goal
from planner.local import choose
from planner.params import DEFAULTS, configure


class GoalPlanner(Node):
    def __init__(self, **kwargs):
        super().__init__("planner", **kwargs)
        self.failed = ""
        self._lock = threading.Lock()
        self._pose = None
        self._pose_wall = 0.0
        self._goal = None
        self._cost = None
        self._origin = (0.0, 0.0)
        self._resolution = 0.05
        self._map_wall = 0.0
        self._path = []
        self._local = []
        self._reference = []
        self._curve = None
        self._last_cmd = (0.0, 0.0)
        self._final = False
        self._status = "idle"
        self._active = False
        self._stop_left = 0
        self._next_plan = 0.0
        self._failure_note = ""
        try:
            self._configure()
        except Exception as exc:
            self.failed = str(exc)

    def _configure(self):
        names = [name for name in DEFAULTS if name != "use_sim_time"]
        # 配置里写成 5 和 5.0 都要能读。按默认值的小数类型声明时，整数会被拒绝并让进程退出。
        flexible = ParameterDescriptor(dynamic_typing=True)
        for name in names:
            self.declare_parameter(name, DEFAULTS[name], flexible)
        self.cfg = configure({name: self.get_parameter(name).value for name in names})
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        map_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, self.cfg["map_topic"], self._on_map, map_qos)
        self.create_subscription(PoseStamped, self.cfg["pose_topic"], self._on_pose, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, self.cfg["goal_topic"], self._on_goal, reliable)
        self.create_subscription(Empty, self.cfg["goal_topic"] + "_cancel", self._on_cancel, reliable)
        self._cmd = self.create_publisher(Twist, self.cfg["cmd_topic"], reliable)
        self._plan = self.create_publisher(Path, self.cfg["plan_topic"], reliable)
        self._trajectory = self.create_publisher(Path, self.cfg["trajectory_topic"], reliable)
        self.create_timer(1.0 / self.cfg["control_rate"], self._tick)
        self.get_logger().info(
            f"局部方法 {self.cfg['local_method']}，全局方法 {self.cfg['global_method']}，"
            f"巡航速度 {self.cfg['speed']:.2f} m/s，"
            f"目标 {self.cfg['goal_topic']}，速度话题 {self.cfg['cmd_topic']}，"
            f"局部轨迹 {self.cfg['trajectory_topic']}")

    def _on_map(self, msg):
        if msg.header.frame_id != self.cfg["map_frame"] or msg.info.width < 1 or msg.info.height < 1:
            return
        cost = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        with self._lock:
            self._cost = cost
            self._origin = (msg.info.origin.position.x, msg.info.origin.position.y)
            self._resolution = float(msg.info.resolution)
            self._map_wall = time.monotonic()

    def _on_pose(self, msg):
        try:
            if msg.header.frame_id != self.cfg["map_frame"]:
                raise ValueError("位姿坐标系必须是 " + self.cfg["map_frame"])
            q = msg.pose.orientation
            yaw = yaw_of_pose(q.x, q.y, q.z, q.w)
            pose = (msg.pose.position.x, msg.pose.position.y, yaw)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        with self._lock:
            self._pose = pose
            self._pose_wall = time.monotonic()

    def _on_goal(self, msg):
        try:
            p, q = msg.pose.position, msg.pose.orientation
            goal = read_goal(msg.header.frame_id, p.x, p.y, q.x, q.y, q.z, q.w, self.cfg["map_frame"])
        except ValueError as exc:
            self.get_logger().warning("忽略目标: " + str(exc))
            return
        with self._lock:
            self._goal = goal
            self._active = True
            self._stop_left = 0
            self._next_plan = 0.0
        yaw = "不限朝向" if goal.yaw is None else f"yaw {goal.yaw:.2f} rad"
        self.get_logger().info(f"新目标 ({goal.x:.2f}, {goal.y:.2f})，{yaw}")

    def _on_cancel(self, _msg):
        with self._lock:
            self._goal = None
            self._active = False
            self._path = []
            self._local = []
            self._reference = []
            self._curve = None
            self._last_cmd = (0.0, 0.0)
            self._final = False
            self._status = "cancelled"
            self._stop_left = 3
        self.get_logger().info("目标已取消")

    def _tick(self):
        now = time.monotonic()
        with self._lock:
            pose, goal, cost = self._pose, self._goal, self._cost
            origin, resolution = self._origin, self._resolution
            pose_fresh = pose is not None and now - self._pose_wall <= self.cfg["pose_timeout"]
            map_fresh = cost is not None and now - self._map_wall <= self.cfg["map_timeout"]
            linear = angular = 0.0
            if self._active and pose_fresh and map_fresh and goal is not None:
                goal_distance = math.hypot(pose[0] - goal.x, pose[1] - goal.y)
                goal_along = ((goal.x - pose[0]) * math.cos(pose[2])
                              + (goal.y - pose[1]) * math.sin(pose[2]))
                capture = max(self.cfg["xy_tolerance"] * 3, 1.0)
                if goal_distance <= self.cfg["xy_tolerance"] or (goal_along < 0 and goal_distance <= capture):
                    self._status = "arrived"
                else:
                    refresh = now >= self._next_plan or self._curve is None or not self._reference
                    if refresh:
                        ref, final, status = global_path(
                            cost, origin[0], origin[1], resolution, pose, goal, self.cfg)
                        self._reference, self._final = ref, final
                        self._curve = choose(
                            self.cfg["local_method"], cost, origin[0], origin[1], resolution,
                            pose, goal, ref, final, self._last_cmd, self.cfg, True, None) if ref else None
                        if self._curve is not None and getattr(self._curve, "finished", False):
                            self._status = "arrived"
                        elif self._curve is None or not self._curve.rows:
                            self._curve = None
                            self._local = []
                            self._status = status if not ref else "no-trajectory"
                            linear = angular = 0.0
                        self._next_plan = now + self.cfg["replan_period"]
                    if self._curve is not None and self._curve.rows:
                        linear, angular, status = self._curve.sample(
                            pose[0], pose[1], pose[2], self.cfg, goal)
                        self._local = self._curve.poses()
                        self._last_cmd = (linear, angular)
                        self._status = status
                    elif self._active:
                        linear = angular = 0.0
                        self._local = []
                if self._status == "arrived":
                    self._active = False
                    self._goal = None
                    self._path = []
                    self._local = []
                    self._reference = []
                    self._curve = None
                    self._last_cmd = (0.0, 0.0)
                    self._final = False
                    self._stop_left = 3
                    linear = angular = 0.0
                    self.get_logger().info("已到达目标")
            elif self._active:
                self._status = "stale"
            publish = self._active or self._stop_left > 0
            if self._stop_left > 0 and not self._active:
                linear = angular = 0.0
                self._stop_left -= 1
            plan = list(self._reference)
            local = list(self._local)
            failure = self._status if self._status in ("no-path", "no-free", "pose-outside", "no-trajectory") else ""
        if failure and failure != self._failure_note:
            self.get_logger().warning("规划失败，车辆停车：" + failure)
            self._failure_note = failure
        elif not failure:
            self._failure_note = ""
        if publish:
            msg = Twist()
            msg.linear.x, msg.angular.z = linear, angular
            self._cmd.publish(msg)
        if plan or local or not self._active:
            self._publish_path(self._plan, plan)
            self._publish_path(self._trajectory, local)

    def _publish_path(self, publisher, poses):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cfg["map_frame"]
        for point in poses:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            yaw = point[2] if len(point) > 2 else 0.0
            pose.pose.orientation.z = math.sin(yaw * 0.5)
            pose.pose.orientation.w = math.cos(yaw * 0.5)
            msg.poses.append(pose)
        publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GoalPlanner()
    if node.failed:
        node.get_logger().error(node.failed)
        node.destroy_node()
        rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

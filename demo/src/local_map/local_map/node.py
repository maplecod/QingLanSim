"""订阅激光扫描，发布随车滚动的占据栅格。"""
from __future__ import annotations

from array import array
from collections import deque
import threading

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from local_map.grid import LocalGrid
from local_map.params import DEFAULTS, configure
from local_map.scans import beams


class LocalMap(Node):
    def __init__(self, **kwargs):
        super().__init__("local_map", **kwargs)
        self.failed = ""
        self._lock = threading.Lock()
        self._pending = deque()
        self._tf_warned = False
        try:
            self._configure()
        except ValueError as exc:
            self.failed = str(exc)

    def _configure(self):
        names = [name for name in DEFAULTS if name != "use_sim_time"]
        for name in names:
            self.declare_parameter(name, DEFAULTS[name])
        self.cfg = configure({name: self.get_parameter(name).value for name in names})
        self.grid = LocalGrid(
            self.cfg["resolution"], self.cfg["width_m"], self.cfg["height_m"], self.cfg["inflation_radius"],
            self.cfg["hit_probability"], self.cfg["miss_probability"], self.cfg["occupied_probability"],
            self.cfg["free_probability"], self.cfg["odds_clip"])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        for topic in self.cfg["scan_topics"]:
            self.create_subscription(LaserScan, topic, self._on_scan, qos_profile_sensor_data)
        self.publisher = self.create_publisher(OccupancyGrid, self.cfg["map_topic"], QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        ))
        self.create_timer(1.0 / self.cfg["publish_rate"], self._publish)
        self.get_logger().info(
            "订阅 " + ", ".join(self.cfg["scan_topics"]) + f"，发布 {self.cfg['map_topic']}")

    def _stamp(self, stamp):
        if stamp.sec == 0 and stamp.nanosec == 0:
            return Time()
        return Time.from_msg(stamp)

    def _pose(self, frame, stamp):
        transform = self.buffer.lookup_transform(
            self.cfg["map_frame"], frame, stamp, timeout=Duration(nanoseconds=0))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w)

    def _on_scan(self, msg):
        if self.failed:
            return
        self._pending.append(msg)
        if len(self._pending) > 30:
            self._pending.popleft()
        self._drain()

    def _drain(self):
        """激光往往比同一时刻的 TF 先到。留到坐标可查再写入，过期帧丢掉。"""
        if self.failed:
            return
        kept = deque()
        while self._pending:
            msg = self._pending.popleft()
            stamp = self._stamp(msg.header.stamp)
            try:
                sensor = self._pose(msg.header.frame_id, stamp)
                base = self._pose(self.cfg["base_frame"], stamp)
            except TransformException:
                age = (self.get_clock().now() - stamp).nanoseconds
                if age > 1_000_000_000:
                    if not self._tf_warned:
                        self.get_logger().warning(
                            f"超过 1 秒仍没有 {self.cfg['map_frame']} 到激光或 {self.cfg['base_frame']} 的坐标变换")
                    self._tf_warned = True
                    continue
                kept.append(msg)
                kept.extend(self._pending)
                self._pending.clear()
                break
            self._tf_warned = False
            try:
                origin, ends, hits = beams(
                    sensor[0], sensor[1], msg.ranges, msg.angle_min, msg.angle_increment,
                    msg.range_min, msg.range_max, self.cfg["min_range"], self.cfg["max_range"])
                with self._lock:
                    self.grid.recenter(base[0][0], base[0][1])
                    self.grid.integrate(origin, ends, hits)
            except ValueError as exc:
                self.get_logger().warning(str(exc))
        self._pending = kept

    def _publish(self):
        self._drain()
        with self._lock:
            if not self.grid.ready:
                return
            costs = self.grid.costs()
            origin_x, origin_y = self.grid.origin_x, self.grid.origin_y
            resolution = self.grid.resolution
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.cfg["map_frame"]
        message.info.resolution = resolution
        message.info.width = costs.shape[1]
        message.info.height = costs.shape[0]
        message.info.origin.position.x = origin_x
        message.info.origin.position.y = origin_y
        message.info.origin.orientation.w = 1.0
        raw = np.ascontiguousarray(costs, dtype=np.int8)
        message.data = array("b", raw.tobytes())
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = LocalMap()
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

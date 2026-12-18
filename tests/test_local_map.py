"""局部占据栅格不依赖仿真器。ROS 可用时再检查一次话题接线。"""
from __future__ import annotations

from pathlib import Path
import math
import os
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "demo" / "src" / "local_map"))

from local_map.grid import LocalGrid
from local_map.params import configure
from local_map.rviz import rviz_text
from local_map.scans import beams


def _grid(**kwargs):
    values = dict(
        resolution=0.5, width_m=10.0, height_m=10.0, inflation_radius=0.0,
        hit_probability=0.75, miss_probability=0.35, occupied_probability=0.65,
        free_probability=0.35, odds_clip=4.0)
    values.update(kwargs)
    grid = LocalGrid(**values)
    grid.recenter(0.0, 0.0)
    return grid


def _yaw(angle):
    return (0.0, 0.0, math.sin(angle / 2.0), math.cos(angle / 2.0))


class Grid(unittest.TestCase):
    def test_hit_marks_the_end_and_clears_the_ray(self):
        grid = _grid()
        grid.integrate((0.0, 0.0), [(2.2, 0.0)], [True])
        costs = grid.costs()
        self.assertEqual(costs[grid.cell(2.2, 0.0)], 100)
        self.assertEqual(costs[grid.cell(1.0, 0.0)], 0)
        self.assertEqual(int(costs[grid.cell(0.0, 3.0)]), -1)

    def test_missing_return_does_not_occupy_the_end(self):
        grid = _grid()
        grid.integrate((0.0, 0.0), [(4.0, 0.0)], [False])
        costs = grid.costs()
        self.assertEqual(costs[grid.cell(4.0, 0.0)], 0)

    def test_inflation_stays_in_the_horizontal_radius(self):
        grid = _grid(inflation_radius=0.6)
        grid.integrate((0.0, 0.0), [(2.2, 0.0)], [True])
        costs = grid.costs()
        beside = grid.cell(2.2, 0.5)
        far = grid.cell(2.2, 2.0)
        self.assertGreater(int(costs[beside]), 0)
        self.assertLess(int(costs[beside]), 100)
        self.assertEqual(int(costs[far]), -1)

    def test_recenter_keeps_the_obstacle_on_the_same_world_point(self):
        grid = _grid()
        grid.integrate((0.0, 0.0), [(2.2, 0.0)], [True])
        grid.recenter(3.0, -1.0)
        self.assertEqual(grid.costs()[grid.cell(2.2, 0.0)], 100)

    def test_one_scan_of_car_sized_grid_stays_responsive(self):
        grid = LocalGrid(0.05, 20.0, 20.0, 0.35, 0.75, 0.35, 0.65, 0.35, 4.0)
        grid.recenter(0.0, 0.0)
        angles = np.linspace(-math.pi, math.pi, 541, endpoint=False)
        ends = np.column_stack((4.0 * np.cos(angles), 4.0 * np.sin(angles)))
        import time
        started = time.perf_counter()
        grid.integrate((0.8, 0.3), ends, np.ones(ends.shape[0], np.bool_))
        costs = grid.costs()
        elapsed = time.perf_counter() - started
        self.assertLess(elapsed, 0.5)
        self.assertEqual(costs.shape, (400, 400))
        self.assertGreater(int(np.count_nonzero(costs == 100)), 100)


class Beams(unittest.TestCase):
    def test_sensor_yaw_rotates_the_forward_ray(self):
        origin, ends, hits = beams(
            (1.0, 2.0, 0.5), _yaw(math.pi / 2.0), [2.0], 0.0, 0.0, 0.12, 30.0, 0.0, 0.0)
        self.assertEqual(hits.tolist(), [True])
        self.assertAlmostEqual(origin[0], 1.0)
        self.assertAlmostEqual(ends[0, 0], 1.0, places=5)
        self.assertAlmostEqual(ends[0, 1], 4.0, places=5)

    def test_invalid_ranges_are_dropped_and_infinity_clears(self):
        _, ends, hits = beams(
            (0.0, 0.0, 0.0), _yaw(0.0),
            [0.05, float("nan"), float("inf"), 40.0],
            -math.pi / 2, math.pi / 2, 0.12, 30.0, 0.0, 0.0)
        self.assertEqual(hits.tolist(), [False, False])
        self.assertAlmostEqual(ends[0, 0], 0.0, places=5)
        self.assertAlmostEqual(ends[0, 1], 30.0, places=5)
        self.assertAlmostEqual(ends[1, 0], -30.0, places=5)
        self.assertAlmostEqual(ends[1, 1], 0.0, places=5)

    def test_configured_ceiling_shortens_the_ray(self):
        _, ends, hits = beams(
            (0.0, 0.0, 0.0), _yaw(0.0), [8.0], 0.0, 0.0, 0.12, 30.0, 0.0, 5.0)
        self.assertEqual(hits.tolist(), [False])
        self.assertAlmostEqual(ends[0, 0], 5.0, places=5)


class Parameters(unittest.TestCase):
    def test_blank_topics_are_ignored_and_limits_are_checked(self):
        cfg = configure({"scan_topics": ["/scan", "", "/scan"], "inflation_radius": 0.0})
        self.assertEqual(cfg["scan_topics"], ["/scan"])
        with self.assertRaises(ValueError):
            configure({"scan_topics": ["", ""]})
        with self.assertRaises(ValueError):
            configure({"hit_probability": 0.4})
        with self.assertRaises(ValueError):
            configure({"width_m": 0.01, "resolution": 0.05})

    def test_rviz_uses_the_configured_frame_and_topic(self):
        text = rviz_text({"map_frame": "odom", "map_topic": "/car/local_map", "width_m": 12})
        self.assertIn('Fixed Frame: "odom"', text)
        self.assertIn('Value: "/car/local_map"', text)
        self.assertIn('Value: "/car/local_map_updates"', text)
        self.assertNotIn('Value: ""', text)
        self.assertIn("Class: rviz_default_plugins/Map", text)


class Boundary(unittest.TestCase):
    def test_package_does_not_reference_the_simulator(self):
        banned = ("qinglan", "gazebo", "isaac", "fleet.", "px4")
        folder = ROOT / "demo" / "src" / "local_map" / "local_map"
        for path in folder.glob("*.py"):
            text = path.read_text(encoding="utf8").lower()
            for word in banned:
                self.assertNotIn(word, text, path.name)


class RosWiring(unittest.TestCase):
    def test_scan_becomes_an_occupancy_grid(self):
        try:
            import rclpy
            from geometry_msgs.msg import TransformStamped
            from nav_msgs.msg import OccupancyGrid
            from rclpy.parameter import Parameter
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
            from sensor_msgs.msg import LaserScan
            from tf2_ros import StaticTransformBroadcaster
            from local_map.node import LocalMap
        except ImportError as exc:
            self.skipTest(str(exc))
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        log_dir = ROOT / "output" / "local_map_log"
        log_dir.mkdir(parents=True, exist_ok=True)
        os.environ["ROS_LOG_DIR"] = str(log_dir)
        rclpy.init(args=[])
        pub = node = None
        try:
            pub = rclpy.create_node("local_map_test_pub")
            node = LocalMap(parameter_overrides=[
                Parameter("scan_topics", Parameter.Type.STRING_ARRAY, ["/local_map_test/scan"]),
                Parameter("resolution", Parameter.Type.DOUBLE, 0.5),
                Parameter("width_m", Parameter.Type.DOUBLE, 10.0),
                Parameter("height_m", Parameter.Type.DOUBLE, 10.0),
                Parameter("inflation_radius", Parameter.Type.DOUBLE, 0.0),
                Parameter("publish_rate", Parameter.Type.DOUBLE, 10.0),
                Parameter("map_topic", Parameter.Type.STRING, "/local_map_test/map"),
            ])
            self.assertEqual(node.failed, "")
            frames = StaticTransformBroadcaster(pub)
            maps = []
            pub.create_subscription(OccupancyGrid, "/local_map_test/map", maps.append, QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            scans = pub.create_publisher(LaserScan, "/local_map_test/scan", qos_profile_sensor_data)
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(pub)
            executor.add_node(node)

            def static(child, x):
                message = TransformStamped()
                message.header.stamp = pub.get_clock().now().to_msg()
                message.header.frame_id = "map"
                message.child_frame_id = child
                message.transform.translation.x = x
                message.transform.rotation.w = 1.0
                return message

            scan = LaserScan()
            scan.header.frame_id = "laser"
            scan.angle_min = 0.0
            scan.angle_increment = 0.0
            scan.range_min, scan.range_max = 0.05, 30.0
            scan.ranges = [2.0]
            import time
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and not maps:
                now = pub.get_clock().now().to_msg()
                frames.sendTransform([static("base_link", 0.0), static("laser", 0.0)])
                scan.header.stamp = now
                scans.publish(scan)
                executor.spin_once(timeout_sec=0.05)
            self.assertTrue(maps, "未收到局部地图")
            message = maps[-1]
            self.assertEqual(message.header.frame_id, "map")
            self.assertEqual(message.info.width, 20)
            self.assertAlmostEqual(message.info.resolution, 0.5)
            origin_col = math.floor(0.0 / 0.5) - 10
            origin_row = math.floor(0.0 / 0.5) - 10
            column = int(math.floor(2.0 / 0.5) - origin_col)
            row = int(math.floor(0.0 / 0.5) - origin_row)
            self.assertEqual(message.data[row * message.info.width + column], 100)
            free_column = int(math.floor(1.0 / 0.5) - origin_col)
            self.assertEqual(message.data[row * message.info.width + free_column], 0)
        finally:
            if node is not None:
                node.destroy_node()
            if pub is not None:
                pub.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()

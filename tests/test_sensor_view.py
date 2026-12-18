"""sensor_view 的解码和画面不依赖 ROS 或仿真器。"""
from __future__ import annotations

from pathlib import Path
import os
import struct
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "demo" / "src" / "sensor_view"))

from sensor_view.canvas import POINT, STALE, compose, draw_bev
from sensor_view.decode import Field, cloud_xy, depth_meters, image_bgr, scan_xy
from sensor_view.params import selection
from sensor_view.rviz_app import rviz_environment, rviz_text


def _fields(*items):
    return [Field(name, offset, datatype) for name, offset, datatype in items]


class Decode(unittest.TestCase):
    def test_rgb_ignores_row_padding(self):
        width, height, step = 2, 1, 8
        raw = bytes([10, 20, 30, 40, 50, 60, 7, 8])
        image = image_bgr(raw, height, width, step, "rgb8")
        self.assertEqual(image.shape, (1, 2, 3))
        self.assertEqual(image[0, 0].tolist(), [30, 20, 10])
        self.assertEqual(image[0, 1].tolist(), [60, 50, 40])

    def test_depth_units(self):
        raw = np.array([[1000, 0]], np.dtype("<u2")).tobytes()
        meters = depth_meters(raw, 1, 2, 4, "16UC1", False, 0.0)
        self.assertAlmostEqual(float(meters[0, 0]), 1.0)
        self.assertEqual(float(meters[0, 1]), 0.0)
        raw = np.array([[2.0]], np.dtype(">f4")).tobytes()
        scaled = depth_meters(raw, 1, 1, 4, "32FC1", True, 0.5)
        self.assertAlmostEqual(float(scaled[0, 0]), 1.0, places=5)

    def test_scan_drops_invalid_ranges(self):
        points = scan_xy([2.0, 4.0, float("inf")], 0.0, np.pi / 2, 0.1, 30.0)
        self.assertEqual(points.shape, (2, 2))
        self.assertAlmostEqual(float(points[0, 0]), 2.0, places=5)
        self.assertAlmostEqual(float(points[0, 1]), 0.0, places=5)
        self.assertAlmostEqual(float(points[1, 0]), 0.0, places=4)
        self.assertAlmostEqual(float(points[1, 1]), 4.0, places=4)

    def test_cloud_reads_named_fields_and_padding(self):
        point = struct.pack("<4f", 1.5, -0.5, 0.2, 12.0)
        raw = point + bytes(8) + struct.pack("<4f", 3.0, 0.25, 0.0, 4.0) + bytes(8)
        cloud = cloud_xy(raw, 1, 2, 16, 24, _fields(("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("snr", 12, 7)), False, 10)
        self.assertEqual(cloud.value_name, "snr")
        self.assertAlmostEqual(float(cloud.xy[0, 0]), 1.5, places=5)
        self.assertAlmostEqual(float(cloud.xy[0, 1]), -0.5, places=5)
        self.assertAlmostEqual(float(cloud.xy[1, 0]), 3.0, places=5)
        self.assertAlmostEqual(float(cloud.values[0]), 12.0, places=5)

    def test_cloud_big_endian_and_range_azimuth(self):
        raw = struct.pack(">2f", 2.0, np.pi / 2)
        cloud = cloud_xy(raw, 1, 1, 8, 8, _fields(("range", 0, 7), ("azimuth", 4, 7)), True, 10)
        self.assertAlmostEqual(float(cloud.xy[0, 0]), 0.0, places=5)
        self.assertAlmostEqual(float(cloud.xy[0, 1]), 2.0, places=5)

    def test_empty_cloud_keeps_its_layout_check(self):
        cloud = cloud_xy(b"", 0, 0, 16, 16, _fields(("x", 0, 7), ("y", 4, 7)), False, 10)
        self.assertEqual(cloud.xy.shape, (0, 2))

    def test_cloud_rejects_unknown_layout(self):
        with self.assertRaises(ValueError):
            cloud_xy(struct.pack("<f", 1.0), 1, 1, 4, 4, _fields(("z", 0, 7)), False, 10)

    def test_parameters_require_a_topic(self):
        with self.assertRaises(ValueError):
            selection("", "", [""], [""], [""], [""])
        cameras, scans, clouds = selection(
            " /camera/image ", "", ["/scan", "", "/scan"], ["/lidar/points"])
        self.assertEqual(cameras, [("/camera/image", "")])
        self.assertEqual(scans, ["/scan"])
        self.assertEqual(clouds, ["/lidar/points"])

    def test_blank_sensor_slots_are_not_subscribed(self):
        cameras, scans, clouds = selection(
            "", "",
            ["/lidar/top/scan", ""],
            ["/radar/front", "", "/radar/front"],
            ["/cam/front/image", ""],
            ["/cam/front/depth", ""])
        self.assertEqual(cameras, [("/cam/front/image", "/cam/front/depth")])
        self.assertEqual(scans, ["/lidar/top/scan"])
        self.assertEqual(clouds, ["/radar/front"])


class RvizConfig(unittest.TestCase):
    def test_topics_come_from_the_config_and_blank_slots_are_omitted(self):
        text = rviz_text({
            "image_topics": ["/cam/image", ""],
            "depth_topics": ["/cam/depth", ""],
            "scan_topics": ["/scan", ""],
            "cloud_topics": ["/points"],
            "fixed_frame": "map",
            "reliability": "best_effort",
        })
        self.assertIn('Fixed Frame: "map"', text)
        self.assertIn('Target Frame: <Fixed Frame>', text)
        for topic in ("/cam/image", "/cam/depth", "/scan", "/points"):
            self.assertIn(topic, text)
        self.assertNotIn('Value: ""', text)
        self.assertNotIn("base_link:", text)

    def test_extra_display_follows_the_sensors(self):
        extra = """    - Class: rviz_default_plugins/Map
      Name: LocalMap
      Topic:
        Value: "/local_map"
      Value: true
"""
        text = rviz_text({
            "image_topics": [""],
            "depth_topics": [""],
            "scan_topics": ["/scan"],
            "cloud_topics": ["/points"],
            "fixed_frame": "map",
        }, extra)
        self.assertLess(text.index('Value: "/points"'), text.index("Name: LocalMap"))
        self.assertLess(text.index("Name: LocalMap"), text.index('Fixed Frame: "map"'))
        self.assertIn('Value: "/local_map"', text)

    def test_rviz_drops_opencv_qt_plugins(self):
        env = rviz_environment({
            "QT_QPA_PLATFORM_PLUGIN_PATH": "/home/ps/.local/lib/python3.10/site-packages/cv2/qt/plugins",
            "QT_PLUGIN_PATH": "/opt/ros/humble/lib/qt/plugins" + os.pathsep + "/tmp/cv2/qt/plugins",
            "ROS_DOMAIN_ID": "42",
        })
        self.assertNotIn("QT_QPA_PLATFORM_PLUGIN_PATH", env)
        self.assertEqual(env["QT_PLUGIN_PATH"], "/opt/ros/humble/lib/qt/plugins")
        self.assertEqual(env["ROS_DOMAIN_ID"], "42")


class Canvas(unittest.TestCase):
    def test_forward_is_up_and_left_is_left(self):
        ahead = draw_bev(np.array([[5.0, 0.0]], np.float32), None, "ahead", 10.0, 120)
        rows, cols = np.where(np.all(ahead == POINT, axis=2))
        self.assertLess(rows.mean(), 60)
        self.assertAlmostEqual(cols.mean(), 60, delta=2)
        left = draw_bev(np.array([[0.0, 5.0]], np.float32), None, "left", 10.0, 120)
        rows, cols = np.where(np.all(left == POINT, axis=2))
        self.assertLess(cols.mean(), 60)
        stale = draw_bev(np.zeros((0, 2), np.float32), None, "empty", 10.0, 80, stale=True)
        self.assertEqual(tuple(stale[0, 0]), STALE)

    def test_compose_places_ranges_to_the_right(self):
        image = np.zeros((20, 30, 3), np.uint8)
        image[:, :] = (0, 0, 255)
        view = draw_bev(np.array([[1.0, 0.0]], np.float32), np.array([1.0], np.float32), "lidar", 10.0, 80)
        frame = compose(image, [view], 90, 60, 80)
        self.assertEqual(frame.shape, (80, 170, 3))
        self.assertGreater(int(frame[30, 45, 2]), 200)


class Boundary(unittest.TestCase):
    def test_package_does_not_reference_the_simulator(self):
        banned = ("qinglan", "gazebo", "isaac", "fleet.", "px4")
        for path in (ROOT / "demo" / "src" / "sensor_view" / "sensor_view").glob("*.py"):
            text = path.read_text(encoding="utf8").lower()
            for word in banned:
                self.assertNotIn(word, text, path.name)


class RosSubscription(unittest.TestCase):
    def test_standard_messages_reach_the_frame(self):
        try:
            import rclpy
            from rclpy.parameter import Parameter
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image, LaserScan
            from sensor_view.node import SensorView
        except ImportError as exc:
            self.skipTest(str(exc))
        import os
        import time
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        log_dir = ROOT / "output" / "sensor_view_log"
        log_dir.mkdir(parents=True, exist_ok=True)
        os.environ["ROS_LOG_DIR"] = str(log_dir)
        rclpy.init(args=[])
        pub = view = None
        try:
            pub = rclpy.create_node("sensor_view_test_pub")
            view = SensorView(parameter_overrides=[
                Parameter("image_topic", Parameter.Type.STRING, "/sensor_view_test/image"),
                Parameter("image_topics", Parameter.Type.STRING_ARRAY, [""]),
                Parameter("depth_topics", Parameter.Type.STRING_ARRAY, [""]),
                Parameter("scan_topics", Parameter.Type.STRING_ARRAY, ["/sensor_view_test/scan"]),
                Parameter("cloud_topics", Parameter.Type.STRING_ARRAY, [""]),
            ])
            self.assertEqual(view.failed, "")
            images = pub.create_publisher(Image, "/sensor_view_test/image", qos_profile_sensor_data)
            scans = pub.create_publisher(LaserScan, "/sensor_view_test/scan", qos_profile_sensor_data)
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(pub)
            executor.add_node(view)
            image = Image()
            image.header.frame_id = "camera_optical"
            image.height, image.width, image.step = 4, 4, 12
            image.encoding = "rgb8"
            image.data = bytes([255, 0, 0]) * 16
            scan = LaserScan()
            scan.header.frame_id = "laser"
            scan.angle_min = 0.0
            scan.angle_increment = 0.0
            scan.range_min, scan.range_max = 0.05, 30.0
            scan.ranges = [5.0]
            deadline = time.monotonic() + 3.0
            received = False
            while time.monotonic() < deadline:
                images.publish(image)
                scans.publish(scan)
                executor.spin_once(timeout_sec=0.05)
                picture = view.color_slot.read()
                ranges = view.ranges[0].read()
                if picture["image"] is not None and ranges["points"] is not None:
                    received = True
                    self.assertEqual(picture["frame_id"], "camera_optical")
                    self.assertAlmostEqual(float(ranges["points"][0, 0]), 5.0, places=4)
                    frame = view.render()
                    break
            self.assertTrue(received, "未收到测试图像或激光")
            self.assertEqual(frame.shape, (540, 1320, 3))
            self.assertGreater(int(frame[270, 480, 2]), 200)
            self.assertLess(int(frame[270, 480, 0]), 40)
        finally:
            if view is not None:
                view.destroy_node()
            if pub is not None:
                pub.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()

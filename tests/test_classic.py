"""在没有 ROS 的环境检查 Classic 装配、ROS 1 启动参数和坐标处理。"""
import ast
from contextlib import redirect_stdout, redirect_stderr
import io
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace as NS
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

import run
from fleet.scan_merge import ExactPair
from qinglan_frames.geometry import from_spawn, rotate
from ros1 import classic, frames


ROOT = Path(__file__).resolve().parents[1]


def fake_pose():
    return NS(header=NS(), pose=NS(position=NS(), orientation=NS()))


def fake_tf():
    return NS(header=NS(), transform=NS(translation=NS(), rotation=NS()))


class Classic(unittest.TestCase):
    def generate(self, *options):
        tmp = tempfile.TemporaryDirectory(prefix="ql test ")
        self.addCleanup(tmp.cleanup)
        out = Path(tmp.name)
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()) as error:
            code = run.main([*options, "--ros1", "--generate-only", str(out)])
        self.assertEqual(code, 0, error.getvalue())
        world = ET.parse(str(out/"sim.world")).getroot()
        launch = ET.parse(str(out/"classic.launch")).getroot()
        self.assertEqual(world.get("version"), "1.7")
        self.assertEqual(world.find("world/physics").get("type"), "ode")
        self.assertIsNone(world.find("world/gui/plugin"))
        self.assertFalse(any(p.get("filename", "").startswith("gz-sim-") for p in world.iter("plugin")))
        self.assertFalse(any(p.get("type") in ("gpu_lidar", "rgbd_camera") for p in world.iter("sensor")))
        self.assertFalse((out/"bridge.yaml").exists())
        self.assertEqual(launch.find("param[@name='/use_sim_time']").get("value"), "true")
        self.assertEqual(launch.find("param[@name='/qinglan/classic_kind']").get("value"), options[0])
        self.assertIn("gazebo_ros", launch.find("include").get("file"))
        self.assertNotIn("ros_gz_bridge", (out/"classic.launch").read_text(encoding="utf8"))
        return out, world, launch, json.loads((out/"coordinates.json").read_text(encoding="utf8"))

    def test_ground_and_map(self):
        for kind in ("rover", "car"):
            out, world, launch, data = self.generate(kind, "--world", "lab", "--spawn-map",
                                                     "-280", "78", "0.015", "90", "--rviz")
            self.assertEqual(data["agents"][kind]["local"], [20, 78, .015, 90])
            self.assertEqual(world.findtext(".//plugin[@filename='libqinglan_drive.so']/kind"), kind)
            self.assertIsNotNone(launch.find("node[@name='qinglan_ground']"))
            self.assertIsNotNone(launch.find("node[@pkg='rviz']"))
            self.assertTrue((out/"devices.json").exists())
            self.assertNotIn("rviz_default_plugins", (out/"sensors.rviz").read_text(encoding="utf8"))
            self.assertIn("/" + kind + "/map_pose", (out/"sensors.rviz").read_text(encoding="utf8"))
        _, world, _, data = self.generate("map", "--world", "cave", "--headless")
        self.assertEqual(data["agents"], {})
        self.assertTrue(list(world.iter("uri")))
        for uri in world.iter("uri"):
            self.assertTrue(uri.text.startswith("file://"))
            self.assertTrue(Path(uri.text[7:]).is_file())

    def test_custom_config_and_paths(self):
        with patch.dict(os.environ, CMAKE_PREFIX_PATH="my_catkin", GAZEBO_PLUGIN_PATH="extra"):
            out, world, launch, data = self.generate("rover", "--config", str(ROOT/"config/multi.toml"),
                                                      "--site", "cave_spine", "--no-map-tf")
        self.assertFalse(data["broadcast_tf"])
        self.assertEqual(data["agents"]["rover"]["map"][:2], [1500, 18])
        self.assertTrue(any(p.findtext("scanTopic") == "/rover/lidar/left/scan" for p in world.iter("plugin")))
        path = launch.find("env[@name='GAZEBO_PLUGIN_PATH']").get("value").split(os.pathsep)
        self.assertIn(str(Path("my_catkin")/"lib"), path)
        self.assertIn("extra", path)
        self.assertIn("/rover/lidar/left/scan", (out/"sensors.rviz").read_text(encoding="utf8"))

    def test_aircraft_without_px4(self):
        for kind in ("quad", "plane"):
            _, world, launch, data = self.generate(kind, "--no-px4")
            self.assertIsNone(launch.find("node[@name='qinglan_px4']"))
            self.assertIsNotNone(world.find(".//plugin[@filename='libgazebo_ros_camera.so']"))
            self.assertIsNone(world.find(".//plugin[@filename='libgazebo_mavlink_interface.so']"))
            payload = data["payload_frames"]
            camera = next(x for x in payload if x.get("optical"))
            direction = rotate(frames.sensor_pose(camera)[3:], (0., 0., 1.))
            expected = (0.,0.,-1.) if kind=="quad" else (1.,0.,0.)
            for v, target in zip(direction, expected):
                self.assertAlmostEqual(v, target)
            if kind == "plane":
                pitch = next(row for row in payload if row.get("joint") == "gimbal_pitch")
                rot = frames.joint_pose(pitch, {"gimbal_pitch": math.pi / 2})[3:]
                self.assertAlmostEqual(rotate(rot, direction)[2], -1.)

    def test_static_dock(self):
        _, world, launch, data = self.generate("dock", "--start", "check", "--qr")
        self.assertTrue(data["fixed"])
        self.assertEqual(set(data["agents"]), {"quad", "car"})
        self.assertEqual({p.get("name") for p in launch.findall("node")},
                         {"qinglan_frames", "qinglan_pad_reader"})
        self.assertIsNone(world.find(".//plugin[@filename='libqinglan_drive.so']"))
        self.assertEqual(len(list(world.iter("sensor"))), 3)

    def test_incompatible_switches(self):
        for opts in (["car", "--ros1", "--ros"], ["rover", "--ros1", "--no-px4"],
                     ["car", "--ros1", "--gazebo-only"], ["plane", "--no-px4"],
                     ["rover", "--ros1", "--rviz", "--headless"]):
            with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                run.main(opts)

    def test_frames_stamp_pair_and_reset(self):
        node = frames.Frames.__new__(frames.Frames)
        node.origin, node.align = (-300., 0., 0.), True
        node.Pose, node.Transform = fake_pose, fake_tf
        node.tf, node.poses = Mock(), {"rover": Mock()}
        node.lock, node.pair = threading.Lock(), ExactPair()
        pose = from_spawn([20,78,.015,90])
        odom = from_spawn([0,0,0,0])
        for ns in (42, 2):
            stamp = NS(to_nsec=lambda:ns)
            node.publish("rover", stamp, pose)
            node.match(1, stamp, odom)
            node.match(0, stamp, pose)
        self.assertEqual(node.tf.sendTransform.call_count, 2)
        tr = node.tf.sendTransform.call_args[0][0]
        self.assertEqual((tr.header.frame_id,tr.child_frame_id), ("map","odom"))
        self.assertEqual(tr.transform.translation.x, -280.)
        self.assertAlmostEqual(tr.transform.rotation.z, math.sqrt(.5))
        self.assertEqual(node.poses["rover"].publish.call_args[0][0].pose.position.y, 78.)

    def test_classic_package(self):
        self.assertEqual(ET.parse(str(ROOT/"ros1/package.xml")).findtext("name"), "qinglan_classic")
        cmake = (ROOT/"ros1/CMakeLists.txt").read_text(encoding="utf8")
        for file in ("drive.cpp", "ray_sensor.cpp"):
            self.assertIn(file, cmake)
            self.assertTrue((ROOT/"ros1/src"/file).is_file())
        for script in [*sorted((ROOT/"ros1").glob("*.py")), ROOT/"ros1/scripts/qinglan_node"]:
            tree = ast.parse(script.read_text(encoding="utf8"), feature_version=8)
            for n in ast.walk(tree):
                if isinstance(n, ast.Import):
                    self.assertNotIn("rclpy", [a.name for a in n.names])
                if isinstance(n, ast.ImportFrom):
                    self.assertNotIn((n.module or "").split(".")[0], ("rclpy","ament_index_python"))


if __name__ == "__main__":
    unittest.main()

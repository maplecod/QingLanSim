"""接口清单必须与现有节点、生成物和自定义车载配置一致。"""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import unittest

from qinglan_io.channels import Channel
from qinglan_io.compat import manifest
from tools.ros_interfaces import main, ports_for


ROOT = Path(__file__).resolve().parents[1]


class InterfaceTests(unittest.TestCase):
    def test_default_read_only(self):
        for kind in ("rover", "car", "quad", "plane"):
            rows = manifest(ports_for(kind))
            self.assertTrue(all(r["direction"] == "ROS2_TO_ROS1" for r in rows))
            expected = {"/clock", "/tf", f"/{kind}/map_pose"}
            if kind in ("rover", "car"):
                expected.update({"/tf_static", f"/{kind}/odom"})
            else:
                expected.add(f"/{kind}/sim_local_odom")
                odom = next(r for r in rows if r["group"] == "odom")
                self.assertEqual(odom["frame_id"], f"ql_{kind}/sim_odom")
                self.assertEqual(odom["ros2_type"], "nav_msgs/msg/Odometry")
            if kind == "plane":
                expected.add("/plane/gimbal/joint_states")
            self.assertEqual(expected, {r["topic"] for r in rows})
            self.assertEqual(len(rows), len(expected))
            pose = next(r for r in rows if r["group"] == "pose")
            self.assertEqual((pose["frame_id"], pose["ros1_type"], pose["ros2_type"]),
                             ("map", "geometry_msgs/PoseStamped", "geometry_msgs/msg/PoseStamped"))

    def test_vehicle_sensor_sources(self):
        for kind, base in (("rover", "ros2/example"), ("car", "config")):
            data = json.loads((ROOT / base / "devices.json").read_text("utf8"))
            expected = {r["topic"]: r["msg"] for r in data["outputs"] if not r["topic"].endswith("/raw")}
            rows = manifest(ports_for(kind), sensors=True, control=True)
            observed = {r["topic"]: r["ros2_type"] for r in rows if r["group"] in {"clock","sensor","odom"}}
            self.assertEqual(observed, expected)
            self.assertEqual([r["topic"] for r in rows if r["direction"] == "ROS1_TO_ROS2"],
                             [f"/{kind}/cmd_vel"])
            self.assertFalse(any(r["group"] in {"raw", "actuator"} for r in rows))
            self.assertIn(f"/{kind}/radar/front/detections", observed)
            self.assertIn(f"/{kind}/camera/front/points", observed)

    def test_multi_sensor_config(self):
        ports = ports_for("rover", ROOT / "config/multi.toml")
        topic = "/rover/lidar/left/scan"
        rows = manifest(ports, only=[topic])
        self.assertEqual([r["topic"] for r in rows if r["group"] == "sensor"], [topic])
        with self.assertRaises(ValueError):
            manifest(ports, only=["/rover/lidar/top/scan"])

    def test_flight_does_not_create_a_second_controller(self):
        quad = ports_for("quad", pad=True)
        with self.assertRaises(ValueError):
            manifest(quad, control=True)
        rows = manifest(quad, sensors=True)
        self.assertEqual(sum(r["group"] == "pad" for r in rows), 7)
        self.assertTrue({"/quad/lidar/up/points", "/quad/lidar/down/points", "/quad/landing/pose_valid"}
                        <= {r["topic"] for r in rows})
        plane = manifest(ports_for("plane"), sensors=True, control=True)
        self.assertEqual({r["topic"] for r in plane if r["direction"] == "ROS1_TO_ROS2"},
                         {"/plane/gimbal/yaw_cmd", "/plane/gimbal/pitch_cmd"})
        self.assertFalse(any("/fmu/" in r["topic"] or "cmd_vel" in r["topic"] for r in plane + rows))

    def test_reject_internal_duplicate_and_unknown(self):
        for kind, topic in (("car", "/car/actuator/steer_left"), ("rover", "/rover/drive"),
                            ("car", "/car/radar/front/raw"), ("quad", "/quad/unknown")):
            with self.assertRaises(ValueError):
                manifest(ports_for(kind), only=[topic])
        with self.assertRaises(ValueError):
            manifest(ports_for("rover") + [Channel("/clock", "std_msgs/String", "sensor")])
        with self.assertRaises(ValueError):
            ports_for("plane", pad=True)
        with self.assertRaises(ValueError):
            ports_for("quad", config=ROOT / "config/car.toml")

    def test_cli_json(self):
        out = io.StringIO()
        with redirect_stdout(out):
            main(["car", "--topic", "/car/lidar/top/scan", "--control", "--json"])
        result = {row["topic"]: row for row in json.loads(out.getvalue())}
        self.assertEqual(len(result), 7)
        self.assertEqual(result["/car/cmd_vel"]["ros1_type"], "geometry_msgs/Twist")
        self.assertEqual(result["/car/lidar/top/scan"]["frame_id"], "lidar_top")

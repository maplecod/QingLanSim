"""仅模拟命令行输出，验证 Harmonic 的只读检查路径与实际话题契约。"""
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fleet.articulation import joint_table
from fleet.profiles import LEGS, NEW
from tools import verify_native as verify


IMU = """orientation:
  x: 0.0
  y: 0.0
  z: 0.0
  w: 1.0
angular_velocity:
  x: 0.0
  y: 0.0
  z: 0.0
linear_acceleration:
  x: 0.0
  y: 0.0
  z: 9.81
"""


def joint_echo(kind):
    names = [f"ql_{kind}::" + j["name"] for j in reversed(joint_table(kind))]
    return ("name:\n" + "".join(f"- {n}\n" for n in names)
            + "position:\n" + "- 0.0\n" * len(names) + "velocity: []\neffort: []\n---\n")


class VerifyNative(unittest.TestCase):
    def test_static_includes_demos_and_standalone_models(self):
        with patch.object(Path, "is_file", return_value=True), redirect_stdout(io.StringIO()), \
                patch.object(verify, "run", return_value=("Valid.\n", "")) as run:
            self.assertEqual(verify.static_checks(2), 0)
        checked = {Path(c.args[0][-1]) for c in run.call_args_list}
        for kind in NEW:
            self.assertIn(verify.ROOT / "worlds" / f"demo_{kind}.sdf", checked)
            self.assertIn(verify.ROOT / "models" / f"ql_{kind}" / "model.sdf", checked)

    def test_live_and_payload_use_read_only_topics(self):
        def execute(args, timeout):
            if args[0] == "gz":
                self.assertEqual(args[:3], ["gz", "topic", "-t"])
                if args[3].endswith("/clock"):
                    return "sim { sec: 1 }\nsim { sec: 2 }", ""
                self.assertTrue(args[3].endswith("/pose/info"))
                return f'name: "ql_{kind}"', ""
            self.assertEqual(args[:3], ["ros2", "topic", "echo"])
            topic, message = args[3:5]
            self.assertTrue(topic.startswith(f"/{kind}/"))
            topics.add(topic)
            if message.endswith("JointState"):
                self.assertNotIn("--no-arr", args)
                return joint_echo(kind), ""
            if message.endswith("Imu"):
                return IMU, ""
            if message.endswith("Float64"):
                return "data: 0.0", ""
            if message.endswith("Odometry"):
                return "header:\npose:\ntwist:\n", ""
            if topic.endswith("/detections"):
                return "height: 1\nwidth: 0\npoint_step: 32\nrow_step: 0\n", ""
            return "height: 32\nwidth: 720\n", ""

        for kind in NEW:
            topics = set()
            with self.subTest(kind=kind), patch.object(verify, "run", execute), redirect_stdout(io.StringIO()):
                self.assertEqual(verify.live_checks(kind, "starter", 2), 0)
                self.assertIn(f"/{kind}/odom", topics)
                self.assertIn(f"/{kind}/imu", topics)
                n = len(joint_table(kind)) if kind in LEGS else 4
                self.assertEqual(sum("/actuator/" in t for t in topics), n)
                topics.clear()
                self.assertEqual(verify.payload_checks(kind, 2), 0)
                self.assertIn(f"/{kind}/imu", topics)
                self.assertIn(f"/{kind}/lidar/top/points", topics)
                self.assertFalse(any(t.endswith("/scan") for t in topics))
                self.assertIn(f"/{kind}/camera/front/depth_image", topics)
                self.assertEqual(f"/{kind}/joint_states" in topics, kind in LEGS)

    def test_custom_one_line_lidar(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "custom.toml"
            cfg.write_text('platform="humanoid"\n[[sensors]]\nkind="lidar"\nname="aux"\n'
                           'topic="/custom/aux"\nxyz=[0,0,1]\n', encoding="utf8")
            with patch.object(verify, "check_payload", return_value="ok") as check, redirect_stdout(io.StringIO()):
                self.assertEqual(verify.payload_checks("humanoid", 2, cfg), 0)
            topics = {call.args[0] for call in check.call_args_list}
            self.assertEqual(topics, {"/humanoid/imu", "/humanoid/joint_states",
                                      "/custom/aux/scan", "/custom/aux/points"})

    def test_joint_and_imu_validation(self):
        gimbal = "name: [gimbal_pitch, gimbal_yaw]\nposition: [0.,0.]"
        self.assertIn("云台", verify.check_joints("/plane/gimbal/joint_states", gimbal))
        text = joint_echo("quadruped")
        for bad in (gimbal, text.replace("- 0.0", "- nan", 1), text.replace("- 0.0\n", "", 1)):
            with self.assertRaises(RuntimeError):
                verify.check_joints("/quadruped/joint_states", bad)
        for bad in (IMU.replace("w: 1.0", "w: 0.0"), IMU.replace("9.81", "inf")):
            with self.assertRaises(RuntimeError):
                verify.check_imu(bad)

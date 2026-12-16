"""离线验证 Harmonic 生命周期的命令、失败路径和各车型实际装配的执行器话题。"""
import math
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

from fleet.assemble import NAME, build_world
from qinglan_frames.harmonic import World


def response(out="data: true\n", error="", code=0):
    return subprocess.CompletedProcess([], code, out, error)


def stats(start="", end=""):
    return response(f"sim_time {{ {start} }}\nreal_time {{ sec: 78 }}\n"
                    f"sim_time {{ {end} }}\nreal_time {{ sec: 79 }}\n")


class TestHarmonicTransport(unittest.TestCase):
    def setUp(self):
        self.env = {"GZ_PARTITION": "qinglan_test"}
        self.world = World("bench", self.env, timeout=2.5)
        process = patch("qinglan_frames.harmonic.subprocess.run")
        self.proc = process.start()
        self.addCleanup(process.stop)

    def test_world_state(self):
        self.proc.side_effect = [
            response(), stats("sec: 1", "sec: 1 nsec: 1"), stats("sec: 2", "sec: 2"),
            response(), stats("sec: 2", "sec: 2"), stats(),
            response(), stats("", "nsec: 1"),
        ]
        with patch("qinglan_frames.harmonic.time.sleep"):
            self.world.pause()
            self.world.reset()
            self.world.resume()
        service = []
        for call in self.proc.call_args_list:
            self.assertFalse(call.kwargs.get("shell", False))
            self.assertEqual(call.kwargs["env"], self.env)
            self.assertGreater(call.kwargs["timeout"], 0)
            argv = call.args[0]
            if argv[1] == "topic":
                self.assertEqual(argv, ["gz", "topic", "-t", "/world/bench/stats", "-e", "-n", "2"])
            else:
                self.assertEqual(argv[:-1], [
                    "gz", "service", "-s", "/world/bench/control", "--reqtype", "gz.msgs.WorldControl",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "2500", "--req"])
                service.append(argv[-1])
        self.assertEqual(service, ["pause: true", "pause: true reset { all: true }", "pause: false"])

    def test_pose(self):
        self.proc.return_value = response()
        self.world.set_pose("ql_car", (20, -38.25, .015, 0., 0., 1., 0.))
        args = self.proc.call_args.args[0]
        self.assertEqual(args[3:8], ["/world/bench/set_pose", "--reqtype", "gz.msgs.Pose",
                                     "--reptype", "gz.msgs.Boolean"])
        self.assertEqual(args[-1], 'name: "ql_car" position { x: 20.0 y: -38.25 z: 0.015 } '
                                   'orientation { x: 0.0 y: 0.0 z: 1.0 w: 0.0 }')

    def test_flag_and_clock_must_agree(self):
        inconsistent = stats("sec: 5", "sec: 5")
        inconsistent.stdout += "paused: false\n"
        paused = stats("sec: 6", "sec: 6")
        paused.stdout += "paused: true\n"
        self.proc.side_effect = [response(), inconsistent, paused]
        with patch("qinglan_frames.harmonic.time.sleep"):
            self.world.pause()
        self.assertEqual(self.proc.call_count, 3)

    def test_bad_inputs_never_reach_gazebo(self):
        for name in ("../test", "a/b", 'name"\n', "", ".."):
            with self.assertRaises(ValueError):
                World(name, self.env)
            with self.assertRaises(ValueError):
                self.world.set_pose(name, [1., 2., 3., 0., 0., 0., 1.])
        for bad in (0, -1, math.inf, math.nan, True):
            with self.assertRaises(ValueError):
                World("bench", self.env, timeout=bad)
        for bad in ([0.] * 7, [1., 1.], [math.inf] + [0.] * 5 + [1.]):
            with self.assertRaises(ValueError):
                self.world.set_pose("ql_car", bad)
        self.proc.assert_not_called()

    def test_rejected_or_unavailable(self):
        for bad in (response(""), response("data: false"), response("not data: true"),
                    response("data: true", "service unavailable", 1), response("", "timeout")):
            self.proc.return_value = bad
            with self.assertRaisesRegex(RuntimeError, "/world/bench/control"):
                self.world.resume()
        for exc in (subprocess.TimeoutExpired("gz", 2.5), FileNotFoundError("gz")):
            self.proc.side_effect = exc
            with self.assertRaises(RuntimeError):
                self.world.pause()

    def test_missing_or_wrong_clock_cannot_confirm_reset(self):
        for bad in (response("real_time {sec: 5}"), stats("sec: bad"), stats("nsec: 1000000000")):
            self.proc.side_effect = [response(), bad]
            with self.assertRaises(RuntimeError):
                self.world.reset()
        self.proc.side_effect = [response(), stats("sec: 6", "sec: 6")]
        with patch("qinglan_frames.harmonic.time.monotonic", side_effect=[0., .1, 3.]), \
             patch("qinglan_frames.harmonic.time.sleep"), \
             self.assertRaisesRegex(RuntimeError, "未确认"):
            self.world.reset()

    def test_brake_matches_installed_plugins(self):
        self.proc.return_value = response("")
        for kind in ("rover", "car", "sedan", "offroad", "dock"):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                file, _, _ = build_world(kind, Path(tmp))
                model_name = NAME["car" if kind == "dock" else kind]
                model = ET.parse(file).find(f"world/model[@name='{model_name}']")
                topics = {p.findtext("topic") for p in model.findall("plugin")
                          if p.get("name").split("::")[-1] in
                          ("DiffDrive", "JointController", "JointPositionController")}
                self.assertEqual(len(topics), 1 if kind == "rover" else 4)
                self.proc.reset_mock()
                self.world.brake(kind)
                commands = [item.args[0] for item in self.proc.call_args_list]
                self.assertEqual({cmd[3] for cmd in commands}, topics)
                for cmd in commands:
                    self.assertEqual(cmd[:3], ["gz", "topic", "-t"])
                    expected = ["gz.msgs.Twist", "-p", "linear { x: 0 } angular { z: 0 }"] \
                        if kind == "rover" else ["gz.msgs.Double", "-p", "data: 0"]
                    self.assertEqual(cmd[5:], expected)

    def test_brake_tries_remaining_wheels_after_failure(self):
        for kind in ("humanoid", "quadruped", "quad", "plane"):
            self.world.brake(kind)
        self.proc.assert_not_called()
        self.proc.side_effect = [response("", "error", 1), response(), response(), response()]
        with self.assertRaisesRegex(RuntimeError, "/car/actuator/steer_left"):
            self.world.brake("car")
        self.assertEqual(self.proc.call_count, 4)
        self.proc.side_effect = [response("", "[Err] publish failed")]
        with self.assertRaisesRegex(RuntimeError, "publish failed"):
            self.world.brake("rover")

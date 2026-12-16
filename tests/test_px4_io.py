"""共用接口离线测试。既不加载 ROS，也不连接飞控。"""
from collections import Counter
from contextlib import redirect_stdout, redirect_stderr
import io
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import run
from qinglan_io.px4 import CORE, algorithm_args, bindings
from tools import px4_io
from tools.px4_state import ground_speed

CFG = px4_io.CONFIG
CUSTOM = "/fcu_comm/state/simple_vehicle"


class InterfaceTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.config = Path(tmp.name) / "io.json"
        self.data = json.loads(CFG.read_text(encoding="utf8"))

    def save(self):
        self.config.write_text(json.dumps(self.data), encoding="utf8")
        return self.config

    def test_shared_interface(self):
        for kind, count in [("quad", 4), ("plane", 3)]:
            self.assertEqual(bindings(CFG, "sim", kind), bindings(CFG, "real", kind))
            clock, rows = bindings(CFG, "sim", kind, payload=True)
            self.assertFalse(clock)
            self.assertEqual(sum(b.required for b in rows), len(CORE) + count)
            self.assertFalse(any(b.actual.endswith("map_pose") for b in rows))

    def test_remap_only_changes_driver_side(self):
        image = "/quad/landing/image"
        self.data["real"]["topics"][image] = "/camera/image_raw"
        self.data["real"]["namespace"] = "uav1"
        sim = bindings(self.save(), "sim", "quad")[1]
        clock, real = bindings(self.config, "real", "quad", versions={"VehicleStatus": 2})
        self.assertEqual([b.port for b in sim], [b.port for b in real])
        command = ["ros2", "run", "pkg", "algorithm"]
        args = algorithm_args(command, clock, real)
        self.assertEqual(args[:4], command)
        self.assertIn(image + ":=/camera/image_raw", args)
        self.assertIn(CORE[2] + ":=/uav1" + CORE[2] + "_v2", args)
        self.assertIn(CORE[2] + "_v2:=/uav1" + CORE[2] + "_v2", args)
        self.assertIn("/fmu/in/vehicle_command:=/uav1/fmu/in/vehicle_command", args)
        self.assertIn("use_sim_time:=false", args)

    def test_clock_and_errors(self):
        self.data["sim"]["use_sim_time"] = True
        clock, rows = bindings(self.save(), "sim", "quad")
        self.assertTrue(clock)
        self.assertIn("/clock", [b.actual for b in rows if b.required])
        self.data["real"]["use_sim_time"] = True
        with self.assertRaises(ValueError):
            bindings(self.save(), "real", "quad")
        with self.assertRaises(ValueError):
            bindings(CFG, "sim", "quad", require=["/plane/gimbal/image"])
        with self.assertRaises(ValueError):
            bindings(CFG, "sim", "quad", namespace="one bad")
        self.data["sim"]["topics"]["/quad/landing/image"] = "/quad/landing/camera_info"
        with self.assertRaises(ValueError):
            bindings(self.save(), "sim", "quad")
        with self.assertRaises(ValueError):
            algorithm_args(["ros2", "launch", "pkg", "x.py"], clock, rows)

    def test_endpoint_direction_duplicates_and_samples(self):
        cmd = "/fmu/in/vehicle_command"
        _, rows = bindings(CFG, "sim", "plane", require=[cmd])
        required = [b for b in rows if b.required]
        endpoints = {b.actual: [SimpleNamespace(topic_type=b.port.ros2_type)] for b in required}
        node = Mock()
        node.get_subscriptions_info_by_topic.side_effect = lambda name: endpoints[name] if name == cmd else []
        node.get_publishers_info_by_topic.side_effect = lambda name: endpoints[name] if name != cmd else []
        counts = Counter({k: 2 for k in CORE})
        self.assertFalse(px4_io.problems(node, required, counts))
        node.get_subscriptions_info_by_topic.assert_called_once_with(cmd)
        counts[CORE[0]] = 0
        endpoints[CORE[1]] *= 2
        endpoints[CORE[2]][0].topic_type = "std_msgs/msg/String"
        endpoints[cmd] = []
        self.assertEqual(len(px4_io.problems(node, required, counts)), 4)

    def test_external_state_without_native_dependencies(self):
        with patch.object(px4_io, "load_versions") as version, patch.object(px4_io, "check") as check, \
             patch.object(px4_io.os, "execvp") as launch, redirect_stdout(io.StringIO()):
            for mode in ("sim", "real"):
                self.assertEqual(px4_io.main([mode, "plane", "--state-topic", CUSTOM]), 0)
                routes = check.call_args.args[0]
                self.assertEqual([b.actual for b in routes if b.required], [CUSTOM])
                self.assertFalse(any(b.actual.startswith("/fmu") for b in routes))
            version.assert_not_called()
            launch.assert_not_called()

    def test_dry_run_and_check_before_exec(self):
        command = ["python3", "tools/px4_state.py"]
        with patch.object(px4_io, "load_versions", return_value={}), \
             patch.object(px4_io, "check") as check, patch.object(px4_io.os, "execvp") as launch, \
             redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            self.assertEqual(px4_io.main(["sim", "plane", "--dry-run", "--", *command]), 0)
            check.assert_not_called()
            check.side_effect = RuntimeError("timeout")
            self.assertEqual(px4_io.main(["real", "plane", "--", *command]), 1)
            launch.assert_not_called()
            check.side_effect = None
            for mode in ("sim", "real"):
                self.assertEqual(px4_io.main([mode, "plane", "--", *command]), 0)
                self.assertEqual(launch.call_args.args[1][:2], command)

    def test_speed_example(self):
        state = SimpleNamespace(v_xy_valid=True, vx=-3, vy=4)
        self.assertEqual(ground_speed(state), 5)
        state.v_xy_valid = False
        self.assertIsNone(ground_speed(state))
        state.v_xy_valid, state.vx = True, float("nan")
        self.assertIsNone(ground_speed(state))


class AgentTest(unittest.TestCase):
    def test_flags(self):
        with redirect_stderr(io.StringIO()):
            for args in (["car", "--dds"], ["plane", "--dds", "--ros1"],
                         ["quad", "--gazebo-only", "--dds"], ["dock", "--start", "check", "--dds"],
                         ["plane", "--mavros"], ["quad", "--ros1", "--no-px4", "--mavros"],
                         ["quad", "--ros1", "--fcu-url", "udp://"]):
                with self.subTest(args=args), self.assertRaises(SystemExit):
                    run.main(args)
        with patch("ros1.classic.launch", return_value=0) as launch:
            self.assertEqual(run.main(["plane", "--ros1", "--mavros"]), 0)
            self.assertTrue(launch.call_args.args[0].mavros)

    def test_agent_port_and_preflight(self):
        with patch("run.shutil.which", return_value=None), self.assertRaises(RuntimeError):
            run.dds_command({})
        with patch("run.shutil.which", return_value="MicroXRCEAgent"), patch("run.socket.socket") as socket:
            self.assertEqual(run.dds_command({})[-1], "8888")
            self.assertEqual(run.dds_command({"PX4_UXRCE_DDS_PORT": "9999"})[-1], "9999")
            with self.assertRaises(ValueError):
                run.dds_command({"PX4_UXRCE_DDS_PORT": "0"})
            socket.return_value.__enter__.return_value.bind.side_effect = OSError("busy")
            with self.assertRaises(RuntimeError):
                run.dds_command({})

    def test_agent_starts_before_px4_and_is_managed(self):
        proc = Mock()
        proc.poll.return_value = 0
        agent = ["MicroXRCEAgent", "udp4", "-p", "8888"]
        with patch("run.shutil.which", return_value="gz"), patch("run.check_px4", return_value="px4"), \
             patch("fleet.flight_limits.sitl_command", return_value=(["px4"], Path.cwd())) as sitl, \
             patch("run.wait_sensors"), patch("run.dds_command", return_value=agent), \
             patch("run.bridge_command", return_value=["parameter_bridge"]), \
             patch("run.subprocess.Popen", return_value=proc) as spawn, patch("run.stop") as stop, \
             patch("run.os", wraps=os) as platform, redirect_stdout(io.StringIO()):
            platform.name, platform.environ, platform.pathsep = "posix", os.environ, ":"
            with tempfile.TemporaryDirectory() as state_dir:
                self.assertEqual(run.main(["plane", "--ros", "--dds", "--state-dir", state_dir]), 0)
            self.assertEqual(sitl.call_args.args[:2], ("px4", "plane"))
            self.assertEqual(spawn.call_args_list[-2].args[0], agent)
            self.assertEqual(spawn.call_args_list[-1].args[0], ["px4"])
            self.assertIn(("MicroXRCEAgent", proc, True), stop.call_args.args[0])

"""不连接 ROS Master。用实际 Classic 装配、会话管理和可观测的仿真服务替身验证复位。"""
from contextlib import redirect_stdout
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

import run
from qinglan_frames.lifecycle import Session, Settings
from ros1 import GROUND, ground
from ros1.lifecycle import Classic, _local_master, _prepare, _require_free_server, _set_pose


def model_state():
    return NS(reference_frame="", pose=NS(position=NS(), orientation=NS()),
              twist=NS(linear=NS(x=0., y=0., z=0.), angular=NS(x=0., y=0., z=0.)))


def process():
    proc = Mock()
    proc.poll.return_value = None
    return proc


class Services:
    def __init__(self):
        self.calls = []
        self.body = model_state()
        self.origin = model_state()
        _set_pose(self.body.pose, [23., 19., .15, 0., 0., .6, .8])
        _set_pose(self.origin.pose, [20., 18., .15, 0., 0., .6, .8])
        self.body.twist.linear.y = .2
        self.angle = .25

    def __call__(self, service, *args, kind=None):
        self.calls.append((service, args, kind))
        if service == "get_model_state":
            return self.body
        if service == "get_joint_properties":
            return NS(position=[self.angle])
        if service == "get_origin":
            return NS(status_message="ready", pose=self.origin.pose)
        if service == "set_origin":
            self.origin = args[0]
        if service == "set_model_state":
            self.body = args[0]
        if service == "set_model_configuration":
            self.angle = args[3][0]
        if service == "reset_simulation":
            self.body, self.origin, self.angle = model_state(), model_state(), 0.

    @property
    def names(self):
        return [call[0] for call in self.calls]


def adapter(kind):
    a = Classic.__new__(Classic)
    a.kind, a.ground = kind, kind in GROUND
    a.models = {kind: "ql_" + kind}
    a.path = "/qinglan/session_test"
    a.joints = {"steer_left": (-.6, .6)}
    a.server = process() if a.ground else None
    a.devices = None
    a.paused = True
    a.ModelState = model_state
    a._call = Services()
    a._launch = Mock(side_effect=lambda name: process())
    a._ready = Mock()
    return a


class ClassicLifecycle(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.root = Path(root.name)
        self.members = [("car", (20., 78., .015, 90.))]

    def session(self, settings):
        args = NS(kind="car", lifecycle=settings, state_dir=self.root)
        return Session(args, "classic", "lab", self.members)

    def test_all_dynamic_entries(self):
        for kind in (*GROUND, "quad", "plane", "dock"):
            with self.subTest(kind=kind), redirect_stdout(io.StringIO()):
                folder = self.root / kind
                argv = [kind, "--ros1", "--power", "manual", "--generate-only", str(folder)]
                if kind not in GROUND:
                    argv.append("--no-px4")
                self.assertEqual(run.main(argv), 0)
                plan = json.loads((folder / "lifecycle.json").read_text(encoding="utf8"))
                self.assertEqual((plan["backend"], plan["mode"]), ("classic", "manual"))
                self.assertEqual(plan["can_restore"], kind in GROUND)
                models, joints = _prepare(folder, "/qinglan/session_test", kind in GROUND)
                self.assertEqual(set(models), set(plan["members"]))
                world = ET.parse(str(folder / "managed.world"))
                sentinels = world.findall("world/model/plugin/session_path")
                self.assertEqual([s.text for s in sentinels], ["/qinglan/session_test"] * len(models))
                self.assertNotIn("session_path", (folder / "sim.world").read_text(encoding="utf8"))
                server = ET.parse(str(folder / "server.launch"))
                self.assertIn("managed.world", server.find("include/arg[@name='world_name']").get("value"))
                if kind in GROUND:
                    self.assertTrue(joints)
                    self.assertEqual(server.find("include/arg[@name='paused']").get("value"), "true")
                    self.assertIsNone(server.find("node[@name='qinglan_ground']"))
                    devices = ET.parse(str(folder / "devices.launch"))
                    self.assertIsNotNone(devices.find("node[@name='qinglan_ground']"))
                    self.assertIsNotNone(devices.find("node[@name='qinglan_frames']"))
                else:
                    self.assertIsNotNone(server.find("node[@name='qinglan_frames']"))
                    self.assertFalse((folder / "devices.launch").exists())

    def test_manual_power_cycle_and_reset(self):
        a = adapter("car")
        with self.session(Settings(auto_power_on=False)) as session:
            session.start(a)
            self.assertFalse(session.running)
            self.assertEqual(a._call.names, ["pause_physics"])
            a._launch.assert_not_called()
            session.execute("on")
            self.assertTrue(session.running)
            self.assertEqual(a._call.names[-4:], ["set_origin", "power", "unpause_physics", "enable_drive"])
            self.assertEqual(a._call.calls[-1][1], (True,))
            session.execute("pause")
            self.assertEqual(a._call.calls[-2][1], (False,))
            self.assertTrue(a.paused)
            session.execute("zero-odom")
            self.assertEqual(a._call.names[-1], "set_origin")
            self.assertEqual(a._call.origin.reference_frame, "")
            self.assertEqual(a._call.body.pose.position.x, 23.)
            _set_pose(a._call.origin.pose, [23., 19., .15, 0., 0., .6, .8])
            session.execute("resume")
            devices = a.devices
            session.execute("off")
            self.assertTrue(a.paused)
            self.assertIsNone(a.devices)
            self.assertEqual(a._call.calls[-1], ("power", (False,), "car"))
            devices.send_signal.assert_called_once()
            a.server.send_signal.assert_not_called()
            self.assertTrue(session.snapshot_file.is_file())
            session.execute("reset")
            self.assertTrue(session.running)
            self.assertEqual(a._call.names[-5:],
                             ["reset_simulation", "set_origin", "power", "unpause_physics", "enable_drive"])
            self.assertEqual(a._call.angle, 0.)
            self.assertEqual(a._call.body.twist.linear.y, 0.)
            _set_pose(a._call.body.pose, [20., 78., .015, 0., 0., 0., 1.])
            _set_pose(a._call.origin.pose, [20., 78., .015, 0., 0., 0., 1.])

    def test_persisted_origin_motion_and_joints(self):
        a = adapter("car")
        with self.session(Settings(reset_odom_on_power=False)) as session:
            session.start(a)
            session.execute("save")
            self.assertNotIn("set_origin", a._call.names)
            self.assertFalse(a.paused)
            snapshot = session.snapshot_file.read_bytes()
            session.execute("off")
            self.assertTrue(session.snapshot_file.is_file())
            session.execute("on")
            self.assertNotIn("set_origin", a._call.names)
            self.assertGreater(len(snapshot), 0)
        b = adapter("car")
        with self.session(Settings(restore_last_state=True)) as session:
            session.start(b)
            self.assertEqual(b._call.body.pose.position.x, 23.)
            self.assertEqual(b._call.body.twist.linear.y, .2)
            self.assertEqual(b._call.angle, .25)
            self.assertEqual(b._call.origin.pose.position.x, 20.)
            self.assertEqual(b._call.origin.pose.orientation.z, .6)
            self.assertEqual(b._call.names.count("set_origin"), 1)
            self.assertLess(b._call.names.index("set_model_state"), b._call.names.index("unpause_physics"))
            self.assertFalse(b.paused)

    def test_invalid_snapshot_rejected_before_mutation(self):
        a = adapter("car")
        original = a.snapshot()
        for name, value in (("pose", [0.] * 7), ("origin", [True] * 7), ("velocity", [float("nan")] * 6),
                            ("model", "ql_sedan"), ("joints", {}), ("joints", {"steer_left": 1.})):
            data = copy.deepcopy(original)
            data[name] = value
            with self.assertRaises(ValueError):
                a.restore(data)
        self.assertNotIn("reset_simulation", a._call.names)

    def test_aircraft_cycle_does_not_restore_flight_state(self):
        a = adapter("plane")
        a.start_server = Mock(side_effect=lambda: setattr(a, "server", process()))
        a.pause()
        self.assertIsNone(a.server)
        a.power_on(True)
        a.resume()
        old = a.server
        a.pause()
        a.power_off()
        old.send_signal.assert_called_once()
        self.assertIsNone(a.server)
        a.reset()
        a.power_on(True)
        self.assertIsNot(a.server, old)
        with self.assertRaises(RuntimeError):
            a.snapshot()
        with self.assertRaises(ValueError):
            a.restore({})
        self.assertNotIn("set_model_state", a._call.names)

    def test_refuse_foreign_services(self):
        _local_master("http://localhost:11311")
        _local_master("http://127.0.0.1:11311")
        with self.assertRaises(RuntimeError):
            _local_master("http://192.0.2.1:11311")
        a = adapter("car")
        del a._call
        a.ros, a.master, a.anchor = Mock(), Mock(), "/qinglan/session_test/car/get_origin"
        a.master.lookupService.side_effect = ["rosrpc://host:1001", "rosrpc://host:1002"]
        with self.assertRaisesRegex(RuntimeError, "会话不匹配"):
            a._call("reset_simulation")
        a.ros.ServiceProxy.assert_not_called()

    def test_refuse_existing_clock_before_launch(self):
        a = adapter("car")
        a.master = Mock()
        for publishers, services in (([("/clock", ["/sim"])], []),
                                     ([], [("/gazebo/get_model_state", ["/gazebo"])])):
            a.master.getSystemState.return_value = publishers, [], services
            with self.assertRaisesRegex(RuntimeError, "已有仿真"):
                a.start_server()
        a._launch.assert_not_called()
        a.master.getSystemState.return_value = [], [], []
        _require_free_server(a.master)
        a.master.getSystemState.side_effect = ConnectionRefusedError
        _require_free_server(a.master)

    def test_power_gate_drops_old_motion(self):
        def twist(v=0.):
            return NS(linear=NS(x=v), angular=NS(z=0.))
        ros = Mock()
        ros.Time.now.return_value.to_sec.return_value = .15
        with patch.dict(sys.modules, {"geometry_msgs.msg": NS(Twist=twist),
                                      "nav_msgs.msg": NS(Odometry=NS), "std_msgs.msg": NS(Float64=NS)}):
            drive = ground.Drive(ros, "rover", {})
            drive.command(twist(.8))
            drive.enable(NS(data=False))
            drive.command(twist(.5))
            count = drive.pub.publish.call_count
            drive.tick()
            self.assertEqual(drive.pub.publish.call_count, count)
            drive.enable(NS(data=True))
            drive.tick()
            self.assertEqual(drive.pub.publish.call_args.args[0].linear.x, 0.)
            self.assertIsNone(drive.ctrl.last)

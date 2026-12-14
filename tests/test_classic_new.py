"""Noetic 新车型与足式机器人的实际 SDF 装配及无 ROS 消息回调测试。"""
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

from fleet.articulation import joint_table
from fleet.profiles import NEW, ROAD, LEGS, load
from qinglan_frames.geometry import rotate
from ros1 import check, frames, ground
import run


class ClassicNew(unittest.TestCase):
    def test_generated_sensors_and_actuators(self):
        for kind in NEW:
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                with redirect_stdout(io.StringIO()):
                    result = run.main([kind, "--ros1", "--world", "starter", "--rviz",
                                       "--generate-only", tmp])
                self.assertEqual(result, 0)
                out = Path(tmp)
                launch = ET.parse(str(out/"classic.launch"))
                self.assertEqual(launch.find("param[@name='/qinglan/classic_kind']").get("value"), kind)
                self.assertIsNotNone(launch.find("node[@name='qinglan_ground']"))
                self.assertIsNotNone(launch.find("node[@name='qinglan_frames']"))
                self.assertIsNone(launch.find("node[@name='qinglan_px4']"))
                cfg = json.loads((out/"devices.json").read_text(encoding="utf8"))
                pose = json.loads((out/"coordinates.json").read_text(encoding="utf8"))
                self.assertEqual(cfg["vehicle"]["kind"], kind)
                self.assertEqual(pose["agents"][kind]["topic"], f"/{kind}/map_pose")
                rviz = json.loads((out/"sensors.rviz").read_text(encoding="utf8"))["Visualization Manager"]
                self.assertEqual(rviz["Global Options"]["Fixed Frame"], "base_link")
                self.assertIn(f"/{kind}/map_pose", [x.get("Topic") for x in rviz["Displays"]])
                sdf = ET.parse(str(out/"sim.world"))
                self.assertEqual(sdf.getroot().get("version"), "1.7")
                model = sdf.find(f"world/model[@name='ql_{kind}']")
                self.assertIsNotNone(model)
                self.assertFalse(any(p.get("filename", "").startswith("gz-sim-") for p in model.iter("plugin")))
                plugin = model.find("plugin[@filename='libqinglan_drive.so']")
                self.assertEqual(plugin.findtext("kind"), kind)
                sensors = {s.get("name"): s for s in model.findall("link/sensor")}
                imu = sensors.pop("body_imu")
                self.assertEqual(imu.get("type"), "imu")
                self.assertEqual(float(imu.findtext("update_rate")), 100)
                self.assertEqual(float(imu.findtext("plugin/updateRateHZ")), 100)
                self.assertEqual(imu.findtext("plugin/topicName"), f"/{kind}/imu")
                self.assertEqual(imu.findtext("plugin/frameName"), "base_link")
                self.assertEqual(imu.find("plugin").get("filename"), "libgazebo_ros_imu_sensor.so")
                self.assertEqual(set(sensors), {d["name"] for d in cfg["sensors"]})
                for dev in cfg["sensors"]:
                    s = sensors[dev["name"]]
                    if dev["kind"] == "depth":
                        self.assertEqual(s.findtext("plugin/depthImageTopicName"), dev["topic"] + "/depth_image")
                    else:
                        suffix = "/raw" if dev["kind"] == "mmwave" else "/points"
                        self.assertEqual(s.findtext("plugin/pointsTopic"), dev["topic"] + suffix)
                if kind in LEGS:
                    commands = plugin.findtext("servo_names").split()
                    self.assertEqual(commands, [j["name"] for j in joint_table(kind)])
                    self.assertEqual(commands, [s["joint"] for s in pose["payload_frames"]])
                    self.assertIsNone(plugin.find("command_timeout"))
                else:
                    self.assertAlmostEqual(float(plugin.findtext("command_timeout")),
                                           cfg["vehicle"]["command_timeout"])
                    self.assertIsNone(plugin.find("servo_names"))
                for j in model.findall("joint"):
                    self.assertGreater(float(j.findtext("axis/limit/effort")), 0.)
                    self.assertGreater(float(j.findtext("axis/limit/velocity")), 0.)

    def test_road_drive_is_namespaced(self):
        for kind in ROAD:
            with self.subTest(kind=kind):
                cfg = load(kind)["vehicle"]
                pubs, subs = {}, {}
                def publisher(name, *_args, **_kwargs):
                    messages = pubs[name] = []
                    return NS(publish=messages.append)
                def subscribe(name, _cls, callback, **_kwargs):
                    subs[name] = callback
                ros = NS(Publisher=publisher, Subscriber=subscribe)
                modules = {"geometry_msgs.msg": NS(Twist=NS),
                           "std_msgs.msg": NS(Float64=NS),
                           "nav_msgs.msg": NS(Odometry=NS)}
                with patch.dict(sys.modules, modules):
                    driver = ground.Drive(ros, kind, cfg)
                self.assertEqual(set(subs), {f"/{kind}/odom", f"/{kind}/cmd_vel"})
                self.assertEqual(set(pubs), {f"/{kind}/actuator/{n}" for n in ground.CHANNELS})
                self.assertEqual(driver.ctrl.radius, cfg["radius"])
                subs[f"/{kind}/cmd_vel"](NS(linear=NS(x=.5), angular=NS(z=.1)))
                raw = NS(linear=NS(x=0.), angular=NS(z=0.))
                subs[f"/{kind}/odom"](NS(header=NS(stamp=NS(to_sec=lambda: 1.)), twist=NS(twist=raw)))
                self.assertGreater(pubs[f"/{kind}/actuator/wheel_rr"][-1].data,
                                   pubs[f"/{kind}/actuator/wheel_rl"][-1].data)
                driver.stop()
                self.assertTrue(all(group[-1].data == 0 for group in pubs.values()))

    def test_joint_state_drives_actual_transform_chain(self):
        for kind in LEGS:
            table = joint_table(kind)
            self.assertGreaterEqual(len(table), 12)
            node = frames.Frames.__new__(frames.Frames)
            node.tf = Mock()
            node.joints = [dict(j, joint=j["name"]) for j in table]
            node.Transform = lambda: NS(header=NS(), transform=NS(translation=NS(), rotation=NS()))
            message = NS(name=[j["name"] for j in reversed(table)],
                         position=[0.] * len(table), header=NS(frame_id="", stamp=NS(secs=2, nsecs=6)))
            index = next(i for i, j in enumerate(table) if j["axis"] == (1.,0.,0.))
            message.position[-1-index] = .2
            node.joint_state(message)
            transforms = node.tf.sendTransform.call_args[0][0]
            self.assertEqual(len(transforms), len(table))
            self.assertEqual({(tr.header.frame_id, tr.child_frame_id) for tr in transforms},
                             {(j["parent"], j["child"]) for j in table})
            q = transforms[index].transform.rotation
            self.assertAlmostEqual(rotate((q.x,q.y,q.z,q.w), (0.,1.,0.))[2], math.sin(.2))
            probe = check.Probe(kind)
            tf = next(port for port in probe.ports if port.group == "tf")
            self.assertIn("缺少关节", probe.pending()["/tf"])
            probe.receive(NS(_type=tf.message, transforms=transforms), tf)
            self.assertEqual(set(probe.link_stamps), probe.links)
            self.assertFalse(probe.active_links)
            message.header.stamp.secs += 1
            probe.receive(NS(_type=tf.message, transforms=transforms), tf)
            self.assertEqual(probe.active_links, probe.links)
            message.header.stamp.secs = 0
            probe.receive(NS(_type=tf.message, transforms=transforms), tf)
            self.assertFalse(probe.active_links)
            js = next(port for port in probe.ports if port.group == "joint")
            message._type = js.message
            message.velocity = [0.] * len(table)
            probe.receive(message, js)
            self.assertNotIn(js.topic, probe.errors)
            message.position[0] = float("nan")
            probe.receive(message, js)
            self.assertIn(js.topic, probe.errors)
            node.joint_state(message)
            node.tf.sendTransform.assert_called_once()
            self.assertNotIn(f"/{kind}/cmd_vel", [p.topic for p in probe.ports])

    def test_imu_validation(self):
        for kind in NEW:
            probe = check.Probe(kind)
            self.assertEqual(probe.link, ("odom", "base_link"))
            self.assertNotIn("base_link", probe.expected)
            port = next(p for p in probe.ports if p.topic == f"/{kind}/imu")
            msg = NS(_type=port.message, header=NS(frame_id="base_link", stamp=NS(secs=1, nsecs=0)),
                     orientation=NS(x=0., y=0., z=0., w=1.),
                     angular_velocity=NS(x=0., y=0., z=0.),
                     linear_acceleration=NS(x=0., y=0., z=9.81))
            probe.receive(msg, port)
            self.assertEqual(probe.count[port.topic], 1)
            msg.angular_velocity.x = float("nan")
            probe.receive(msg, port)
            self.assertIn(port.topic, probe.errors)

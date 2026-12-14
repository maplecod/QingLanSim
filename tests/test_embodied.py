"""用真实装配、控制分配和传感器清单检查四种地面平台，离线可运行。"""
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import sys
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from fleet import bridge, profiles
from fleet.articulation import joint_table, update_targets
from fleet.assemble import ROOT, spawn_for
from fleet.controller import Controller, Target
from fleet.road import SPECS
from qinglan_frames.catalog import load_spawn
from qinglan_io.compat import manifest
from tools.posture import desired, motion
import run
import run_isaac


class EmbodiedInterfaces(unittest.TestCase):
    def test_shared_placement(self):
        """同一份全图点，三个启动器都写入一致的场景坐标与话题。"""
        config = ROOT / "config/spawn.toml"
        for kind in profiles.NEW:
            with self.subTest(kind=kind), TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
                scene, start = load_spawn(config, kind)
                local = spawn_for(kind, scene)
                for mode, opts in (("classic", ["--ros1"]), ("harmonic", []), ("isaac", ["--ros"])):
                    dst = Path(tmp) / mode
                    args = [kind, *opts, "--spawn-file", str(config), "--generate-only", str(dst)]
                    if mode == "isaac":
                        with patch.object(sys, "argv", ["run_isaac.py", *args]):
                            run_isaac.main()
                    else:
                        self.assertEqual(run.main(args), 0)
                        xml = ET.parse(dst / ("sim.world" if mode == "classic" else "sim.sdf"))
                        model = xml.find("world/model[@name='ql_" + kind + "']")
                        pose = list(map(float, model.findtext("pose").split()))
                        self.assertEqual(pose[:3], local[:3])
                        self.assertAlmostEqual(pose[-1], math.radians(local[-1]))
                    data = json.loads((dst/"coordinates.json").read_text("utf8"))
                    self.assertEqual(data["scene"], scene)
                    self.assertEqual(data["agents"][kind]["map"], start)
                    self.assertEqual(data["agents"][kind]["local"], local)
                    self.assertEqual(data["agents"][kind]["topic"], "/" + kind + "/map_pose")

    def test_ground_route_starts(self):
        from terrain.sites import catalogue, select
        for kind in profiles.NEW:
            for name, (zone, route) in catalogue()[1].items():
                if name == "cave_flight":
                    with self.assertRaises(ValueError):
                        select(kind, zone, name)
                    continue
                a, b = route[:2]
                _, local = select(kind, zone, name)
                self.assertEqual(local[:2], a[:2])
                self.assertEqual(local[2], spawn_for(kind, "starter")[2])
                self.assertAlmostEqual(local[3], math.degrees(math.atan2(b[1]-a[1], b[0]-a[0])))
                self.assertEqual(select(kind, "qinglan", name)[1], [a[0]+1500, *local[1:]])

    def test_public_ports(self):
        for k in profiles.NEW:
            cfg = profiles.load(k)
            base = "/" + k
            ports = bridge.channels(cfg)
            records = manifest(ports, sensors=True, control=True)
            inputs = [p["topic"] for p in records if p["direction"] == "ROS1_TO_ROS2"]
            self.assertEqual(inputs, [base + ("/joint_targets" if k in profiles.LEGS else "/cmd_vel")])
            exported = {p["topic"]: p["ros1_type"] for p in records}
            self.assertEqual(exported[base+"/imu"], "sensor_msgs/Imu")
            self.assertEqual(exported[base+"/lidar/top/points"], "sensor_msgs/PointCloud2")
            self.assertNotIn(base+"/lidar/top/scan", exported)
            self.assertIn(base+"/camera/front/depth_image", exported)
            self.assertEqual(sum(t.endswith("/detections") for t in exported), 4 if k in profiles.ROAD else 0)
            self.assertEqual(sum(t.endswith("/depth_image") for t in exported), 2 if k in profiles.ROAD else 1)
            self.assertEqual(base+"/joint_states" in exported, k in profiles.LEGS)
            self.assertTrue(all(t.startswith(base+"/") or t in ("/tf", "/tf_static", "/clock") for t in exported))
            config, _ = bridge.interfaces(cfg)
            self.assertEqual(sum(r["direction"] == "ROS_TO_GZ" for r in config),
                             len(joint_table(k)) if k in profiles.LEGS else 4)

    def test_steering_and_watchdog(self):
        for kind in profiles.ROAD:
            geometry = SPECS[kind]
            for v in (-1., 1.):
                for curvature in (-.125, .125):
                    c = Controller(profiles.load(kind)["vehicle"])
                    self.assertEqual(c.p["steer_rate"], .65)
                    for i in range(120):
                        t = i*.02
                        c.command(v, v*curvature, t)
                        speed = min(abs(v), (i+1)*.02*c.p["max_acceleration"]) * v
                        a = c.feedback(speed, speed*curvature, t, t)
                    left = 1.-geometry["track"]*.5*curvature
                    right = 2.-left
                    self.assertAlmostEqual(math.tan(a.steer_left)*left, geometry["wheelbase"]*curvature)
                    self.assertAlmostEqual(math.tan(a.steer_right)*right, geometry["wheelbase"]*curvature)
                    self.assertAlmostEqual(a.wheel_rl/left, a.wheel_rr/right)
                    self.assertAlmostEqual(a.wheel_rl*geometry["radius"]/left, v)
                    self.assertEqual(c.tick(t+1.), Target())
            with self.assertRaises(ValueError):
                profiles.load(kind, ROOT/"config/humanoid.toml")

    def test_all_presets_respect_velocity_limits(self):
        for kind in profiles.LEGS:
            table = joint_table(kind)
            stand = desired(kind, "stand", [])
            poses = ["crouch", "wave"] if kind == "humanoid" else ["crouch"]
            for pose in poses:
                goal = desired(kind, pose, [])
                duration, sample = motion(table, stand, goal, .001)
                self.assertEqual(sample(0.), stand)
                self.assertEqual(sample(duration), goal)
                self.assertGreater(duration, .001)
                for i in range(100):
                    before = sample(duration*i/100)
                    after = sample(duration*(i+1)/100)
                    for row in table:
                        name = row["name"]
                        self.assertLessEqual(abs(after[name]-before[name]), row["velocity"]*duration/100+1e-12)
                        self.assertLessEqual(row["lower"], after[name])
                        self.assertLessEqual(after[name], row["upper"])
            with self.assertRaises(ValueError):
                motion(table, {}, stand, 1.)

    def test_joint_patch_is_atomic(self):
        table = joint_table("humanoid")
        current = desired("humanoid", "wave", [])
        goal = desired("humanoid", None, ["neck_yaw=0.2"])
        self.assertEqual(goal, {"neck_yaw": .2})
        patched = update_targets(table, current, goal.keys(), goal.values())
        self.assertEqual(patched, {**current, **goal})
        for invalid in ("bad=0", "neck_pitch=nan", "neck_pitch=1", "neck_yaw=0.1"):
            with self.assertRaises(ValueError):
                desired("humanoid", "wave", ["neck_yaw=0.2", invalid])
        self.assertEqual(current, desired("humanoid", "wave", []))
        with self.assertRaises(ValueError):
            desired("quadruped", "wave", [])

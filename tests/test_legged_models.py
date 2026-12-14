"""裸机结构、支撑接触和预设姿态正运动学回归，独立于 ROS 和控制器。"""
import math
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

from fleet import legged
from isaac.vehicles import mul, pose, quat, rotate, write_vehicle
from tools.preview import bounds, parse


def _shift(origin, increment):
    return tuple(a+b for a, b in zip(origin, increment))


def _kinematics(model, angles):
    links = {item.get("name"): pose(item)[0] for item in model.findall("link")}
    world = {"base_link": ((0., 0., 0.), (1., 0., 0., 0.))}
    for joint in model.findall("joint"):
        name, parent = joint.findtext("child"), joint.findtext("parent")
        p, q = world[parent]
        offset = tuple(a-b for a, b in zip(links[name], links[parent]))
        angle = angles.get(joint.get("name"), 0.)
        rot = quat(*(angle*float(x) for x in joint.findtext("axis/xyz").split()))
        world[name] = _shift(p, rotate(q, offset)), mul(q, rot)
    return world


def _contacts(kind, poses):
    if kind == "humanoid":
        for side in ("left", "right"):
            p, q = poses[side+"_ankle_roll_link"]
            for x in (-.096, .164):
                for y in (-.0685, .0685):
                    yield _shift(p, rotate(q, (x, y, -.067)))
    else:
        for pair in ("front", "rear"):
            for side in ("left", "right"):
                p, q = poses[pair+"_"+side+"_knee_pitch_link"]
                centre = _shift(p, rotate(q, (.105, 0., -.204)))
                yield _shift(centre, (0., 0., -.04))


class LeggedModels(unittest.TestCase):
    def test_joint_tree_and_inertia(self):
        for kind, count in (("humanoid", 26), ("quadruped", 12)):
            model = legged.build(kind)
            self.assertEqual(model.get("name"), "ql_"+kind)
            self.assertFalse(model.findall(".//sensor") + model.findall(".//plugin"))
            links = model.findall("link")
            joints = model.findall("joint")
            self.assertEqual(len(joints), count)
            self.assertEqual(len({j.get("name") for j in joints}), count)
            self.assertEqual(len({l.get("name") for l in links}), count+1)
            self.assertEqual({j.findtext("child") for j in joints},
                             {l.get("name") for l in links} - {"base_link"})
            for j in joints:
                self.assertEqual(j.get("type"), "revolute")
                self.assertIsNone(j.find("pose"))
                self.assertEqual(j.findtext("axis/xyz"), legged.AXES[j.get("name").split("_")[-1]])
                for field in ("velocity", "effort"):
                    x = float(j.findtext("axis/limit/"+field))
                    self.assertTrue(0 < x < math.inf)
                self.assertTrue(float(j.findtext("axis/limit/lower")) < 0 <
                                float(j.findtext("axis/limit/upper")))
            for link in links:
                self.assertEqual(pose(link)[1], (1., 0., 0., 0.))
                self.assertGreater(float(link.findtext("inertial/mass")), 0.)
                diag = [float(link.findtext("inertial/inertia/"+k)) for k in ("ixx", "iyy", "izz")]
                self.assertTrue(min(diag) > 0. and 2*max(diag) < sum(diag))
                for tag in ("visual", "collision"):
                    elems = link.findall(tag)
                    self.assertTrue(elems)
                    self.assertEqual(len(elems), len({a.get("name") for a in elems}))

    def test_sdf_preview_and_usd(self):
        for kind, height in legged.HEIGHT.items():
            with tempfile.TemporaryDirectory() as tmp:
                model = legged.build(kind)
                path = Path(tmp)/"model.sdf"
                ET.ElementTree(model).write(path)
                data = parse(path)
                for tag in ("hulls", "parts"):
                    bottom = min(list(bounds(g))[2][0] for g in data[tag])
                    self.assertAlmostEqual(bottom, -height)
                usd = write_vehicle(model, Path(tmp)/"robot.usda")
                self.assertEqual(usd.read_text(encoding="utf8").count("def PhysicsRevoluteJoint"),
                                 len(model.findall("joint")))

    def test_posture_support(self):
        for kind, height in legged.HEIGHT.items():
            model = legged.build(kind)
            limits = {j.get("name"): (float(j.findtext("axis/limit/lower")),
                                      float(j.findtext("axis/limit/upper")))
                      for j in model.findall("joint")}
            points = list(_contacts(kind, _kinematics(model, {})))
            for name, angles in legged.presets(kind).items():
                self.assertEqual(set(angles), set(limits))
                if name == "stand":
                    self.assertTrue(all(angle == 0 for angle in angles.values()))
                for joint, angle in angles.items():
                    lo, hi = limits[joint]
                    self.assertTrue(lo <= angle <= hi)
                pose_map = _kinematics(model, angles)
                feet = list(_contacts(kind, pose_map))
                self.assertAlmostEqual(max(p[2] for p in feet), min(p[2] for p in feet))
                for original, current in zip(points, feet):
                    self.assertAlmostEqual(original[0], current[0])
                    self.assertAlmostEqual(original[1], current[1])
                if name == "crouch":
                    self.assertGreater(feet[0][2], -height+.05)
                else:
                    self.assertAlmostEqual(feet[0][2], -height)
                # 验证静态重心投影在支撑多边形内，不能替代动态平衡试验。
                mass, moment = 0., [0., 0.]
                for link in model.findall("link"):
                    p, q = pose_map[link.get("name")]
                    com = _shift(p, rotate(q, pose(link.find("inertial"))[0]))
                    m = float(link.findtext("inertial/mass"))
                    mass += m
                    for axis in (0, 1):
                        moment[axis] += com[axis]*m
                for axis, value in enumerate(moment):
                    self.assertTrue(min(p[axis] for p in feet)+.02 < value/mass <
                                    max(p[axis] for p in feet)-.02)
                if name == "wave":
                    self.assertGreater(pose_map["right_wrist_pitch_link"][0][2], .50)


if __name__ == "__main__":
    unittest.main()

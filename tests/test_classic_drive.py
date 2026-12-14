"""用装配后的 Classic SDF 检查驱动器实际依赖的轴向、几何尺寸及限位。"""
import math
from pathlib import Path
import unittest

from fleet.assemble import vehicle_model
from fleet.controller import CHANNELS, STEER_LIMIT
from fleet.sensors import load_config as car_config
from qinglan_rover.configure import load_config as rover_config
from ros1.classic import convert_model


ROOT = Path(__file__).resolve().parents[1]


class ClassicActuators(unittest.TestCase):
    def assemble(self, kind):
        model = vehicle_model(kind)
        cfg = None
        if kind in ("rover", "car"):
            load = rover_config if kind == "rover" else car_config
            cfg = load(ROOT / "config" / (kind + ".toml"))
        convert_model(model, kind, cfg)
        drives = model.findall("plugin[@filename='libqinglan_drive.so']")
        self.assertEqual(len(drives), 1)
        self.assertEqual(drives[0].findtext("kind"), kind)
        self.assertIsNotNone(model.find("link[@name='base_link']"))
        if cfg:
            self.assertEqual(float(drives[0].findtext("command_timeout")),
                             cfg["vehicle"]["command_timeout"])
        return model, drives[0]

    def axis(self, model, name, expected):
        joint = model.find("joint[@name='" + name + "']")
        self.assertEqual(joint.get("type"), "revolute")
        self.assertEqual(tuple(map(float, joint.findtext("axis/xyz").split())), expected)
        return joint

    def test_rover_physical_drive(self):
        model, plugin = self.assemble("rover")
        for sign, name in ((1, "left_wheel_joint"), (-1, "right_wheel_joint")):
            child = self.axis(model, name, (0, 1, 0)).findtext("child")
            wheel = model.find("link[@name='" + child + "']")
            y = float(wheel.findtext("pose").split()[1])
            radius = float(wheel.findtext("collision/geometry/cylinder/radius"))
            self.assertAlmostEqual(2 * sign * y, float(plugin.findtext("wheel_separation")))
            self.assertAlmostEqual(radius, float(plugin.findtext("wheel_radius")))

    def test_car_actuator_axes(self):
        model, _ = self.assemble("car")
        for name in CHANNELS:
            steer = name.startswith("steer_")
            joint = self.axis(model, name, (0, 0, 1) if steer else (0, 1, 0))
            if steer:
                self.assertAlmostEqual(float(joint.findtext("axis/limit/lower")), -STEER_LIMIT)
                self.assertAlmostEqual(float(joint.findtext("axis/limit/upper")), STEER_LIMIT)

    def test_aircraft_base_and_gimbal(self):
        self.assemble("quad")
        model, _ = self.assemble("plane")
        for name, axis, lower, upper in (("gimbal_yaw", (0, 0, 1), -120, 120),
                                         ("gimbal_pitch", (0, 1, 0), 0, 90)):
            joint = self.axis(model, name, axis)
            for quantity, degrees in (("lower", lower), ("upper", upper), ("velocity", upper)):
                actual = float(joint.findtext("axis/limit/" + quantity))
                self.assertAlmostEqual(actual, math.radians(degrees))

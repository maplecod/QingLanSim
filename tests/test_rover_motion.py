"""验证差速车指令的物理单位、各项限幅和跨平台模型输入。"""
import math
from pathlib import Path
import random
import unittest

from qinglan_rover.chassis import RADIUS, TRACK
from qinglan_rover.configure import load_config, model, validate
from qinglan_rover.controller import DEFAULTS, RoverController, yaw_limit
from qinglan_rover.radar import RadarModel

ROOT = Path(__file__).resolve().parents[1]


class RoverMotionTest(unittest.TestCase):
    def test_vehicle_defaults_and_physical_limits(self):
        for path in ('rover.toml', 'multi.toml', 'rover32.toml', 'dual16.toml'):
            cfg = load_config(ROOT / 'config' / path)
            p = cfg['vehicle']
            self.assertEqual({k: p[k] for k in DEFAULTS}, DEFAULTS)
            self.assertEqual((p['max_linear'], p['max_reverse']), (30., 1.5))
            self.assertEqual((p['max_angular'], p['max_wheel_speed']), (2.2, 280.))
            self.assertEqual((p['max_acceleration'], p['max_deceleration'],
                              p['max_lateral_acceleration']), (1.5, 2.5, 3.))
            self.assertGreaterEqual(p['max_wheel_speed'] * RADIUS, 30. + .1 * TRACK / 2)
            assembly = model(cfg)
            for side in ('left', 'right'):
                joint = assembly.find("joint[@name='" + side + "_wheel_joint']")
                self.assertEqual(float(joint.findtext('axis/limit/velocity')), p['max_wheel_speed'])
            plugin = assembly.find("plugin[@name='gz::sim::systems::DiffDrive']")
            for key, value in [('max_linear_velocity', 30.), ('min_linear_velocity', -1.5),
                               ('max_angular_velocity', 2.2), ('min_angular_velocity', -2.2)]:
                self.assertEqual(float(plugin.findtext(key)), value)

    def test_lidar_presets(self):
        for path, layout in [('rover32.toml', {'lidar_top': 32}),
                             ('dual16.toml', {'lidar_front': 16, 'lidar_rear': 16})]:
            cfg = load_config(ROOT / 'config' / path)
            self.assertEqual({s['name']: s['vertical_samples'] for s in cfg['sensors']}, layout)

    def test_rover_radars_and_generic_default(self):
        self.assertEqual(RadarModel({}).cfg['velocity_limit'], 12.)
        for path in ('rover.toml', 'multi.toml'):
            cfg = load_config(ROOT / 'config' / path)
            radars = {s['name']: s for s in cfg['sensors'] if s['kind'] == 'mmwave'}
            self.assertEqual(set(radars), {'radar_front', 'radar_rear'})
            for name, spec in radars.items():
                self.assertEqual(spec['velocity_limit'], 65.)
                radar = RadarModel(spec)
                # 两车各以 30 m/s 相向或相背行驶，100 ms 内相对距离改变 6 m。
                change = -6. if name == 'radar_front' else 6.
                radar.process([(12., 0., 0.)], 0)
                output = radar.process([(12. + change, 0., 0.)], 100_000_000)
                self.assertAlmostEqual(output[0][6], change / .1)

    def test_yaw_limit(self):
        self.assertAlmostEqual(yaw_limit(0., {}), 2.2)
        self.assertAlmostEqual(yaw_limit(30., DEFAULTS), .1)
        self.assertAlmostEqual(yaw_limit(-1.5, DEFAULTS), 2.)
        self.assertAlmostEqual(yaw_limit(.3, {'max_angular': 1.}), 1.)
        self.assertAlmostEqual(yaw_limit(4., {'max_lateral_acceleration': 1.}), .25)
        wheels = {'max_wheel_speed': 10.}
        self.assertAlmostEqual(yaw_limit(-1., wheels), (10. * RADIUS - 1.) * 2 / TRACK)
        self.assertEqual(yaw_limit(2., wheels), 0.)

    def test_config_bounds_and_custom_limits(self):
        for key in DEFAULTS:
            for value in (False, 0, -1, math.nan, math.inf, '3'):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    validate({'vehicle': {key: value}})
        for field in ('max_linear', 'max_reverse'):
            with self.assertRaisesRegex(ValueError, field):
                validate({'vehicle': {field: 31.}})
        old = validate({'vehicle': {'max_linear': .8}})['vehicle']
        self.assertEqual(old['max_reverse'], .8)
        cfg = validate({'vehicle': {'max_linear': 4., 'max_reverse': .7, 'max_wheel_speed': 43.}})
        assembly = model(cfg)
        self.assertEqual(float(assembly.findtext('plugin/min_linear_velocity')), -.7)
        self.assertEqual(float(assembly.findtext('joint/axis/limit/velocity')), 43.)

    def test_full_speed_curve_and_normal_braking(self):
        ctrl = RoverController({})
        # 每 40 ms 墙钟推进 20 ms 仿真时间。20 s 匀加速到 30 m/s，12 s 匀减速至零。
        for i in range(1602):
            wall, sim = .04 * i, .02 * i
            moving = i <= 1000
            ctrl.command(40. if moving else 0., 8. if moving else 0., wall)
            v, w = ctrl.sample(wall, sim)
            expected = 1.5 * sim if moving else max(0., 30. - 2.5 * (sim - 20.))
            self.assertAlmostEqual(v, expected)
            self.assertAlmostEqual(w, v / 300. if moving else 0.)
            self.assertLessEqual(abs(w * v), 3. + 1e-12)
        self.assertEqual((v, w), (0., 0.))

    def test_stop_before_reversal_and_spin(self):
        ctrl = RoverController({})
        history = []
        for i in range(36):
            t = i / 10
            ctrl.command(1. if i <= 10 else -10., .7, t)
            history.append(ctrl.sample(t, t))
        self.assertAlmostEqual(history[10][0], 1.)
        self.assertAlmostEqual(history[11][0], .75)
        self.assertIn((0., 0.), history[11:17])
        self.assertEqual(history[-1], (-1.5, .7))
        for i in range(36, 46):
            t = i / 10
            ctrl.command(0., -8., t)
            v, w = ctrl.sample(t, t)
            if v:
                self.assertEqual(w, 0.)
        self.assertEqual((v, w), (0., -2.2))

    def test_custom_wheel_limit_binds_in_translation_and_rotation(self):
        ctrl = RoverController({'max_wheel_speed': 10.})
        for i in range(31):
            t = i / 10
            ctrl.command(1. if i <= 15 else 4., 2., t)
            v, w = ctrl.sample(t, t)
            if i == 15:
                self.assertAlmostEqual(v, 1.)
                self.assertAlmostEqual((v + w * TRACK / 2) / RADIUS, 10.)
        self.assertAlmostEqual(v, 1.1)
        self.assertAlmostEqual(w, 0.)
        ctrl = RoverController({'max_wheel_speed': 1.})
        ctrl.command(0., 2.2, 0.)
        ctrl.sample(0., 0.)
        self.assertAlmostEqual(ctrl.sample(.1, .1)[1] * TRACK / 2, RADIUS)

    def test_irregular_step_bounds(self):
        rng = random.Random(42)
        p = dict(DEFAULTS, max_linear=4., max_reverse=2., max_wheel_speed=35.,
                 max_acceleration=1., max_deceleration=2., max_lateral_acceleration=1.)
        ctrl = RoverController(p)
        v = sim = 0.
        for i in range(3000):
            if i % 80 == 0:
                ref, yaw = rng.uniform(-6., 8.), rng.uniform(-4., 4.)
            dt = rng.uniform(.002, .15)
            sim += dt
            ctrl.command(ref, yaw, .04 * i)
            prev = v
            v, w = ctrl.sample(.04 * i, sim)
            self.assertGreaterEqual(prev * v, 0.)
            rate = p['max_acceleration'] if abs(v) > abs(prev) else p['max_deceleration']
            self.assertLessEqual(abs(v - prev), rate * dt + 1e-10)
            self.assertTrue(-p['max_reverse'] <= v <= p['max_linear'])
            self.assertLessEqual(abs(w), p['max_angular'])
            self.assertLessEqual(abs(v * w), p['max_lateral_acceleration'] + 1e-10)
            for sign in (-1, 1):
                omega = (v + sign * w * TRACK / 2) / RADIUS
                self.assertLessEqual(abs(omega), p['max_wheel_speed'] + 1e-10)

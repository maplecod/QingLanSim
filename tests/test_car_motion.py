"""三款阿克曼车辆的运动约束回归。使用有滞后的运动学反馈，不代替轮胎接触仿真。"""
import math
from pathlib import Path
import unittest

from fleet import car, profiles, road
from fleet.controller import (BODY, KMAX, L, RADIUS, Controller, Target,
                              curvature_limit, speed_limit)
from fleet.radar import RadarModel
from fleet.sensors import load_config, validate


class CarMotion(unittest.TestCase):
    def setUp(self):
        self.use('car')

    def use(self, kind):
        self.spec = car.SPEC if kind == 'car' else road.SPECS[kind]
        self.ctrl = Controller(profiles.motion(kind))
        self.step = 0
        self.v = self.w = 0.

    def advance(self, linear, yaw, count):
        """50 Hz 反馈，每个时间步同时核对两轮差速、转向角、限速和加减速。"""
        c = self.ctrl
        p = c.p
        radius, track, length = (self.spec[key] for key in ('radius', 'track', 'wheelbase'))
        for _ in range(count):
            t = self.step / 50
            self.step += 1
            old_ref, old_v, old_angle, old = c.speed, c.output, c.angle, c.target
            c.command(linear, yaw, t)
            target = c.feedback(self.v, self.w, t, t)
            left, right = target.wheel_rl, target.wheel_rr
            v = (left + right) * radius / 2
            w = (right - left) * radius / track
            k = math.tan(c.angle) / length
            self.assertAlmostEqual(v, c.output)
            self.assertAlmostEqual(w, v * k)
            self.assertTrue(-p['max_reverse'] - 1e-8 <= v <= p['max_linear'] + 1e-8)
            self.assertLessEqual(max(abs(left), abs(right)), p['max_wheel_speed'] + 1e-8)
            peak = max(abs(v), abs(c.speed), abs(self.v))
            front = peak * math.hypot(1 + track * abs(k) / 2, length * k) / radius
            self.assertLessEqual(front, self.spec['wheel_speed'] + 1e-8)
            self.assertLessEqual(peak * abs(k), p['max_angular'] + 1e-8)
            self.assertLessEqual(peak**2 * abs(k), p['max_lateral_acceleration'] + 1e-8)
            self.assertLessEqual(abs(k), c.kmax + 1e-8)
            self.assertLessEqual(abs(c.angle - old_angle) * 50, p['steer_rate'] + 1e-8)
            for name in ('steer_left', 'steer_right'):
                delta = getattr(target, name) - getattr(old, name)
                self.assertLessEqual(abs(delta) * 50, self.spec['steer_rate'] + 1e-8)
                self.assertLessEqual(abs(getattr(target, name)), self.spec['steer_limit'] - .02 + 1e-8)
            for prev, curr in ((old_ref, c.speed), (old_v, c.output)):
                limit = 'max_acceleration' if abs(curr) > abs(prev) else 'max_deceleration'
                self.assertLessEqual(abs(curr - prev) * 50, p[limit] + 1e-8)
                self.assertGreaterEqual(prev * curr, 0.)
            self.assertLessEqual(abs(c.integral), .30)
            self.v += .2 * (v - self.v)
            self.w += .2 * (w - self.w)

    def test_config_and_model(self):
        path = Path(__file__).resolve().parents[1] / 'config/car.toml'
        self.assertEqual(load_config(path)['vehicle'], BODY)
        for kind, reverse, accel, decel, wheel in (('car', 3., 1.35, 2.2, 220.),
                                                  ('sedan', 15., 2., 4., 100.),
                                                  ('offroad', 10., 1.8, 4., 80.)):
            with self.subTest(kind=kind):
                self.use(kind)
                p = self.ctrl.p
                self.assertEqual((p['max_linear'], p['max_reverse'], p['max_lateral_acceleration']),
                                 (30., reverse, 3.))
                self.assertEqual((p['max_acceleration'], p['max_deceleration']), (accel, decel))
                self.assertEqual(p['max_wheel_speed'], wheel)
                self.assertEqual(speed_limit(0., p), 30.)
                self.assertEqual(speed_limit(0., p, reverse=True), reverse)
                model = car.build() if kind == 'car' else road.build(kind)
                for joint in model.findall('joint'):
                    limit = float(joint.findtext('axis/limit/velocity'))
                    if joint.get('name').startswith('wheel_'):
                        self.assertEqual(limit, wheel)
                        self.assertGreater(limit, p['max_linear'] / self.spec['radius'])
                    else:
                        self.assertEqual(limit, self.spec['steer_rate'])

    def test_radar_relative_speed(self):
        for kind in profiles.ACKERMANN:
            cfg = load_config(profiles.CONFIG / 'car.toml') if kind == 'car' else profiles.load(kind)
            radars = [s for s in cfg['sensors'] if s['kind'] == 'mmwave']
            self.assertEqual(len(radars), 2 if kind == 'car' else 4)
            for spec in radars:
                with self.subTest(kind=kind, radar=spec['name']):
                    self.assertEqual(spec['velocity_limit'], 65.)
                    model = RadarModel(dict(spec, noise_std=0.))
                    model.process([(20., 0., 0.)], 0)
                    row = model.process([(14., 0., 0.)], 100_000_000)[0]
                    self.assertAlmostEqual(row[6], -60.)

    def test_straight_acceleration_stop_and_reverse(self):
        self.advance(80., 0., 1111)
        self.assertAlmostEqual(self.ctrl.output, 1111 * 1.35 / 50)
        self.advance(80., 0., 200)
        self.assertAlmostEqual(self.v, 30.)
        self.assertAlmostEqual(self.ctrl.target.wheel_rl, 30. / RADIUS)
        self.advance(-80., 0., 681)
        self.assertAlmostEqual(self.ctrl.output, 30. - 681 * 2.2 / 50)
        self.advance(-80., 0., 1)
        self.assertEqual(self.ctrl.output, 0.)
        self.assertGreater(self.v, .02)
        self.advance(-80., 0., 1)
        self.assertEqual(self.ctrl.output, 0.)
        self.advance(-80., 0., 250)
        self.assertAlmostEqual(self.v, -3.)
        self.advance(0., 1., 100)
        self.assertEqual(self.ctrl.target, Target())
        self.assertEqual(self.ctrl.integral, 0.)

    def test_high_speed_steering_and_change_of_direction(self):
        for kind in profiles.ACKERMANN:
            with self.subTest(kind=kind):
                self.use(kind)
                reverse = self.spec['max_reverse']
                self.advance(50., 1.5, 1400)
                self.assertAlmostEqual(self.v, 30.)
                self.assertAlmostEqual(self.w, .1)
                self.assertAlmostEqual(self.v / self.w, 300.)
                self.advance(30., -1.5, 1)
                self.assertGreater(self.ctrl.angle, 0.)  # 第一个周期不会直接从左满舵跳到右满舵
                self.advance(30., -1.5, 200)
                self.assertAlmostEqual(self.w, -.1)
                self.advance(-50., 1.5, 1000)
                self.assertAlmostEqual(self.v, -reverse)
                self.assertAlmostEqual(self.w, 3. / reverse)
                self.assertLess(self.ctrl.target.steer_left, 0.)

    def test_feedback_and_pi_can_each_determine_radius(self):
        self.v = 30.
        c = self.ctrl
        for i in range(100):
            t = i / 50
            c.command(1., 1., t)
            c.feedback(self.v, 0., t, t)
            self.assertLessEqual(abs(math.tan(c.angle) / L) * self.v**2, 3. + 1e-9)
        self.assertEqual(c.output, 0.)
        self.assertEqual(c.integral, 0.)
        c.reset()
        for i in range(300):
            t = i / 50
            c.command(5., 1.5, t)
            c.feedback(0., 0., t, t)
            self.assertLessEqual(abs(math.tan(c.angle) / L) * c.output**2, 3. + 1e-9)
        self.assertGreater(c.output, c.speed)
        self.assertLessEqual(c.integral, .30)

    def test_slow_steering_delays_acceleration(self):
        self.ctrl = Controller(dict(BODY, steer_rate=.10, max_angular=.75, speed_kp=0., speed_ki=0.))
        self.advance(1., 1., 400)
        self.assertAlmostEqual(math.tan(self.ctrl.angle) / L, KMAX)
        self.advance(30., 0., 100)
        self.assertLess(self.ctrl.output, 1. + 2 * BODY['max_acceleration'])
        self.advance(30., 0., 1500)
        self.assertAlmostEqual(self.v, 30.)

    def test_wheel_limits_include_free_front_wheels(self):
        for kind in profiles.ACKERMANN:
            with self.subTest(kind=kind):
                self.use(kind)
                c = self.ctrl
                p = dict(c.p, max_angular=100., max_lateral_acceleration=1000.)
                self.assertAlmostEqual(curvature_limit(0., p), c.kmax)
                k = curvature_limit(30., p)
                self.assertAlmostEqual(30. * math.hypot(1. + c.half * k, c.length * k) / c.radius,
                                       self.spec['wheel_speed'])
                self.assertAlmostEqual(speed_limit(k, p), 30.)
                p['max_wheel_speed'] = 30. / c.radius
                self.assertAlmostEqual(curvature_limit(30., p), 0.)
                self.ctrl = Controller(p)
                self.advance(30., 60., 1400)
                self.assertAlmostEqual(self.v, 30.)
                self.assertAlmostEqual(self.w, 0.)

    def test_timeout_at_cruise_is_immediate(self):
        self.advance(30., .1, 1200)
        c = self.ctrl
        self.assertEqual(c.tick(c.last_odom_wall + .41), Target())
        self.assertIsNone(c.request)
        self.assertEqual((c.integral, c.speed, c.output, c.angle), (0., 0., 0., 0.))

    def test_late_command_cannot_mask_timeout(self):
        self.advance(30., .1, 100)
        c = self.ctrl
        now = c.request[2] + BODY['command_timeout']
        c.command(30., .1, now)
        self.assertEqual(c.target, Target())
        self.assertEqual(c.output, 0.)
        c.command(30., .1, now - .1)
        self.assertIsNone(c.request)

    def test_legacy_and_unreachable_settings(self):
        for function in (speed_limit, curvature_limit):
            with self.assertRaises(ValueError):
                function(math.nan, BODY)
        old = dict(max_linear=2., max_wheel_speed=26.)
        self.assertEqual(Controller(old).p, validate({'vehicle': old})['vehicle'])
        self.assertEqual(Controller(old).p['max_reverse'], 2.)
        self.assertNotIn('max_reverse', old)
        for kind, speed, wheel in [('sedan', 15., 52.), ('offroad', 10., 32.)]:
            p = profiles.motion(kind)
            del p['max_lateral_acceleration'], p['max_reverse']
            p.update(max_linear=speed, max_wheel_speed=wheel)
            self.assertEqual(Controller(p).p['max_reverse'], speed)
            with self.assertRaisesRegex(ValueError, 'max_wheel_speed'):
                Controller(dict(p, max_linear=30.))
            with self.assertRaisesRegex(ValueError, 'max_wheel_speed'):
                Controller(dict(p, max_wheel_speed=road.SPECS[kind]['wheel_speed'] + .1))
            with self.assertRaisesRegex(ValueError, 'steer_rate'):
                Controller(dict(p, steer_rate=road.SPECS[kind]['steer_rate'] + .1))
        for key in BODY:
            for value in (math.inf, math.nan, -1., False, 10**400):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    validate({'vehicle': {key: value}})
        for invalid in (dict(max_reverse=0.), dict(max_linear=30., max_wheel_speed=26.),
                        dict(max_wheel_speed=car.WHEEL_SPEED_LIMIT + 1.),
                        dict(steer_rate=car.STEER_SPEED_LIMIT + .1),
                        dict(max_lateral_acceleration=0.), dict(max_reverse=32.)):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                Controller(invalid)


if __name__ == '__main__':
    unittest.main()

"""控制器离线测试，理想运动学对象仅用于检查符号与闭环响应。"""
import math
import unittest

from fleet.controller import Controller, Target, distribute, KMAX, L, TRACK, RADIUS
from fleet.sensors import BODY, validate
from fleet.radar import RadarModel
from fleet.bridge import interfaces


class TestCar(unittest.TestCase):
    def test_straight(self):
        for direction in (-1., 1.):
            self.assertEqual(distribute(direction * RADIUS, 0., BODY['max_wheel_speed']),
                             Target(0, 0, direction, direction))

    def test_common_center(self):
        for k in (.05, .4, -.2, KMAX, -KMAX):
            x = distribute(1., k, BODY['max_wheel_speed'])
            self.assertAlmostEqual(L/math.tan(x.steer_left)+TRACK/2, 1/k)
            self.assertAlmostEqual(L/math.tan(x.steer_right)-TRACK/2, 1/k)
            self.assertAlmostEqual((x.wheel_rr-x.wheel_rl)*RADIUS / TRACK, k)
            self.assertAlmostEqual((x.wheel_rr+x.wheel_rl)*RADIUS / 2, 1.)

    def test_turn_limits(self):
        for v in (-1e6, 1e6):
            for sign in (-1., 1.):
                t = distribute(v, sign*30, BODY['max_wheel_speed'])
                self.assertAlmostEqual(max(abs(t.steer_left), abs(t.steer_right)), .58)
                self.assertAlmostEqual(max(abs(t.wheel_rl), abs(t.wheel_rr)), BODY['max_wheel_speed'])
                self.assertAlmostEqual((t.wheel_rr-t.wheel_rl)/(t.wheel_rr+t.wheel_rl), sign*KMAX*TRACK/2)
        self.assertAlmostEqual(1/KMAX, 1.378954019, places=6)

    def test_no_spin_and_invalid_input(self):
        ctrl = Controller(BODY)
        ctrl.command(0, 1., 1.)
        self.assertEqual(ctrl.feedback(0, 0, 1., 1.), Target())
        ctrl.command(float('nan'), .2, 1.02)
        self.assertEqual(ctrl.feedback(0, 0, 1.02, 1.02), Target())
        ctrl.command(1., .2, 1.04)
        self.assertEqual(ctrl.feedback(0, float('inf'), 1.04, 1.04), Target())

    def test_timeout_and_rewind(self):
        for event in ('stale', 'gap', 'paused', 'rewind'):
            c = Controller(BODY)
            c.command(1, .3, 1.)
            self.assertEqual(c.tick(1.), Target())
            self.assertGreater(c.feedback(0, 0, 2., 1.).wheel_rr, 0.)
            if event == 'stale':
                c.feedback(.3, .02, 2.3, 1.3)
                out = c.tick(1.501)
            elif event == 'gap':
                c.command(1, .3, 1.41)
                out = c.feedback(.2, .02, 2.2, 1.41)
            elif event == 'paused':
                out = c.feedback(.1, 0, 2., 1.41)
            else:
                out = c.feedback(.1, 0, 1., 1.02)
            self.assertEqual(out, Target())
            self.assertIsNone(c.request)

    def test_reverse_stops_first(self):
        c = Controller(BODY)
        history=[]
        for i in range(200):
            c.command(1 if i < 75 else -1, .2, i/50)
            c.feedback(c.speed, 0, i/50, i/50)
            history.append(c.speed)
        self.assertIn(0., history[75:])
        self.assertAlmostEqual(history[-1], -1.)
        self.assertLess(c.target.steer_right, 0)

    def test_rate_limits(self):
        c = Controller(BODY)
        for i in range(100):
            t, v0, a0 = i/50, c.speed, c.angle
            c.command(2., 1.5, t)
            c.feedback(0, 0, t, t)
            self.assertLessEqual(abs(c.speed - v0), BODY['max_acceleration']/50 + 1e-10)
            self.assertLessEqual(abs(c.angle - a0), BODY['steer_rate']/50 + 1e-10)
            self.assertLessEqual(abs(c.integral), .30)

    def test_tracking(self):
        # 一阶速度滞后 + 差速几何反馈。只测试分配与反馈，不模拟接触或打滑。
        for ref, yaw in ((1., 0.), (1., .4), (1., -.35), (-.8, .32)):
            c, v, w = Controller(BODY), 0., 0.
            for i in range(650):
                t = i/50
                if i % 5 == 0:
                    c.command(ref, yaw, t)
                x = c.feedback(v, w, t, t)
                v += .2*((x.wheel_rl+x.wheel_rr)*RADIUS/2 - v)
                w += .2*((x.wheel_rr-x.wheel_rl)*RADIUS/TRACK - w)
            self.assertAlmostEqual(v, ref, delta=.005)
            self.assertAlmostEqual(w, yaw, delta=.005)


class TestDevices(unittest.TestCase):
    def test_radar(self):
        radar = RadarModel({'noise_std':0.})
        first = radar.process([(10.,0,0)], 0)
        self.assertTrue(math.isnan(first[0][6]))
        second = radar.process([(9.9,0,0)], 100_000_000)
        self.assertAlmostEqual(second[0][6], -1.)

    def test_reject_invalid(self):
        d = dict(kind='depth',name='d',xyz=[1,0,0])
        for cfg in ({'vehicle':{'max_linear':0}}, {'sensors':[d,d]},
                    {'sensors':[dict(d, xyz=[1,0])]}, {'sensors':[dict(d,width=0)]}):
            with self.assertRaises(ValueError):
                validate(cfg)

    def test_multilayer(self):
        cfg = validate({'sensors':[dict(kind='lidar',name='test',xyz=[.5,0,1],
                                             vertical_samples=16,vertical_fov_deg=32)]})
        _, outputs = interfaces(cfg)
        topics = {s['topic'] for s in outputs}
        self.assertIn('/car/test/points', topics)
        self.assertNotIn('/car/test/scan', topics)

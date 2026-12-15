"""差速指令的时钟、看门狗和旧配置兼容性。"""
import math
import unittest

from qinglan_rover.controller import RoverController


class RoverControllerTest(unittest.TestCase):
    def setUp(self):
        self.ctrl = RoverController(dict(max_linear=1.5, max_angular=2.2, command_timeout=.5))

    def test_old_speed_limit_and_in_place_turn(self):
        # 旧版参数不带倒车上限。1.5 m/s 下侧向加速度上限将偏航角速度约束至 2 rad/s。
        for v, w, expected in [(5., -3., (1.5, -2.)), (-2., 5., (-1.5, 2.)),
                               (0., .8, (0., .8)), (-.6, -.3, (-.6, -.3))]:
            with self.subTest(linear=v, angular=w):
                self.ctrl.reset()
                for i in range(12):
                    t = i / 10
                    self.ctrl.command(v, w, t)
                    actual = self.ctrl.sample(t)
                self.assertEqual(actual, expected)

    def test_timeout_boundary_and_reset(self):
        self.assertEqual(self.ctrl.sample(9.), (0., 0.))
        self.ctrl.command(1., .5, 10.)
        self.assertEqual(self.ctrl.sample(10., 2.), (0., 0.))
        moving = self.ctrl.sample(10.1, 2.2)
        self.assertAlmostEqual(moving[0], .3)
        # 暂停时不得用墙钟继续加速，但墙钟恰满超时值就应停车。
        self.assertEqual(self.ctrl.sample(10.499, 2.2), moving)
        self.assertEqual(self.ctrl.sample(10.5, 2.2), (0., 0.))
        self.assertEqual(self.ctrl.sample(10.6, 2.3), (0., 0.))
        self.ctrl.command(.5, 0., 11.)
        self.ctrl.reset()
        self.assertEqual(self.ctrl.sample(11.01), (0., 0.))

    def test_invalid_input_clears_both_axes(self):
        for bad in (math.nan, math.inf, -math.inf):
            for v, w, wall in ((bad, .2, 10.1), (1., bad, 10.1), (.5, .6, bad)):
                self.ctrl.command(1., .2, 10.)
                self.ctrl.sample(10., 2.)
                self.assertGreater(self.ctrl.sample(10.05, 2.1)[0], 0.)
                self.ctrl.command(v, w, wall)
                self.assertEqual(self.ctrl.sample(10.2, 2.2), (0., 0.))

    def test_time_rewind_and_invalid_clock_do_not_replay(self):
        for wall, sim in ((10.1, 0.), (9.99, 2.3), (math.nan, 2.), (10.1, math.inf)):
            self.ctrl.command(1., .2, 10.)
            self.ctrl.sample(10., 2.)
            self.assertGreater(self.ctrl.sample(10.05, 2.1)[0], 0.)
            self.assertEqual(self.ctrl.sample(wall, sim), (0., 0.))
            self.assertEqual(self.ctrl.sample(10.2, 2.4), (0., 0.))

    def test_late_new_command_restarts_even_if_no_timer_ran(self):
        self.ctrl.command(1.5, 0., 1.)
        self.ctrl.sample(1., 100.)
        self.assertGreater(self.ctrl.sample(1.1, 100.1)[0], 0.)
        self.ctrl.command(1.5, 0., 1.5)
        self.assertEqual(self.ctrl.sample(1.5, 150.), (0., 0.))
        self.assertAlmostEqual(self.ctrl.sample(1.6, 150.04)[0], .06)

    def test_ros_hot_start_and_watchdog_before_clock(self):
        self.ctrl.command(1.5, 0., 1.)
        self.assertEqual(self.ctrl.sample(1., 0., ros_clock=True), (0., 0.))
        self.assertEqual(self.ctrl.sample(1.04, 800., ros_clock=True), (0., 0.))
        self.assertAlmostEqual(self.ctrl.sample(1.08, 800.04, ros_clock=True)[0], .06)
        # 仿真时钟回到 0 时清除运动状态和旧指令。
        self.assertEqual(self.ctrl.sample(1.12, 0., ros_clock=True), (0., 0.))
        self.ctrl.command(1.5, 0., 2.)
        self.assertEqual(self.ctrl.sample(2.5, 0., ros_clock=True), (0., 0.))
        self.assertIsNone(self.ctrl.last)

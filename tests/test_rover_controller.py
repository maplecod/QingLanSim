"""不用 ROS 消息或模拟器即可验证的差速车指令契约。"""
import math
import unittest

from qinglan_rover.controller import RoverController


class RoverControllerTest(unittest.TestCase):
    def setUp(self):
        self.ctrl = RoverController(dict(max_linear=1.5, max_angular=2.2, command_timeout=.5))

    def test_limits_and_in_place_turn(self):
        for v, w, expected in [(5., -3., (1.5, -2.2)), (-2., 5., (-1.5, 2.2)),
                               (0., .8, (0., .8)), (-.6, -.3, (-.6, -.3))]:
            with self.subTest(linear=v, angular=w):
                self.ctrl.command(v, w, 10.)
                self.assertEqual(self.ctrl.sample(10.), expected)

    def test_timeout_boundary_and_reset(self):
        self.assertEqual(self.ctrl.sample(9.), (0., 0.))
        self.ctrl.command(1., .5, 10.)
        self.assertEqual(self.ctrl.sample(9.99), (0., 0.))
        self.assertEqual(self.ctrl.sample(10.499), (1., .5))
        self.assertEqual(self.ctrl.sample(10.5), (0., 0.))
        self.ctrl.command(.5, 0., 11.)
        self.ctrl.reset()
        self.assertEqual(self.ctrl.sample(11.01), (0., 0.))

    def test_invalid_input_clears_both_axes(self):
        for bad in (math.nan, math.inf, -math.inf):
            for v, w in ((bad, .2), (1., bad)):
                self.ctrl.command(1., .2, 10.)
                self.ctrl.command(v, w, 10.1)
                self.assertEqual(self.ctrl.sample(10.2), (0., 0.))

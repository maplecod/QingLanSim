"""验证位姿数学可以独立使用，同时保留原来的调用入口。"""
import math
import unittest

from qinglan_frames import gazebo, geometry, publisher


class FrameGeometry(unittest.TestCase):
    def test_original_imports(self):
        for name in ('IDENTITY', 'checked_pose', 'from_spawn', 'in_map',
                     'map_to_odom', 'quaternion_product', 'rotate'):
            self.assertIs(getattr(publisher, name), getattr(geometry, name))
        self.assertIs(gazebo.interpolate, geometry.interpolate)

    def test_interpolation_across_yaw_wrap(self):
        # 航向跨过 ±180° 应走短弧，不能转回正东。
        a = geometry.from_spawn((0, 16, 1, 179))
        b = geometry.from_spawn((2, 20, 3, -179))
        mid = geometry.interpolate(a, b, .5)
        self.assertEqual(mid[:3], (1, 18, 2))
        self.assertAlmostEqual(math.hypot(*mid[3:]), 1.)
        self.assertAlmostEqual(geometry.rotate(mid[3:], (1, 0, 0))[0], -1.)

    def test_map_offset_and_invalid_orientation(self):
        pose = geometry.from_spawn((0, 18, .015, 90))
        self.assertEqual(geometry.in_map((1500, 0, 0), pose), (1500, 18, .015, *pose[3:]))
        for bad in ((0, 0, 0, 0), (0, 0, 0, math.nan)):
            with self.assertRaises(ValueError):
                geometry.checked_pose((*pose[:3], *bad))

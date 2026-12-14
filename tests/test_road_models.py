"""全尺寸车辆的装配尺寸、机械限位及转向净空。无需 ROS 或图形设备。"""
import math
import unittest

from fleet.road import SPECS, build
from tools.preview import geometry, bounds, matrix, pose


def limits(link, tag):
    transform = matrix(pose(link))
    for part in link.findall(tag):
        yield tuple(bounds(geometry(link.get('name'), 0, transform, part)))


class TestRoadModels(unittest.TestCase):
    def test_standalone_geometry_and_inertia(self):
        for kind, extent, mass in (('sedan', (4.76, 2.11, 1.45), 1640.),
                                   ('offroad', (4.85, 2.22, 1.94), 2380.)):
            model = build(kind)
            self.assertEqual(model.get('name'), 'ql_' + kind)
            self.assertFalse(model.findall('.//plugin') or model.findall('.//sensor'))
            self.assertEqual(len(model.findall('link')), 7)
            total, parts = 0., []
            for link in model.findall('link'):
                total += float(link.findtext('inertial/mass'))
                inertia = [float(link.findtext('inertial/inertia/i' + c + c)) for c in 'xyz']
                self.assertGreater(min(inertia), 0.)
                self.assertLess(2 * max(inertia), sum(inertia))
                parts.extend(limits(link, 'visual'))
                names = [p.get('name') for p in link if p.get('name')]
                self.assertEqual(len(set(names)), len(names))
            self.assertAlmostEqual(total, mass)
            for target, edges in zip(extent, zip(*parts)):
                self.assertAlmostEqual(max(b for _, b in edges) - min(a for a, _ in edges),
                                       target, places=5)
        with self.assertRaises(ValueError):
            build('car')

    def test_axles_and_limits(self):
        for kind, s in SPECS.items():
            model = build(kind)
            joints = {j.get('name'): j for j in model.findall('joint')}
            self.assertEqual(set(joints), {'steer_left', 'steer_right', 'wheel_fl', 'wheel_fr',
                                           'wheel_rl', 'wheel_rr'})
            for name, joint in joints.items():
                steer = name.startswith('steer_')
                self.assertEqual(joint.findtext('axis/xyz'), '0 0 1' if steer else '0 1 0')
                low, high, effort, speed = (float(joint.findtext('axis/limit/' + k))
                                            for k in ('lower', 'upper', 'effort', 'velocity'))
                self.assertGreater(effort, 0)
                self.assertGreater(speed, 0)
                if steer:
                    self.assertEqual((-low, high), (s['steer_limit'], s['steer_limit']))
                    continue
                front, left = name[-2] == 'f', name[-1] == 'l'
                parent = 'knuckle_' + ('left' if left else 'right') if front else 'base_link'
                self.assertEqual(joint.findtext('parent'), parent)
                tire = model.find("link[@name='" + joint.findtext('child') + "']")
                x, y, z = pose(tire)[:3]
                self.assertEqual((x, y, z), (s['wheelbase'] if front else 0.,
                                              s['track'] * (.5 if left else -.5), s['radius']))
                self.assertAlmostEqual(next(limits(tire, 'collision'))[2][0], 0., places=7)
                if front:
                    self.assertEqual(pose(tire), pose(model.find("link[@name='" + parent + "']")))

    def test_full_steering_sweep(self):
        # 任一轴上存在正间隙即可判定不相交。扫描整个转向角范围，覆盖极限姿态。
        for kind, s in SPECS.items():
            body = build(kind).find("link[@name='base_link']")
            boxes = list(limits(body, 'collision'))
            self.assertAlmostEqual(min(item[2][0] for item in boxes), s['clearance'])
            radius, width = s['radius'], s['tire_width']
            for step in range(101):
                angle = s['steer_limit'] * (step / 50. - 1)
                c, d = abs(math.cos(angle)), abs(math.sin(angle))
                dx, dy = radius*c + width*d/2, radius*d + width*c/2
                for side in (1, -1):
                    x, y = s['wheelbase'], s['track'] * side / 2
                    tire = ((x-dx, x+dx), (y-dy, y+dy), (0., 2*radius))
                    for part in boxes:
                        self.assertTrue(any(a > hi or b < lo for (a,b), (lo,hi) in zip(tire, part)),
                                        (kind, angle, part))

    def test_sensor_clearance(self):
        # 按原装配置检查感知中心向外的视线，避免被保险杠、镜壳或行李架遮挡。
        from fleet.profiles import load
        for kind in SPECS:
            model = build(kind)
            parts = [part for link in model.findall('link') for part in limits(link, 'visual')]
            sensors = load(kind)['sensors']
            for s in sensors:
                x, y, z = s['xyz']
                if s['kind'] == 'lidar':
                    self.assertGreater(z, max(p[2][1] for p in parts))
                    continue
                direction = matrix([x, y, z, *s['rpy']])
                for shape in parts:
                    entry, exit_ = 0., math.inf
                    for row, (lo, hi) in zip(direction, shape):
                        v, origin = row[0], row[3]
                        if abs(v) < 1e-10:
                            if not lo <= origin <= hi:
                                exit_ = -1.
                                break
                        else:
                            a, b = sorted(((lo-origin)/v, (hi-origin)/v))
                            entry, exit_ = max(entry, a), min(exit_, b)
                    self.assertLess(exit_, entry, (kind, s['name'], shape))

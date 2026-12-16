"""检查动态桥接、上电归零、地图对齐和保存恢复。使用真实装配与模拟 ROS 消息。"""
from contextlib import redirect_stdout
from io import StringIO
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

import numpy as np

from qinglan_frames.gazebo import GazeboFrames, body_twist, read_odom
from qinglan_frames.geometry import compose_pose, from_spawn, relative_pose
import run
if __package__:
    from .test_map_interface import MockNode, pose_msg, sample, transform_msg
else:
    from test_map_interface import MockNode, pose_msg, sample, transform_msg


GROUND = ('rover', 'car', 'sedan', 'offroad', 'humanoid', 'quadruped')
ZERO = (0., 0., 0., 0., 0., 0., 1.)


def message(ms, x=20., y=18., z=.015, yaw=90.):
    msg = sample(ms * 1_000_000, x, y, z, yaw)
    msg.twist = NS(twist=NS(linear=NS(x=.5, y=.1, z=.2), angular=NS(x=.01, y=.02, z=.3)))
    return msg


def frames(kinds, path=None, *, clear=True, tf=True):
    node = MockNode()
    node.get_logger = Mock()
    modules = {'geometry_msgs.msg': NS(PoseStamped=pose_msg, TransformStamped=transform_msg),
               'nav_msgs.msg': NS(Odometry=object), 'rclpy.qos': NS(qos_profile_sensor_data=object()),
               'tf2_msgs.msg': NS(TFMessage=NS), 'rosgraph_msgs.msg': NS(Clock=object)}
    env = dict(QL_ODOM_STATE=str(path or ''), QL_RESET_ODOM='1' if clear else '0')
    data = dict(scene='cave', agents={k: {} for k in kinds}, broadcast_tf=tf,
                fixed=False, local_odometry=True)
    with patch.dict(sys.modules, modules), patch.dict(os.environ, env):
        frontend = GazeboFrames(node, data)
    return frontend, node


def transforms(node):
    return [t for batch in node.sent['/tf'] for t in batch.transforms]


class LifecycleOdometry(unittest.TestCase):
    def test_relative_pose_3d(self):
        # 含俯仰、横滚与偏航的初始姿态，验证坐标变换能双向还原。
        start = (12., 8., 3., .5, -.5, .5, .5)
        local = (1., 2., -3., math.sin(.6), 0., 0., math.cos(.6))
        np.testing.assert_allclose(relative_pose(start, compose_pose(start, local)), local, atol=1e-12)
        np.testing.assert_allclose(relative_pose(start, start), ZERO, atol=1e-12)

    def test_dynamic_bridge(self):
        with tempfile.TemporaryDirectory() as tmp:
            for kind in (*GROUND, 'quad', 'plane', 'dock'):
                with self.subTest(kind=kind), redirect_stdout(StringIO()):
                    dst = Path(tmp) / kind
                    self.assertEqual(run.main([kind, '--generate-only', str(dst)]), 0)
                    data = json.loads((dst / 'coordinates.json').read_text(encoding='utf8'))
                    self.assertTrue(data['local_odometry'])
                    yaml = (dst / 'bridge.yaml').read_text(encoding='utf8')
                    ros = [json.loads(row.split(': ', 1)[1]) for row in yaml.splitlines()
                           if row.startswith('- ros_topic_name: ')]
                    self.assertEqual(len(set(ros)), len(ros))
                    self.assertNotIn('/tf', ros)
                    for agent in data['agents']:
                        self.assertIn(f'/{agent}/sim_odom', ros)
                        self.assertNotIn(f'/{agent}/odom', ros)
                    if kind == 'rover':
                        self.assertIn('/rover/wheel_odom', ros)
                    if kind in ('humanoid', 'quadruped'):
                        self.assertIn(f'/{kind}/joint_states', ros)
                    plugins = ET.parse(dst / 'sim.sdf').findall(
                        "world/model/plugin[@name='gz::sim::systems::OdometryPublisher']")
                    self.assertEqual(len(plugins), len(data['agents']))
                    self.assertTrue(all(p.findtext('odom_frame') == 'world' for p in plugins))

    def test_ground_zero_and_feedback(self):
        for kind in GROUND:
            with self.subTest(kind=kind):
                _, node = frames([kind])
                topic = f'/{kind}/odom'
                self.assertNotIn(topic, node.sub)
                origin = message(20)
                update = message(40, y=21., z=.115)
                for msg in (origin, update):
                    node.sub[f'/{kind}/sim_odom'](msg)
                    if kind == 'rover':
                        node.sub['/rover/wheel_odom'](msg)
                first, second = node.sent[topic]
                np.testing.assert_allclose(read_odom(first), ZERO, atol=1e-10)
                np.testing.assert_allclose(read_odom(second)[:3], (3., 0., .1), atol=1e-10)
                self.assertEqual(body_twist(second), body_twist(update))
                self.assertEqual((first.header.frame_id, first.child_frame_id), ('odom', 'base_link'))
                truth = node.sent[f'/{kind}/map_pose'][-1].pose.position
                self.assertEqual((truth.x, truth.y), (1520., 21.))
                tree = transforms(node)
                self.assertEqual([t.child_frame_id for t in tree], ['base_link', 'odom'] * 2)
                self.assertAlmostEqual(tree[1].transform.translation.x, 1520.)
                self.assertAlmostEqual(tree[1].transform.translation.y, 18.)
                self.assertAlmostEqual(tree[2].transform.translation.x, 3.)
                # 仿真时钟回退，不能以上一轮的位置继续累计。
                node.sub['/rover/wheel_odom' if kind == 'rover' else f'/{kind}/sim_odom'](message(0, x=34.))
                np.testing.assert_allclose(read_odom(node.sent[topic][-1]), ZERO, atol=1e-10)

    def test_rover_never_substitutes_truth(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'state.json'
            frontend, node = frames(['rover'], path, tf=False)
            for t, truth, wheel in ((10, 15., 2.), (30, 16., 3.5)):
                node.sub['/rover/wheel_odom'](message(t, x=wheel, y=0., z=0., yaw=0.))
                node.sub['/rover/sim_odom'](message(t, y=truth))
            frontend.close()
            record = json.loads(path.read_text(encoding='utf8'))['rover']
            self.assertEqual(record['odom'][0], 1.5)
            self.assertEqual(record['world'][1], 16.)
            self.assertEqual([t.child_frame_id for t in transforms(node)], ['base_link'] * 2)
            self.assertEqual(node.sent['/rover/map_pose'][-1].pose.position.y, 16.)

    def test_pause_flush_and_zero_wait_for_matched_frames(self):
        with tempfile.TemporaryDirectory() as tmp, patch('qinglan_frames.gazebo.time.monotonic') as now:
            path = Path(tmp) / 'state.json'
            frontend, node = frames(['rover'], path)
            for tick, x in ((0, 8.), (20, 9.)):
                now.return_value = tick / 1000.
                node.sub['/rover/sim_odom'](message(tick, x=x))
                node.sub['/rover/wheel_odom'](message(tick, x=x, yaw=0.))
            self.assertEqual(json.loads(path.read_text())['rover']['odom'][0], 0.)
            # 物理暂停，仿真时间停在 20 ms。墙钟仍能触发最后一帧落盘。
            now.return_value = .15
            frontend.session.flush_due()
            self.assertEqual(json.loads(path.read_text())['rover']['odom'][0], 1.)
            Path(str(path) + '.zero').touch()
            node.sub['/rover/sim_odom'](message(40, x=9.))
            self.assertFalse(path.exists())
            node.sub['/rover/wheel_odom'](message(40, x=9., yaw=0.))
            self.assertEqual(json.loads(path.read_text())['rover']['odom'][0], 0.)

    def test_resume_zero_and_shutdown(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'pose.json'
            frontend, node = frames(['car'], path)
            node.sub['/car/sim_odom'](message(10))
            node.sub['/car/sim_odom'](message(20, y=20., yaw=180.))
            frontend.close()
            prior = json.loads(path.read_text(encoding='utf8'))['car']
            self.assertAlmostEqual(prior['odom'][0], 2.)
            self.assertEqual(prior['twist'], list(body_twist(message(0))))
            frontend, node = frames(['car'], path, clear=False)
            node.sub['/car/sim_odom'](message(0, x=50., yaw=180.))
            np.testing.assert_allclose(read_odom(node.sent['/car/odom'][0]), prior['odom'], atol=1e-12)
            node.sub['/car/sim_odom'](message(30, x=49., yaw=180.))
            np.testing.assert_allclose(read_odom(node.sent['/car/odom'][-1])[:3], (2., 1., 0.), atol=1e-12)
            zero = Path(str(path) + '.zero')
            zero.touch()
            bad = message(40)
            bad.twist.twist.linear.x = math.nan
            node.sub['/car/sim_odom'](bad)
            self.assertTrue(zero.exists())
            node.sub['/car/sim_odom'](message(60, x=49., yaw=180.))
            self.assertFalse(zero.exists())
            np.testing.assert_allclose(read_odom(node.sent['/car/odom'][-1]), ZERO, atol=1e-12)
            self.assertEqual(node.sent['/car/map_pose'][-1].pose.position.x, 1549.)
            node.sub['/car/sim_odom'](message(90, x=46., yaw=180.))
            frontend.close()
            _, reboot = frames(['car'], path)
            reboot.sub['/car/sim_odom'](message(25))
            np.testing.assert_allclose(read_odom(reboot.sent['/car/odom'][0]), ZERO, atol=1e-12)

    def test_aircraft_comparison_and_dock(self):
        for kinds in (('quad',), ('plane',), ('car', 'quad')):
            with self.subTest(kinds=kinds), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / 'snapshot'
                frontend, node = frames(kinds, path)
                for i, kind in enumerate(kinds):
                    node.sub[f'/{kind}/sim_odom'](message(5, x=7. + i, z=4.))
                    self.assertEqual(path.exists(), i == len(kinds)-1)
                aircraft = kinds[-1]
                self.assertNotIn(f'/{aircraft}/odom', node.sent)
                self.assertFalse(any(t.startswith('/fmu/') for t in node.sent))
                out = node.sent[f'/{aircraft}/sim_local_odom'][0]
                self.assertEqual(out.header.frame_id, f'ql_{aircraft}/sim_odom')
                np.testing.assert_allclose(read_odom(out), ZERO, atol=1e-12)
                body = [t for t in transforms(node) if t.child_frame_id == out.child_frame_id]
                self.assertEqual([t.header.frame_id for t in body], ['world'])
                frontend.close()
                self.assertEqual(set(json.loads(path.read_text(encoding='utf8'))), set(kinds))

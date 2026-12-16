"""不依赖 Kit、ROS 安装和显卡的会话测试，使用真实控制器和可记录的 PhysX 接口。"""
from contextlib import redirect_stderr, redirect_stdout
import copy
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from fleet.profiles import load
from isaac.driving import Driver, FlightOdom, LeggedDriver
from isaac.lifecycle import IsaacLifecycle
from isaac.sensing import Gate, Inertial, Sensors
from qinglan_frames.lifecycle import Session
import run_isaac as sim

if __package__:
    from .test_isaac_embodied import Rig
else:
    from test_isaac_embodied import Rig


class World:
    playing = True

    def pause(self):
        self.playing = False

    def play(self):
        self.playing = True

    def is_playing(self):
        return self.playing


class View:
    count = 1
    dof_names = ('j1', 'j2')

    def __init__(self, x):
        self.pose = np.array([[x, 2., .3]]), np.array([[.5, .5, .5, .5]])
        self.v = np.arange(6, dtype=float).reshape(1, 6)
        self.angles = np.array([[.2, .4]])
        self.rates = np.array([[.3, -.1]])

    def is_physics_handle_valid(self):
        return True

    def get_world_poses(self):
        return self.pose

    def get_velocities(self):
        return self.v

    def get_joint_positions(self):
        return self.angles

    def get_joint_velocities(self):
        return self.rates

    def set_world_poses(self, xyz, q):
        self.pose = xyz, q

    def set_velocities(self, value):
        self.v = value

    def set_joint_positions(self, value):
        self.angles = value

    def set_joint_velocities(self, value):
        self.rates = value


class IsaacControl(unittest.TestCase):
    def test_resume_keeps_odom_but_drops_commands(self):
        rig = Rig('sedan')
        rig.node.destroy_subscription = Mock()
        with patch.dict(sys.modules, rig.modules):
            driver = Driver(rig.stage, load('sedan'), rig.node)
            sensors = Mock()
            adapter = IsaacLifecycle(World(), [('sedan', [1, 4, .02, 90])], driver, sensors, None, None)
            adapter.power_on(True)
            adapter.resume()
            driver.tick(.02)
            origin = driver.origin
            old = rig.channels['/sedan/cmd_vel']
            msg = NS(linear=NS(x=2.), angular=NS(z=.1))
            old(msg)
            self.assertIsNotNone(driver.ctrl.request)
            adapter.pause()
            rig.node.destroy_subscription.assert_called_once_with(old)
            self.assertFalse(adapter.ready(False))
            self.assertFalse(adapter.world.playing)
            self.assertEqual(set(rig.velocities.values()), {0.})
            adapter.resume()
            old(msg)
            self.assertIsNone(driver.ctrl.request)
            self.assertEqual(origin, driver.origin)
            rig.channels['/sedan/cmd_vel'](msg)
            self.assertIsNotNone(driver.ctrl.request)
            adapter.world.pause()
            self.assertFalse(adapter.ready(True))
            self.assertIsNone(driver.ctrl.request)
            adapter.world.play()
            self.assertTrue(adapter.ready(True))
            adapter.pause()
            adapter.power_off()
            adapter.world.play()
            self.assertFalse(adapter.ready(False))
            self.assertFalse(adapter.world.playing)
            adapter.power_on(False)
            self.assertEqual(origin, driver.origin)
            adapter.zero_odom()
            self.assertIsNone(driver.origin)
            self.assertEqual(sensors.reset_history.call_count, 2)

    def test_stop_does_not_replay_leg_targets(self):
        rig = Rig('quadruped')
        rig.node.destroy_subscription = Mock()
        with patch.dict(sys.modules, rig.modules):
            driver = LeggedDriver(rig.stage, 'quadruped', rig.node)
            driver.tick(.02)
            joint = driver.table[-1]['name']
            old = rig.channels['/quadruped/joint_targets']
            msg = NS(name=[joint], position=[.5])
            old(msg)
            driver.suspend()
            driver.commands(True)
            old(msg)
            self.assertEqual(driver.targets[joint], 0.)
            driver.latch_positions(dict.fromkeys(driver.drives, .2))
            self.assertAlmostEqual(driver.targets[joint], .2)
            self.assertAlmostEqual(rig.positions[joint], math.degrees(.2))

    def test_dynamic_dock_joint_snapshot_and_reset(self):
        members = [('car', (10., 20., .015, 90.)), ('quad', (10., 20.36, .8, 90.))]
        driver = Mock(kind='car', base='/World/ql_car/', origin=((10., 20., .015), (1.,0.,0.,0.)))
        driver.mock_add_spec(['kind', 'base', 'origin', 'prev', 'hold', 'commands', 'suspend'])
        air = NS(kind='quad', origin=((13., 8., .8), (1.,0.,0.,0.)))
        adapter = IsaacLifecycle(World(), members, driver, None, None, air)
        ground, drone = View(14.), View(15.)
        with patch('isaac.lifecycle._open_view', side_effect=[ground, drone]) as new:
            data = json.loads(json.dumps(adapter.snapshot(), allow_nan=False))
        self.assertEqual([c.args[0] for c in new.call_args_list],
                         ['/World/ql_car/base_link', '/World/ql_quad/base_link'])
        for key, bad in [('velocities', [0.]), ('positions', [0., math.inf]),
                         ('joints', ['j2','j1']), ('pose', [0.]*7)]:
            record = copy.deepcopy(data)
            record['bodies']['quad'][key] = bad
            record['bodies']['car']['pose'][0] = 500.
            with self.assertRaises(ValueError):
                adapter.restore(record)
            self.assertEqual(ground.pose[0][0,0], 14.)
        adapter.reset()
        for (_, home), view in zip(members, [ground,drone]):
            np.testing.assert_allclose(view.pose[0], [home[:3]])
            np.testing.assert_allclose(view.pose[1], [[math.sqrt(.5),0.,0.,math.sqrt(.5)]])
            self.assertFalse(any(a.any() for a in (view.v, view.angles, view.rates)))
        self.assertIsNone(driver.origin)
        self.assertIsNone(air.origin)
        adapter.restore(data)
        self.assertEqual(driver.origin[0], (10.,20.,.015))
        self.assertEqual(air.origin[0], (13.,8.,.8))
        for view, x in ((ground, 14.), (drone, 15.)):
            np.testing.assert_allclose(view.pose[0], [[x, 2., .3]])
            np.testing.assert_allclose(view.pose[1], [[.5]*4])
            np.testing.assert_allclose(view.v, [np.arange(6)])
            np.testing.assert_allclose(view.angles, [[.2,.4]])
            np.testing.assert_allclose(view.rates, [[.3,-.1]])

    def test_isaac_session_reopen_and_manual_start(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            args = ['rover', '--power', 'manual', '--state-dir', tmp]
            o = sim.options(args)
            members = [('rover', (0.,0.,.015,0.))]
            a = IsaacLifecycle(World(), members, None, None, None, None)
            a.views['rover'] = View(17.)
            with Session(o, 'isaac', o.world, members) as session:
                session.start(a)
                self.assertFalse(a.ready(session.running))
                session.execute('on')
                self.assertTrue(a.ready(session.running))
                session.execute('pause')
                session.execute('resume')
                session.execute('off')
                self.assertFalse(a.ready(session.running))
                self.assertTrue(session.snapshot_file.exists())
            args[2] = 'restore'
            b = IsaacLifecycle(World(), members, None, None, None, None)
            b.views['rover'] = View(0.)
            with Session(sim.options(args), 'isaac', o.world, members) as session:
                session.start(b)
                self.assertTrue(b.ready(session.running))
                self.assertEqual(b.views['rover'].pose[0][0,0], 17.)
                session.execute('reset')
                self.assertTrue(b.ready(session.running))
                self.assertEqual(b.views['rover'].pose[0][0,0], 0.)

    def test_mirror_raw_pose_is_local_only(self):
        rig = Rig('plane')
        mirror = NS(seq=1)
        with patch.dict(sys.modules, rig.modules):
            air = FlightOdom('plane', rig.node)
            a = IsaacLifecycle(World(), [('plane', (0.,0.,0.,0.))], None, None, mirror, air)
            with patch('isaac.lifecycle.time.monotonic_ns', return_value=1000):
                a.resume()
            self.assertEqual(mirror.seq, 1000)
            s = math.sqrt(.5)
            air.publish(NS(sec=10, nanosec=0), (11.,22.,300.,0.,0.,s,s))
            air.publish(NS(sec=10, nanosec=20_000_000), (11.,23.,300.,0.,0.,s,s))
            self.assertIn('镜像', a.reset())
            air.publish(NS(sec=11, nanosec=0), (11.,40.,300.,0.,0.,s,s))
            msgs = rig.outputs['/plane/sim_local_odom']
            self.assertEqual([m.header.frame_id for m in msgs], ['ql_plane/sim_odom']*3)
            self.assertEqual([m.child_frame_id for m in msgs], ['ql_plane/base_link']*3)
            np.testing.assert_allclose([m.pose.pose.position.x for m in msgs], [0.,1.,0.])
            self.assertAlmostEqual(msgs[1].twist.twist.linear.x, 50.)
            with self.assertRaises(RuntimeError):
                a.snapshot()
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                sim.options(['plane','--power','restore'])

    def test_kit_loop_gates_controls_and_sensors(self):
        """真实 start 循环接入替身 Kit。关机和暂停帧只渲染窗口，不执行物理或收发 ROS。"""
        world = World()
        world.reset = Mock()
        world.current_time = 0.
        def step(render):
            self.assertTrue(render and world.is_playing())
            # 第二个运行帧模拟 Kit Stop + Play。之前的控制器历史已经因暂停而清除。
            world.current_time = 0. if world.step.call_count == 2 else world.current_time + .02
        world.step = Mock(side_effect=step)
        app, ros, node, sensors, rtx = (Mock() for _ in range(5))
        app.is_running.return_value = True
        ros.create_node.return_value = node
        driver = Mock(kind='sedan', base='/World/ql_sedan/', origin=None)
        usd = Mock()
        modules = {
            'isaacsim': NS(SimulationApp=Mock(return_value=app)),
            'isaacsim.core.api': NS(World=Mock(return_value=world)),
            'isaacsim.core.utils.stage': NS(open_stage=lambda _:True, is_stage_loading=lambda:False),
            'isaacsim.core.utils.extensions': NS(enable_extension=Mock()),
            'isaacsim.core.utils.viewports': NS(set_camera_view=Mock()),
            'carb': Mock(), 'omni': NS(usd=usd), 'omni.usd': usd, 'pxr': Mock(),
            'rclpy': ros, 'rclpy.qos': Mock(), 'rosgraph_msgs.msg': NS(Clock=NS),
            'builtin_interfaces.msg': NS(Time=NS),
        }
        actions = iter([None, 'on', 'pause', None, 'resume', 'off', None, 'reset'])
        def poll(session):
            action = next(actions)
            if action:
                session.execute(action)
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), \
                patch.object(sys, 'argv', ['run_isaac.py']), patch.dict(sys.modules, modules), \
                patch.object(Session, 'poll', poll), patch('isaac.driving.Driver',return_value=driver), \
                patch('isaac.sensing.Sensors',return_value=sensors), patch('isaac.rtx.Comparison',return_value=rtx), \
                patch('qinglan_frames.publisher.MapPublisher'), patch('isaac.lifecycle._open_view',return_value=View(4.)):
            opts = sim.options(['sedan','--headless','--ros','--rtx','all','--frames','8',
                                '--state-dir',tmp,'--power','manual'])
            sim.start(opts,'test.usda',[('sedan',[0.,0.,.015,0.])])
        self.assertEqual(world.step.call_count, 3)
        self.assertEqual(ros.spin_once.call_count, 3)
        self.assertEqual(node.create_publisher.return_value.publish.call_count, 3)
        self.assertEqual(driver.tick.call_count, 3)
        self.assertEqual(sensors.tick.call_count, 3)
        self.assertEqual(rtx.tick.call_count, 3)
        self.assertEqual(sensors.reset_history.call_count, 3)  # 上电、时间回退和复位
        self.assertEqual(world.reset.call_count, 1)

    def test_measurements_start_new_history(self):
        h = Inertial()
        h.push(1., (0.,0.,0.), (1.,0.,0.,0.))
        grp = Sensors.__new__(Sensors)
        grp.tf_gate = Gate(30.)
        grp.tf_gate.due(1.)
        grp.radar = Mock()
        grp.radars = {'a': object()}
        grp.heads = [(NS(kind='imu'),None,h,Gate(10.)),
                     (NS(kind='mmwave',path='a',spec={}),None,None,Gate(20.))]
        grp.reset_history()
        self.assertFalse(h.samples)
        self.assertTrue(grp.tf_gate.due(1.))
        self.assertIs(grp.radars['a'], grp.radar.RadarModel.return_value)

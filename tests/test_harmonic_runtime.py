"""以真实启动入口和本地控制会话驱动替代的 Gazebo 进程，复现长会话中的断电、恢复与复位。"""
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import run
from qinglan_frames.harmonic_runtime import HarmonicRuntime


def frame():
    return {'car': {'world': [15., 16., .01, 0., 0., .6, .8],
                    'odom': [4., 2., 0., 0., 0., 0., 1.],
                    'twist': [.2, 0., 0., 0., 0., 0.]}}


class HarmonicLifecycle(unittest.TestCase):
    def test_runtime_from_manual_to_restore(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            spawned, script = [], iter(('on', 'pause', 'resume', 'save', 'off', 'on',
                                        'pause', 'reset', 'restore', 'end'))
            world = Mock()

            def start(argv, **kw):
                proc = Mock()
                proc.poll.return_value = None
                spawned.append((argv, kw['env'], proc))
                return proc

            def stop(children):
                for _, proc, _ in children:
                    proc.poll.return_value = 0

            def active():
                return [args for args, _, p in spawned if p.poll() is None]

            def step(session):
                action = next(script)
                adapter = session.adapter
                if action == 'on':
                    self.assertFalse(session.powered)
                    self.assertEqual(len(active()), 1)
                    self.assertNotIn('-r', active()[0])
                if action in ('pause', 'save', 'off'):
                    adapter.state_file.write_text(json.dumps(frame()))
                if action == 'end':
                    self.assertEqual(len(active()), 5)
                    self.assertEqual(sum(args[:2] == ['gz', 'sim'] for args, _, _ in spawned), 1)
                    self.assertEqual(spawned[-1][1]['QL_RESET_ODOM'], '0')
                    self.assertEqual(json.loads(adapter.state_file.read_text()), frame())
                    self.assertTrue(session.running)
                    spawned[0][-1].poll.return_value = 0
                    return
                session.execute(action)
                if action == 'pause':
                    self.assertFalse(any('fleet.drive_node' in argv for argv in active()))
                if action in ('on', 'resume', 'reset'):
                    self.assertEqual(sum('fleet.drive_node' in argv for argv in active()), 1)
                if action == 'off':
                    self.assertEqual(len(active()), 1)
                if action == 'reset':
                    self.assertFalse(adapter.state_file.exists())
                    self.assertEqual(spawned[-1][1]['QL_RESET_ODOM'], '1')
                    self.assertTrue(session.running)

            with patch('run.os', wraps=os) as platform, patch('run.shutil.which', return_value='gz'), \
                    patch('run.bridge_command', return_value=['bridge']), \
                    patch('run.subprocess.Popen', side_effect=start), patch('run.stop', side_effect=stop), \
                    patch('run.time.sleep'), patch('qinglan_frames.harmonic.World', return_value=world), \
                    patch('qinglan_frames.lifecycle.Session.poll', step):
                platform.name, platform.environ, platform.pathsep = 'posix', os.environ, os.pathsep
                self.assertEqual(run.main(['car', '--power', 'manual', '--state-dir', tmp]), 0)
            self.assertFalse(active())
            world.set_pose.assert_called_once_with('ql_car', frame()['car']['world'])
            self.assertEqual(world.reset.call_count, 2)
            self.assertGreaterEqual(world.brake.call_count, 3)

    def test_bad_snapshot_does_not_touch_world(self):
        with tempfile.TemporaryDirectory() as tmp:
            world = Mock()
            adapter = HarmonicRuntime(world, 'car', 'ql_car', Path(tmp), Mock(), Mock(),
                                      running=True, odometry=True)
            for key, wrong in [('world', [0.] * 7), ('odom', [0.]*4),
                               ('twist', [0.]*5 + [float('nan')])]:
                bad = frame()
                bad['car'][key] = wrong
                with self.assertRaises(ValueError):
                    adapter.restore(bad)
            self.assertEqual(world.method_calls, [])
            adapter.power_on(False)
            adapter.zero_odom()
            self.assertTrue(adapter.marker.is_file())
            with self.assertRaises(RuntimeError):
                adapter.snapshot()
            self.assertEqual(world.method_calls, [])

    def test_flight_starts_only_after_clock_and_never_arms(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace = []
            world = Mock()
            world.resume.side_effect = lambda: trace.append('clock')
            adapter = HarmonicRuntime(world, 'quad', 'ql_quad', Path(tmp),
                                      lambda file, zero: trace.append('bridge'),
                                      lambda: trace.append('stop'), running=False, odometry=False,
                                      flight=lambda: trace.append('sitl'))
            adapter.pause()
            self.assertEqual(trace, [])
            adapter.power_on(True)
            adapter.resume()
            adapter.pause()
            adapter.resume()
            adapter.pause()
            adapter.power_off()
            self.assertEqual(trace, ['bridge', 'clock', 'sitl', 'clock', 'stop'])
            with self.assertRaises(RuntimeError):
                adapter.zero_odom()

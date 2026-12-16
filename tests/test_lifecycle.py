"""本地会话、配置覆盖、快照隔离和三个入口的共用约束，不依赖 ROS。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import time
import unittest
from unittest.mock import Mock, call

from qinglan_frames import lifecycle as life
import run
import run_isaac
from tools.ros_interfaces import ports_for


class LifecycleTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.args = SimpleNamespace(kind='car', state_dir=self.tmp, lifecycle=life.Settings())
        self.spawn = [('car', (4, 7, .015, 90))]
        self.device = Mock()
        self.device.snapshot.return_value = {'position': [12., 11., .015]}
        self.device.zero_odom.return_value = self.device.reset.return_value = None
        self.device.restore.return_value = None

    def create(self, scene='starter'):
        return life.Session(self.args, 'harmonic', scene, self.spawn)

    def test_file_and_command_priority(self):
        self.assertEqual(life.load(), life.Settings(True, True, False))
        config = self.tmp / 'life.toml'
        config.write_text('[lifecycle]\nauto_power_on=false\nreset_odom_on_power=false\n'
                          'restore_last_state=true\n')
        self.assertEqual(life.load(config).mode, 'restore')
        self.assertEqual(life.load(config, 'auto'), life.Settings(True, False, False))
        self.assertEqual(life.load(config, 'manual'), life.Settings(False, False, False))
        for invalid in ['[lifecycle]\nauto_power_on=1', '[lifecycle]\nmanual=true', '[other]']:
            config.write_text(invalid)
            with self.assertRaises(ValueError):
                life.load(config)

    def test_manual_round_trip_and_reset(self):
        self.args.lifecycle = life.Settings(False, False, False)
        with self.create() as session:
            session.start(self.device)
            self.assertFalse(session.powered)
            self.assertEqual(self.device.method_calls, [call.pause()])
            session.execute('on')
            self.device.power_on.assert_called_with(False)
            session.execute('pause')
            self.assertTrue(session.powered)
            self.assertFalse(session.running)
            session.execute('zero-odom')
            self.device.zero_odom.assert_called_once()
            self.device.reset.assert_not_called()
            session.execute('resume')
            session.execute('off')
            self.assertEqual(self.device.method_calls[-3:], [call.pause(), call.snapshot(), call.power_off()])
            self.assertFalse(session.running)
            self.assertTrue(session.snapshot_file.is_file())
            session.execute('reset')
            self.assertEqual(self.device.method_calls[-3:], [call.reset(), call.power_on(True), call.resume()])
            self.assertTrue(session.running)
            self.assertEqual(life.status('harmonic', 'car', self.tmp)['state'], 'running')
        self.assertEqual(life.list_sessions(self.tmp), [])

    def test_restore_previous_process_and_validate_before_shutdown(self):
        with self.create() as session:
            session.start(self.device)
            self.assertEqual(self.device.method_calls, [call.power_on(True), call.resume()])
            session.execute('off')
        self.args.lifecycle = life.Settings(restore_last_state=True)
        self.device.reset_mock()
        with self.create() as session:
            session.start(self.device)
            self.assertEqual(self.device.method_calls[-3:], [
                call.restore(self.device.snapshot.return_value), call.power_on(False), call.resume()])
            self.device.reset_mock()
            session.snapshot_file.write_text('{"payload":{}}')
            with self.assertRaises(ValueError):
                session.execute('restore')
            self.assertTrue(session.running)
            self.assertEqual(self.device.method_calls, [])

    def test_snapshot_cannot_cross_scene_spawn_or_config(self):
        with self.create() as session:
            session.start(self.device)
        self.args.lifecycle = life.Settings(restore_last_state=True)
        config = self.tmp / 'vehicle.toml'
        config.write_text('# new config')
        for scene, angle, cfg in [('lab', 90, None), ('starter', 45, None), ('starter', 90, config)]:
            self.spawn = [('car', (4, 7, .015, angle))]
            self.args.config = cfg
            with self.create(scene) as other, self.assertRaises(ValueError):
                other.start(self.device)
        self.device.restore.assert_not_called()

    def test_session_lock_rejects_replay_and_expired_commands(self):
        with self.create() as session:
            session.start(self.device)
            with self.assertRaises(BlockingIOError):
                with self.create():
                    self.fail('同名实例不应接管会话')
            with self.assertRaises(RuntimeError):
                life.send('harmonic', 'car', 'pause', self.tmp, expected_session='wrong')
            for token, delay in [(session.token, -1.), ('old', 1.)]:
                life._write(session.request, {'session': token, 'key': 'k', 'action': 'off',
                                             'deadline': time.monotonic() + delay})
                session.next_poll = 0.
                session.poll()
                self.assertTrue(session.running)
                self.assertFalse(session.request.exists())
            self.device.power_off.assert_not_called()

    def test_snapshot_failure_does_not_block_shutdown_or_destroy_saved_state(self):
        with self.create() as session, redirect_stderr(io.StringIO()):
            session.start(self.device)
            session.execute('save')
            expected = session.snapshot_file.read_bytes()
            self.device.snapshot.return_value = {'bad': float('nan')}
            result = session.execute('off')
            self.assertIn('未保存', result['message'])
            self.device.power_off.assert_called_once()
            self.assertFalse(session.powered)
            self.assertEqual(session.snapshot_file.read_bytes(), expected)

    def test_failure_on_restart_leaves_devices_off(self):
        with self.create() as session:
            session.start(self.device)
            self.device.reset.side_effect = RuntimeError('重置失败')
            with self.assertRaisesRegex(RuntimeError, '重置失败'):
                session.execute('reset')
            self.assertFalse(session.powered)
            self.assertEqual(self.device.power_on.call_count, 1)
            self.assertEqual(self.device.method_calls[-1], call.power_off())

    def test_non_dynamic_modes_reject_control_and_aircraft_never_restore(self):
        for main, opts in [(run.main, ['map']), (run.main, ['car', '--gazebo-only']),
                           (run.main, ['dock', '--start', 'check']), (run_isaac.options, ['fleet']),
                           (run_isaac.options, ['car', '--drive-test'])]:
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                main(opts + ['--power', 'manual'])
        for kind in ('quad', 'plane'):
            for main, opts in [(run.main, []), (run.main, ['--ros1']), (run_isaac.options, [])]:
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    main([kind, '--power', 'restore', *opts])
            truth = next(p for p in ports_for(kind) if p.topic.endswith('/sim_local_odom'))
            self.assertEqual(truth.frame, 'ql_' + kind + '/sim_odom')
            self.assertIsNone(truth.gz_topic)
            self.assertFalse(truth.input_to_sim)

    def test_offline_plan_all_backends(self):
        with redirect_stdout(io.StringIO()):
            for kind in ('car', 'rover', 'sedan', 'offroad', 'humanoid', 'quadruped', 'quad', 'plane', 'dock'):
                for backend in ('harmonic', 'classic', 'isaac'):
                    dst = self.tmp / backend / kind
                    opts = [kind, '--power', 'manual', '--generate-only', str(dst)]
                    with self.subTest(kind=kind, backend=backend):
                        if backend == 'isaac':
                            from unittest.mock import patch
                            with patch('sys.argv', ['run_isaac.py', *opts]):
                                run_isaac.main()
                        else:
                            extra = ['--ros1'] if backend == 'classic' else []
                            if extra and kind in ('quad','plane','dock'):
                                extra.append('--no-px4')
                            self.assertEqual(run.main(opts + extra), 0)
                        data = json.loads((dst/'lifecycle.json').read_text('utf8'))
                        self.assertEqual((data['backend'], data['mode']), (backend, 'manual'))
                        self.assertEqual(data['can_restore'], life.can_restore(backend, kind))
                        poses = json.loads((dst/'coordinates.json').read_text('utf8'))['agents']
                        self.assertEqual(data['members'], {k: r['local'] for k,r in poses.items()})
                        self.assertFalse((dst/'status.json').exists())

"""在无桌面、无 ROS 的环境中核对本地面板和命令行。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from qinglan_frames import lifecycle
from tools import lifecycle as ui


def state(backend='harmonic', kind='car', mode='running', actions=('off', 'pause', 'reset')):
    return dict(backend=backend, kind=kind, state=mode, scene='lab', actions=list(actions),
                has_snapshot=False, message='测试', session='old')


def cli(*args, service):
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        code = ui.main(args, service=service)
    return code, out.getvalue(), err.getvalue()


def wait_for(model, ready, session=None):
    end = time.monotonic() + 4.
    while not ready():
        if session:
            session.poll()
        model.receive()
        if time.monotonic() > end:
            raise AssertionError('面板未按时收到测试结果')
        time.sleep(.005)


class LocalControl(unittest.TestCase):
    def test_headless_commands(self):
        service = Mock()
        row = state('classic')
        service.status.return_value = service.send.return_value = row
        service.list_sessions.return_value = [row]
        with patch.dict(sys.modules, {'tkinter': None}):
            self.assertEqual(json.loads(cli('--list', '--json', service=service)[1]), [row])
            self.assertIn('运行中', cli('car', '--backend', 'classic', service=service)[1])
            service.status.assert_called_once_with('classic', 'car', state_dir=None)
            for action in ui.ACTIONS:
                code, result, _ = cli('car', '--backend', 'classic', action, '--json',
                                      '--state-dir', 'my-run', service=service)
                self.assertEqual(code, 0)
                self.assertEqual(json.loads(result), row)
                service.send.assert_called_with('classic', 'car', action, state_dir=Path('my-run'))
            code, _, message = cli('--panel', service=service)
            self.assertNotEqual(code, 0)
            self.assertIn('python3-tk', message)

    def test_explicit_selection_and_invalid_cli(self):
        service = Mock()
        with patch.object(ui, 'panel') as panel:
            cli('quad', '--panel', '--backend', 'isaac', service=service)
            panel.assert_called_once_with(service, None, ('isaac', 'quad'))
        for args in ((), ('car', '--list'), ('car', 'on', '--panel'), ('car', 'unknown')):
            with self.assertRaises(SystemExit):
                cli(*args, service=service)
        service.send.assert_not_called()
        service.send.side_effect = TimeoutError('确认超时')
        code, _, error = cli('car', 'pause', service=service)
        self.assertEqual(code, 1)
        self.assertIn('确认超时', error)

    def test_selection_does_not_jump_when_session_stops(self):
        service = Mock()
        model = ui.PanelModel(service, None)
        service.list_sessions.return_value = [state(), state('isaac', 'rover', 'off', ('on',))]
        model.refresh()
        wait_for(model, lambda: not model.scanning)
        self.assertEqual(model.selected, ('harmonic', 'car'))
        model.select(('isaac', 'rover'))
        self.assertTrue(model.enabled('on'))
        self.assertFalse(model.enabled('off'))
        service.list_sessions.return_value = [state()]
        model.refresh()
        wait_for(model, lambda: not model.scanning)
        self.assertFalse(model.current)
        model.submit('on')
        service.send.assert_not_called()

    def test_no_replay_or_stale_update(self):
        service = Mock()
        key = ('harmonic', 'car')
        model = ui.PanelModel(service, None, key)
        model.sessions[key] = state()
        release = threading.Event()
        service.list_sessions.side_effect = lambda **kw: [state()] if release.wait(2) else []
        service.send.return_value = state(mode='paused', actions=('resume',))
        model.refresh()
        model.submit('pause')
        model.submit('pause')
        self.assertFalse(model.enabled('reset'))
        wait_for(model, lambda: not model.pending)
        release.set()
        wait_for(model, lambda: not model.scanning)
        service.send.assert_called_once_with('harmonic', 'car', 'pause', state_dir=None,
                                             expected_session='old')
        self.assertEqual(model.current['state'], 'paused')
        service.send.side_effect = RuntimeError('会话不可用')
        model.submit('resume')
        wait_for(model, lambda: not model.pending)
        self.assertIn('会话不可用', model.error)
        self.assertFalse(model.enabled('resume'))

    def test_session_with_simulated_vehicle(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            args = SimpleNamespace(kind='car', state_dir=Path(folder),
                                   lifecycle=lifecycle.Settings(auto_power_on=False))
            car = Mock()
            car.snapshot.return_value = {'pose': [2, 1, 0]}
            car.restore.return_value = car.reset.return_value = car.zero_odom.return_value = None
            with lifecycle.Session(args, 'harmonic', 'lab', [('car', (1., 2., .015, 90.))]) as session:
                session.start(car)
                model = ui.PanelModel(lifecycle, args.state_dir)
                model.refresh()
                wait_for(model, lambda: not model.scanning)
                self.assertEqual(model.current['state'], 'off')
                self.assertFalse(model.enabled('restore'))
                for action in ('on', 'pause', 'resume', 'zero-odom', 'save', 'reset', 'off', 'restore'):
                    self.assertTrue(model.enabled(action), (action, model.current, model.error))
                    model.submit(action)
                    wait_for(model, lambda: not model.pending, session)
                    self.assertFalse(model.error)
                self.assertEqual(model.current['state'], 'running')
                car.restore.assert_called_once_with({'pose': [2, 1, 0]})
                car.reset.assert_called_once()
                car.zero_odom.assert_called_once()
            self.assertEqual(lifecycle.list_sessions(args.state_dir), [])

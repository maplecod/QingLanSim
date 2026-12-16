"""仿真生命周期。仅在本机交换少量 JSON，不监听网络或发布飞控指令。"""
import hashlib
import json
import os
import re
import sys
import tempfile
import time
import uuid
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from pathlib import Path

from .catalog import checked, project_root, tomllib


@dataclass(frozen=True)
class Settings:
    auto_power_on: bool = True
    reset_odom_on_power: bool = True
    restore_last_state: bool = False

    @property
    def mode(self):
        if self.restore_last_state:
            return 'restore'
        return 'auto' if self.auto_power_on else 'manual'


def load(path=None, mode=None):
    with Path(path or project_root() / 'config/lifecycle.toml').expanduser().open('rb') as stream:
        data = tomllib.load(stream)
    if set(data) != {'lifecycle'} or not isinstance(data['lifecycle'], dict):
        raise ValueError('生命周期文件应仅包含 [lifecycle]')
    values = data['lifecycle']
    for key, value in values.items():
        if key not in asdict(Settings()) or type(value) is not bool:
            raise ValueError('未知配置项或非布尔值 lifecycle.' + key)
    if mode is not None:
        if mode not in ('auto', 'manual', 'restore'):
            raise ValueError('未知启动模式')
        values.update(auto_power_on=mode != 'manual', restore_last_state=mode == 'restore')
    return Settings(**values)


def can_restore(backend, kind):
    from fleet.profiles import ACKERMANN, LEGS
    return (kind == 'rover' or kind in ACKERMANN or
            (backend in ('classic', 'isaac') and kind in LEGS) or
            (backend == 'isaac' and kind == 'dock'))


def add_arguments(parser):
    parser.add_argument('--lifecycle', type=Path, dest='lifecycle_file', help='独立的生命周期 TOML')
    parser.add_argument('--power', choices=('auto', 'manual', 'restore'), help='自动上电、等待上电或恢复快照')
    parser.add_argument('--state-dir', type=Path, help='本机会话和快照的根目录')


def configure(parser, args):
    args.lifecycle = None
    if (args.kind in ('map', 'fleet') or getattr(args, 'start', None) == 'check'
            or getattr(args, 'gazebo_only', False) or getattr(args, 'drive_test', False)):
        if args.lifecycle_file or args.power or args.state_dir:
            parser.error('地图、静态展示、验码、仅模型及直行自检不提供生命周期控制')
        return
    backend = ('classic' if args.ros1 else 'harmonic') if hasattr(args, 'ros1') else 'isaac'
    try:
        args.lifecycle = load(args.lifecycle_file, args.power)
        if args.lifecycle.restore_last_state and not can_restore(backend, args.kind):
            raise ValueError(f'{backend}/{args.kind} 不支持快照恢复，请指定 --power auto 或 manual')
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


def _identity(options, backend, scene, members):
    cfg = getattr(options, 'config', None)
    vehicle = 'car' if options.kind == 'dock' else options.kind
    path = Path(cfg or project_root() / 'config' / (vehicle + '.toml')).expanduser()
    return dict(version=1, backend=backend, kind=options.kind, scene=str(scene),
                members={k: checked(loc) for k, loc in members},
                config_sha256=hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None)


def export(options, backend, scene, members, folder):
    """离线导出启动计划，不创建运行会话，不访问或还原用户快照。"""
    config = getattr(options, 'lifecycle', None)
    target = Path(folder) / 'lifecycle.json'
    if config is None:
        # 复用离线输出目录时，避免静态场景继续显示前一次动态启动计划。
        if target.is_file() and getattr(options, 'generate_only', None):
            previous = _read(target)
            if previous.get('version') == 1 and 'can_restore' in previous:
                target.unlink()
        return
    data = _identity(options, backend, scene, members)
    data.update(settings=asdict(config), mode=config.mode, can_restore=can_restore(backend, options.kind))
    _write(target, data)


def _write(path, data):
    # 同一文件系统原子替换，面板或仿真器中途退出不会留下半个快照。
    body = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf8') as stream:
            stream.write(body + '\n')
        # Windows 读取方短暂占用目标文件时，保留原子替换语义并稍后重试。
        for attempt in range(21):
            try:
                os.replace(tmp, path)
                break
            except PermissionError:
                if os.name != 'nt' or attempt == 20:
                    raise
                time.sleep(.005)
    finally:
        Path(tmp).unlink(missing_ok=True)


def _read(path):
    result = json.loads(path.read_text(encoding='utf8'))
    if not isinstance(result, dict):
        raise ValueError(f'会话数据无效 {path.name}')
    return result


def _base(state_dir):
    return Path(state_dir or os.getenv('QINGLAN_STATE_DIR') or Path.home()/'.qinglan'/'lifecycle').expanduser()


def _directory(backend, kind, state_dir):
    if backend not in ('harmonic', 'classic', 'isaac') or not re.fullmatch('[a-z][a-z0-9_]*', kind):
        raise ValueError('无效的仿真后端或机型名')
    return _base(state_dir) / backend / kind


@contextmanager
def _lock(file):
    """只要进程活着就持有文件锁，崩溃后操作系统释放，不依赖过期 PID。"""
    with file.open('a+b') as handle:
        try:
            if os.name == 'nt':
                import msvcrt
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, PermissionError) as exc:
            raise BlockingIOError('该会话已启动或正在处理命令，请检查 --state-dir') from exc
        yield


def status(backend, kind, state_dir=None):
    folder = _directory(backend, kind, state_dir)
    if (folder / 'status.json').is_file():
        try:
            with _lock(folder / 'session.lock'):
                pass
        except BlockingIOError:
            data = _read(folder / 'status.json')
            if data.get('state') != 'stopped':
                return data
    raise RuntimeError(f'未找到运行中的 {backend}/{kind}，请检查启动器和 --state-dir')


def list_sessions(state_dir=None):
    out = []
    for path in sorted(_base(state_dir).glob('*/*/status.json')):
        try:
            out.append(status(path.parent.parent.name, path.parent.name, state_dir))
        except (OSError, ValueError, RuntimeError):
            continue
    return out


def send(backend, kind, action, state_dir=None, timeout=90., *, expected_session=None):
    """单个会话只允许一条在途指令。会话更换、超时且尚未执行的请求不会被重放。"""
    if action == 'status':
        return status(backend, kind, state_dir)
    folder = _directory(backend, kind, state_dir)
    if not folder.is_dir():
        raise RuntimeError(f'未启动 {backend}/{kind}')
    with _lock(folder / 'client.lock'):
        info = status(backend, kind, state_dir)
        if expected_session is not None and info['session'] != expected_session:
            raise RuntimeError('仿真会话已更换，请重新选择')
        if action not in info['actions']:
            raise ValueError(f"当前状态 {info['state']} 不支持 {action}")
        key = uuid.uuid4().hex
        end = time.monotonic() + timeout
        request, response = folder / 'request.json', folder / 'reply.json'
        _write(request, dict(key=key, session=info['session'], action=action, deadline=end))
        while time.monotonic() < end:
            if response.is_file():
                result = _read(response)
                if result.get('key') == key:
                    if 'error' in result:
                        raise RuntimeError(result['error'])
                    return result['status']
            if status(backend, kind, state_dir)['session'] != info['session']:
                raise RuntimeError('仿真会话已更换')
            time.sleep(.05)
        raise TimeoutError('等待确认超时，请先检查当前状态再决定是否重试')


class Session:
    """生命周期状态变更均在仿真主循环执行。每次只调度一个启动实例。"""

    def __init__(self, options, backend, scene, members):
        self.config = getattr(options, 'lifecycle', None)
        self.state = 'off' if self.config else 'running'
        self.adapter = self.guard = None
        self.next_poll = 0.
        self.token = uuid.uuid4().hex
        if self.config:
            self.identity = _identity(options, backend, scene, members)
            self.restorable = can_restore(backend, options.kind)
            root = getattr(options, 'state_dir', None)
            self.folder = _directory(backend, options.kind, root)
            signature = hashlib.sha256(json.dumps(self.identity, sort_keys=True).encode()).hexdigest()
            self.snapshot_file = self.folder / ('last-' + signature + '.json')
            self.request = self.folder / 'request.json'

    @property
    def running(self):
        return self.state == 'running'

    @property
    def powered(self):
        return self.state in ('running', 'paused')

    def __enter__(self):
        if not self.config:
            return self
        self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.guard = _lock(self.folder / 'session.lock')
        self.guard.__enter__()
        try:
            self.request.unlink(missing_ok=True)
            self._publish('正在准备仿真', busy=True)
        except BaseException:
            self.guard.__exit__(*sys.exc_info())
            raise
        return self

    def __exit__(self, *exc):
        if not self.guard:
            return
        try:
            if self.powered and self.adapter is not None and self.restorable:
                self._automatic_save()
            self.state = 'stopped'
            self._publish('仿真已结束')
        finally:
            self.guard.__exit__(*exc)

    def _actions(self):
        if self.state == 'stopped':
            return []
        actions = ['reset']
        if self.powered:
            actions += ['off', 'pause' if self.running else 'resume']
            if hasattr(self.adapter, 'zero_odom') and getattr(self.adapter, 'can_zero', True):
                actions.append('zero-odom')
            if self.restorable:
                actions.append('save')
        else:
            actions.append('on')
        if self.restorable and self.snapshot_file.is_file():
            actions.append('restore')
        return actions

    def _publish(self, message, busy=False):
        info = {k: self.identity[k] for k in ('kind', 'backend', 'scene')}
        info.update(session=self.token, state='busy' if busy else self.state,
                    message=message, actions=[] if busy else self._actions(),
                    has_snapshot=self.restorable and self.snapshot_file.is_file())
        _write(self.folder / 'status.json', info)
        return info

    def _save(self):
        data = self.adapter.snapshot()
        if not isinstance(data, dict) or not data:
            raise ValueError('仿真器尚无有效状态')
        _write(self.snapshot_file, dict(identity=self.identity, saved_at=time.time(), payload=data))

    def _automatic_save(self):
        try:
            self._save()
        except Exception as exc:
            message = f'未保存本次状态，保留已有快照。{exc}'
            print(message, file=sys.stderr, flush=True)
            return message
        return '已保存本次状态'

    def _load(self):
        if not self.restorable or not self.snapshot_file.is_file():
            raise ValueError('没有与本次后端、场景、机型、出生位姿和配置匹配的快照')
        record = _read(self.snapshot_file)
        data = record.get('payload')
        if record.get('identity') != self.identity or not isinstance(data, dict) or not data:
            raise ValueError('快照身份或内容不匹配')
        json.dumps(data, allow_nan=False)
        if hasattr(self.adapter, 'validate_restore'):
            self.adapter.validate_restore(data)
        return data

    def start(self, adapter):
        self.adapter = adapter
        if not self.config:
            return
        if self.config.mode == 'manual':
            adapter.pause()
            self._publish('等待手动上电')
        elif self.config.mode == 'restore':
            data = self._load()
            adapter.pause()
            adapter.restore(data)
            self._on(False)
            self._publish('已恢复现场并上电')
        else:
            self._on(self.config.reset_odom_on_power)
            self._publish('已自动上电')
        print(f"生命周期 {self.identity['backend']}/{self.identity['kind']} · {self.state} · {self.folder}",
              flush=True)

    def _on(self, zero):
        self.adapter.power_on(zero)
        self.adapter.resume()
        self.state = 'running'

    def execute(self, action):
        if action not in self._actions():
            raise ValueError(f'当前状态 {self.state} 不支持 {action}')
        # 不合法的快照必须在暂停、断电或改变场景之前拒绝。
        payload = self._load() if action == 'restore' else None
        self._publish('正在执行 ' + action, busy=True)
        a = self.adapter
        if action == 'save':
            self._save()
            return self._publish('已保存现场')
        if action == 'zero-odom':
            result = a.zero_odom()
            return self._publish(result or '已重建局部里程计原点')
        try:
            if action == 'pause':
                a.pause()
                self.state = 'paused'
                message = '已暂停'
            elif action == 'resume':
                a.resume()
                self.state = 'running'
                message = '已继续运行'
            elif action == 'on':
                self._on(self.config.reset_odom_on_power)
                message = '已上电'
            else:
                if self.running:
                    a.pause()
                message = '已断电'
                if action == 'off' and self.restorable:
                    message += '。' + self._automatic_save()
                if self.powered:
                    a.power_off()
                self.state = 'off'
                if action == 'reset':
                    message = a.reset() or '已回到初始状态并上电'
                    self._on(True)
                elif action == 'restore':
                    message = a.restore(payload) or '已恢复现场并上电'
                    self._on(False)
        except Exception as error:
            # 变更中途失败时不恢复旧命令。在无法确认停机时终止本次仿真。
            try:
                a.pause()
                a.power_off()
                self.state = 'off'
            except Exception as stop_error:
                self.state = 'stopped'
                raise RuntimeError(f'{error}。无法确认停机，结束仿真。{stop_error}') from error
            raise
        return self._publish(message)

    def poll(self):
        if not self.config or time.monotonic() < self.next_poll:
            return
        self.next_poll = time.monotonic() + .04
        if not self.request.is_file():
            return
        try:
            request = _read(self.request)
        except (ValueError, FileNotFoundError):
            return
        self.request.unlink(missing_ok=True)
        if (request.get('session') != self.token or not isinstance(request.get('action'), str)
                or not isinstance(request.get('deadline'), (float, int))
                or not time.monotonic() < request['deadline']):
            return
        key = request.get('key')
        try:
            response = dict(key=key, status=self.execute(request['action']))
        except Exception as exc:
            self._publish(str(exc))
            response = dict(key=key, error=str(exc))
            if self.state == 'stopped':
                _write(self.folder / 'reply.json', response)
                raise
        _write(self.folder / 'reply.json', response)

"""在同一个 Harmonic 世界内管理仿真设备。ROS、DDS 和 SITL 都只管理本次子进程。"""
import json
import math
from pathlib import Path

from .geometry import checked_pose


class HarmonicRuntime:
    def __init__(self, world, kind, model, folder, devices, shutdown, *, running, odometry,
                 suspend=None, wake=None, flight=None):
        self.world, self.kind, self.model = world, kind, model
        self.state_file = Path(folder) / 'odometry.json'
        self.marker = self.state_file.with_suffix('.json.zero')
        self.devices, self.shutdown = devices, shutdown
        self.suspend, self.wake, self.flight = suspend, wake, flight
        self.can_zero = odometry
        self.paused = False
        self.initial_run = running
        self.active = self.waiting_flight = self.suspended = False

    def pause(self):
        if not self.paused:
            self.world.pause()
            self.paused = True
        if self.active and self.suspend and not self.suspended:
            self.suspend()
            self.suspended = True
            self.world.brake(self.kind)

    def resume(self):
        if self.suspended:
            self.wake()
            self.suspended = False
        if self.paused or not self.initial_run:
            self.world.resume()
        self.paused = False
        self.initial_run = False
        if self.waiting_flight:
            # 手动上电时先让世界时钟和传感器运行，再等待 PX4 所需话题。
            self.flight()
            self.waiting_flight = False

    def power_on(self, reset_odom):
        if self.active:
            raise RuntimeError('本次仿真设备已经启动')
        # 暂停时归零可能尚未收到有效帧。此时即使选择延续也不能沿用旧原点。
        reset_odom = reset_odom or self.marker.is_file()
        self.marker.unlink(missing_ok=True)
        if reset_odom:
            self.state_file.unlink(missing_ok=True)
        self.active = True
        self.devices(self.state_file, reset_odom)
        self.waiting_flight = self.flight is not None

    def power_off(self):
        if self.active:
            self.shutdown()
            self.active = self.waiting_flight = self.suspended = False
            # 桥关闭后清空插件闩锁的目标，下次启动不重放此前的速度请求。
            self.world.brake(self.kind)

    def zero_odom(self):
        if not self.can_zero:
            raise RuntimeError('需要 --ros 才能重置仿真里程计')
        self.marker.touch()
        return '已请求归零，下一有效仿真帧生效'

    def reset(self):
        self.world.reset()
        self.paused = True

    def snapshot(self):
        if self.marker.exists() or not self.state_file.is_file():
            raise RuntimeError('尚无可用的同步里程计及场景位姿，请等待下一帧')
        data = json.loads(self.state_file.read_text(encoding='utf8'))
        self.validate_restore(data)
        return data

    def validate_restore(self, data):
        if not isinstance(data, dict) or set(data) != {self.kind} or not isinstance(data[self.kind], dict):
            raise ValueError('快照机型不匹配')
        row = data[self.kind]
        for key, length in (('world', 7), ('odom', 7), ('twist', 6)):
            values = row.get(key)
            if not (isinstance(values, list) and len(values) == length and
                    all(type(v) in (float, int) and math.isfinite(v) for v in values)):
                raise ValueError('快照字段无效 ' + key)
            if length == 7:
                checked_pose(values)

    def restore(self, data):
        self.validate_restore(data)
        # 位姿服务不设置速度，因此先复位物理状态，不把速度或旧指令带入新一轮。
        self.reset()
        self.world.set_pose(self.model, data[self.kind]['world'])
        self.state_file.write_text(json.dumps(data, allow_nan=False), encoding='utf8')
        return '已恢复车体位姿和局部里程计，从静止开始'

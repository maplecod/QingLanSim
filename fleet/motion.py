"""轮式底盘的统一读取入口。控制、遥控和离线检查均使用已校验的车型参数。"""
from dataclasses import dataclass
from pathlib import Path

from qinglan_rover import chassis, configure
from qinglan_rover.controller import RoverController, yaw_limit
from . import controller, profiles

WHEELED = ('rover', *profiles.ACKERMANN)


@dataclass(frozen=True)
class GroundMotion:
    kind: str
    params: dict
    radius: float
    track: float
    wheelbase: float = 0.
    kmax: float = 0.

    def max_yaw(self, speed):
        """给定轴中心速度时可用的最大横摆角速度，单位 rad/s。"""
        if self.kind == 'rover':
            return yaw_limit(speed, self.params)
        return abs(speed) * controller.curvature_limit(speed, self.params)

    def control(self):
        if self.kind == 'rover':
            return RoverController(self.params)
        return controller.Controller(self.params)


def load(kind, config=None):
    if kind == 'rover':
        path = Path(config or profiles.CONFIG / 'rover.toml').expanduser()
        p = configure.load_config(path)['vehicle']
        return GroundMotion(kind, p, chassis.RADIUS, chassis.TRACK)
    ctrl = controller.Controller(profiles.motion(kind, config))
    return GroundMotion(kind, ctrl.p, ctrl.radius, 2 * ctrl.half, ctrl.length, ctrl.kmax)

"""三种仿真后端共用的差速指令整形。速度为轴中点速度，角速度向左为正。"""
from math import isfinite

from .chassis import DRIVE_LIMITS, RADIUS, TRACK


DEFAULTS = dict(DRIVE_LIMITS, command_timeout=.50, max_acceleration=1.5,
                max_deceleration=2.5, max_lateral_acceleration=3.0)


def motion_config(cfg):
    """兼容只指定 max_linear 和 max_angular 的旧配置及设备清单。"""
    params = {**DEFAULTS, **cfg}
    for key in DEFAULTS:
        value = params[key]
        if type(value) not in (float, int) or not isfinite(value) or value <= 0:
            raise ValueError('车辆参数必须为正的有限数值 ' + key)
    if 'max_reverse' not in cfg:
        params['max_reverse'] = min(params['max_linear'], DEFAULTS['max_reverse'])
    return params


def yaw_limit(speed, params):
    """给定轴中点速度（m/s），返回满足两轮转速和侧向加速度限制的偏航角速度上限（rad/s）。"""
    speed = abs(speed)
    wheel_speed = params.get('max_wheel_speed', DEFAULTS['max_wheel_speed']) * RADIUS
    # 单侧轮缘线速度的最大绝对值为 |v| + 轮距 · |ω| / 2。
    limit = min(params.get('max_angular', DEFAULTS['max_angular']),
                max(0., wheel_speed - speed) * 2 / TRACK)
    if speed:
        lateral = params.get('max_lateral_acceleration', DEFAULTS['max_lateral_acceleration'])
        limit = min(limit, lateral / speed)
    return limit


class RoverController:
    """墙钟看门狗不随仿真暂停，加减速只按仿真时间累计。"""

    def __init__(self, cfg):
        self.cfg = motion_config(cfg)
        self.wheel_limit = RADIUS * self.cfg['max_wheel_speed']
        self.reset()

    def reset(self):
        self.last = None
        self.last_sim = None
        self.last_wall = None
        self.request = (0., 0.)
        self.values = (0., 0.)

    def command(self, linear, angular, wall):
        """记录最新目标。失效指令清除两轴，间断后重新从静止起步。"""
        if (not all(map(isfinite, (linear, angular, wall))) or
                (self.last_wall is not None and wall < self.last_wall)):
            self.reset()
            return
        if self.last is not None and wall - self.last >= self.cfg['command_timeout']:
            self.reset()
        p = self.cfg
        v = max(-p['max_reverse'], min(p['max_linear'], linear))
        v = max(-self.wheel_limit, min(self.wheel_limit, v))
        self.request = float(v), float(max(-p['max_angular'], min(p['max_angular'], angular)))
        self.last_wall = self.last = wall

    def _turn(self, speed, yaw):
        limit = yaw_limit(speed, self.cfg)
        return max(-limit, min(limit, yaw))

    def sample(self, now, sim=None, *, ros_clock=False):
        """两个时间戳单位均为秒。兼容单时钟调用，仿真后端显式传入 sim。"""
        if sim is None:
            sim = now
        if (self.last is None or not isfinite(now) or not isfinite(sim)
                or now < self.last_wall or now - self.last >= self.cfg['command_timeout']
                or (self.last_sim is not None and sim < self.last_sim)):
            self.reset()
            return self.values
        # ROS 在尚未收到 /clock 时读数为零。热启动时世界可能已运行数分钟，
        # 第一条实际时间戳只建立基准，不能把此前的时间算作本次加速时间。
        if ros_clock and sim == 0.:
            self.last_wall = now
            return self.values
        previous = self.last_sim
        self.last_sim, self.last_wall = sim, now
        if previous is None or sim == previous:
            return self.values

        v = self.values[0]
        goal, w = self.request
        # 反向指令先制动至两轮零速，下一仿真帧再开始反向加速。
        if v * goal < 0:
            goal, w = 0., 0.
        rate = self.cfg['max_acceleration' if abs(goal) > abs(v) else 'max_deceleration']
        step = rate * (sim - previous)
        v = max(v - step, min(v + step, goal))
        if goal:
            # 加速期间同步放大角速度，让差速轮从静止沿可行的目标曲率起步。
            w = self._turn(goal, w) * min(1., abs(v) / abs(goal))
        elif v:
            # 先完成直线减速，再允许原地旋转。
            w = 0.
        self.values = v, self._turn(v, w)
        return self.values

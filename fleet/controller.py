"""四轮车的阿克曼转向与纵向控制。速度参考点为后轴中心。"""
import math
from dataclasses import dataclass
from sys import float_info
from .car import WHEELBASE as L, TRACK, RADIUS, STEER_LIMIT, SPEC as CAR
from .road import SPECS

# 对最内侧转向节保留 0.02 rad 裕度，再反算中心曲率极限。
HALF = TRACK / 2
KMAX = math.tan(STEER_LIMIT - .02) / (L + HALF * math.tan(STEER_LIMIT - .02))
CHANNELS = ('steer_left', 'steer_right', 'wheel_rl', 'wheel_rr')

BODY = dict(command_timeout=.50, odometry_timeout=.40, max_linear=30., max_reverse=CAR['max_reverse'],
            max_angular=1.5, max_lateral_acceleration=3., max_acceleration=1.35,
            max_deceleration=2.2, steer_rate=.85, max_wheel_speed=CAR['wheel_speed'],
            speed_kp=.16, speed_ki=.22)
GEOMETRY = ('wheelbase', 'track', 'radius', 'steer_limit')


def _model(p):
    kind = p.get('kind', 'car')
    if kind == 'car':
        return CAR
    if not isinstance(kind, str) or kind not in SPECS:
        raise ValueError('未注册的阿克曼底盘 ' + str(kind))
    return SPECS[kind]


def _geometry(p):
    spec = _model(p)
    length, track, radius, angle = (p.get(key, spec[key]) for key in GEOMETRY)
    half = track / 2
    tangent = math.tan(angle - .02)
    return length, half, radius, tangent / (length + half * tangent)


def vehicle_parameters(values):
    """TOML、旧版 devices.json 和独立控制器使用相同的默认值与校验。"""
    if not isinstance(values, dict) or set(values) - set(BODY) - set(GEOMETRY) - {'kind', 'name'}:
        raise ValueError('vehicle 字段无法识别')
    spec = _model(values)
    p = {**BODY, 'max_wheel_speed': spec['wheel_speed'], **values}
    if spec is not CAR:
        for key in GEOMETRY:
            p.setdefault(key, spec[key])
    for key in (*BODY, *GEOMETRY):
        value = p[key] if key in p else spec[key]
        if (type(value) not in (int, float) or not 0 <= value <= float_info.max
                or (value == 0 and key not in ('speed_kp', 'speed_ki'))):
            raise ValueError('车辆参数无效 ' + key)
    if not .02 < p.get('steer_limit', spec['steer_limit']) < math.pi / 2:
        raise ValueError('转角限位无效 steer_limit')
    # 旧配置没有倒车字段，低速版本仍按原有对称限制运行。
    if 'max_reverse' not in values:
        p['max_reverse'] = min(p['max_linear'], spec['max_reverse'])
    if p['steer_rate'] > spec['steer_rate']:
        raise ValueError(f"steer_rate 超过转向关节速度上限 {spec['steer_rate']} rad/s")
    if p['max_wheel_speed'] > spec['wheel_speed']:
        raise ValueError(f"max_wheel_speed 超过车轮关节上限 {spec['wheel_speed']} rad/s")
    radius = p.get('radius', spec['radius'])
    for key in ('max_linear', 'max_reverse'):
        if p[key] < .01:
            raise ValueError(key + ' 不能低于速度死区 0.01 m/s')
        if p[key] / radius > p['max_wheel_speed']:
            raise ValueError(f'{key} 直行不可达，max_wheel_speed 至少需要 {p[key]/radius:.6f} rad/s')
    return p


def clip(v, limit):
    return max(-limit, min(limit, v))


def slew(actual, goal, rate, dt):
    if abs(goal - actual) <= rate * dt:
        return goal
    return actual + math.copysign(rate * dt, goal - actual)


@dataclass(frozen=True)
class Target:
    steer_left: float = 0.
    steer_right: float = 0.
    wheel_rl: float = 0.
    wheel_rr: float = 0.

    def outputs(self):
        return (self.steer_left, self.steer_right, self.wheel_rl, self.wheel_rr)


def distribute(speed, curvature, max_speed, *, length=L, half=HALF, radius=RADIUS, kmax=KMAX):
    """后轴中心速度 m/s、曲率 1/m 转为前轮转角 rad、后轮角速度 rad/s。"""
    k = clip(curvature, kmax)
    left, right = 1. - half * k, 1. + half * k
    # 达到任一后轮转速上限时，两轮同比缩放，保持瞬时转动中心。
    omega = clip(speed / radius, max_speed / max(left, right))
    return Target(math.atan2(length * k, left), math.atan2(length * k, right), omega * left, omega * right)


def curvature_limit(speed, p):
    """按已校验的车型参数计算给定车速下的曲率绝对上限，单位 1/m。"""
    if not math.isfinite(speed):
        raise ValueError('车速须为有限数值')
    length, half, radius, kmax = _geometry(p)
    v = abs(speed)
    if not v:
        return kmax
    if v >= radius * p['max_wheel_speed']:
        return 0.
    k = min(kmax, p['max_angular'] / v, p['max_lateral_acceleration'] / v / v,
            (radius * p['max_wheel_speed'] / v - 1.) / half)
    # 外前轮与后轴中心的速比为 hypot(1 + B|κ|/2, Lκ)。
    front_limit = radius * _model(p)['wheel_speed']
    if v * math.hypot(1 + half * k, length * k) > front_limit:
        q = max(0., (front_limit / v)**2 - 1.)
        k = min(k, q / (half + math.sqrt(half**2 + (half**2 + length**2) * q)))
    return k


def speed_limit(curvature, p, *, reverse=False):
    """给定曲率及行驶方向的轴心速度绝对上限，单位 m/s。"""
    if not math.isfinite(curvature):
        raise ValueError('曲率须为有限数值')
    length, half, radius, _ = _geometry(p)
    k = abs(curvature)
    outer = 1. + half * k
    limit = min(p['max_reverse' if reverse else 'max_linear'], radius * p['max_wheel_speed'] / outer,
                radius * _model(p)['wheel_speed'] / math.hypot(outer, length * k))
    if k:
        limit = min(limit, p['max_angular'] / k, math.sqrt(p['max_lateral_acceleration'] / k))
    return limit


class Controller:
    def __init__(self, params):
        self.p = vehicle_parameters(params)
        self.length, self.half, self.radius, self.kmax = _geometry(self.p)
        self.center_limit = math.atan(self.length * self.kmax)
        # 内侧转向节比等效中心转角快，按几何放大倍数上界保留速率余量。
        self.rate = min(self.p['steer_rate'], _model(self.p)['steer_rate'] * (1. - self.half * self.kmax)**2)
        self.reset()

    def reset(self):
        self.last_odom_sim = self.last_odom_wall = None
        self.emergency_zero()

    def command(self, v, w, wall):
        if not all(math.isfinite(x) for x in (v, w, wall)):
            self.reset()
            return
        # 新消息可能先于看门狗到达，不能掩盖此前已发生的超时或时间回退。
        if self.request is not None:
            elapsed = wall - self.request[2]
            if elapsed < 0.:
                self.reset()
                return
            if elapsed >= self.p['command_timeout']:
                self.emergency_zero()
        v = max(-self.p['max_reverse'], min(self.p['max_linear'], v))
        self.request = (v, clip(w, self.p['max_angular']), wall)

    def stale(self, wall):
        return (self.request is None or not 0 <= wall - self.request[2] < self.p['command_timeout']
                or self.last_odom_wall is None or not 0 <= wall - self.last_odom_wall < self.p['odometry_timeout'])

    def emergency_zero(self):
        self.speed = self.output = self.angle = self.integral = 0.
        self.request = None
        self.target = Target()
        return self.target

    def tick(self, wall):
        # 反馈未到时不驱动。首次启动时最多保留一个尚未过期的命令。
        if self.last_odom_wall is None and self.request is not None:
            if 0 <= wall - self.request[2] < self.p['command_timeout']:
                return self.target
        return self.emergency_zero() if self.stale(wall) else self.target

    def _ramp(self, previous, goal, dt):
        rate = 'max_acceleration' if abs(goal) > abs(previous) else 'max_deceleration'
        return slew(previous, goal, self.p[rate], dt)

    def _longitudinal(self, goal, measured, limit, dt):
        # 速度参考和 PI 修正后的轴心速度分别限斜率。普通停车也要平滑减速。
        self.speed = self._ramp(self.speed, goal, dt)
        if not goal:
            self.integral = 0.
            self.output = self._ramp(self.output, 0., dt)
            return
        error = self.speed - measured
        trial = clip(self.integral + self.p['speed_ki'] * error * dt, .30)
        raw = self.speed + self.p['speed_kp'] * error + trial
        drive = clip(raw, limit) if raw * goal > 0. else 0.
        self.output = self._ramp(self.output, drive, dt)
        # 包括斜率限制和方向约束在内的饱和均冻结继续增大的积分。
        if (raw - self.output) * error <= 0.:
            self.integral = trial

    def feedback(self, measured_v, measured_w, sim, wall):
        """仅用递增的仿真时间更新 PI 和限速器，通信超时由单调墙钟处理。"""
        if not all(math.isfinite(x) for x in (measured_v, measured_w, sim, wall)):
            self.reset()
            return self.target
        prev = self.last_odom_sim
        if prev is not None and sim == prev:
            return self.tick(wall)
        gap = self.last_odom_wall is not None and not 0 <= wall - self.last_odom_wall < self.p['odometry_timeout']
        self.last_odom_sim, self.last_odom_wall = sim, wall
        if gap or (prev is not None and (sim < prev or sim - prev > .4)) or self.stale(wall):
            return self.emergency_zero()
        dt = min(.1, sim - prev) if prev is not None else .02
        p = self.p
        ref, w, _ = self.request
        # 参考和驱动都先归零，再等实测速度降到停车容差，防止惯性滑行时反向给油。
        if (abs(ref) < .01 or ref * self.speed < 0 or ref * self.output < 0
                or (ref * measured_v < 0 and abs(measured_v) > .02)):
            ref = w = 0.

        reachable = max(0., abs(self.angle) - self.rate * dt)
        limit = speed_limit(math.tan(reachable) / self.length, p, reverse=ref < 0)
        self._longitudinal(clip(ref, limit), measured_v, limit, dt)

        # 按指令曲率跟踪。横摆反馈的符号随倒车方向变化。
        k = clip(w / ref, curvature_limit(ref, p)) if ref else 0.
        if abs(self.speed) > .20 and ref:
            k += .12 * (k * self.speed - measured_w) / self.speed
        # PI、加减速过渡和实测滞后都可能使实际所需半径大于新指令对应半径。
        v = max(abs(measured_v), abs(self.speed), abs(self.output))
        cap = math.atan(self.length * curvature_limit(v, p))
        desired = clip(math.atan(self.length * k), cap)
        # 高速时按可用转角等比例降低转向变化率，避免左右指令切换时一步打满。
        angle = slew(self.angle, desired, self.rate * cap / self.center_limit, dt)
        # 若实测速度突增导致当前转角已越界，按机械速率尽快回到可行区。
        self.angle = clip(angle, max(reachable, cap))
        self.target = distribute(self.output, math.tan(self.angle) / self.length, p['max_wheel_speed'],
                                 length=self.length, half=self.half, radius=self.radius, kmax=self.kmax)
        return self.target

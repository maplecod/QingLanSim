"""把几何路径变成沿程控制曲线。采样点含位置、速度、加速度和角速度。"""
from __future__ import annotations

import math


class Curve:
    def __init__(self, rows, guide=None, direct=False):
        self.rows = rows
        self.guide = guide
        self.direct = direct
        self._index = 0

    def points(self):
        return [(row[1], row[2]) for row in self.rows]

    def poses(self):
        """局部曲线位姿。航向是这一站要跟踪的车头方向。"""
        return [(row[1], row[2], row[3]) for row in self.rows]

    def sample(self, x, y, yaw, settings, goal=None):
        """按车当前沿程读取曲线上的 v 和 ω，不再另行计算巡航速度。"""
        if not self.rows:
            return 0.0, 0.0, "no-path"
        end = self.rows[-1]
        remaining = math.hypot(end[1] - x, end[2] - y)
        along = (end[1] - x) * math.cos(yaw) + (end[2] - y) * math.sin(yaw)
        xy_tol = settings["xy_tolerance"]
        capture = max(xy_tol * 3, 1.0)
        goal_xy = _goal_xy(goal)
        if goal_xy is not None:
            goal_distance = math.hypot(goal_xy[0] - x, goal_xy[1] - y)
            goal_along = (goal_xy[0] - x) * math.cos(yaw) + (goal_xy[1] - y) * math.sin(yaw)
            if goal_distance <= xy_tol or (goal_along < 0 and goal_distance <= capture):
                return _align(goal_xy[2], yaw, settings)
        at_end = remaining <= xy_tol or (along < 0 and remaining <= capture)
        # 曲线终点可能只是当前已知区域的边，不是用户给的目标。离目标还远时不能停车结案。
        if at_end and goal_xy is None:
            return _align(end[3], yaw, settings)
        index = self._nearest(x, y)
        self._index = index
        here = self.rows[index]
        if self.direct:
            return here[4], _clamp(here[6], settings["max_yaw"]), "track"
        dx = x - here[1]
        dy = y - here[2]
        path_yaw = here[3]
        lateral = -math.sin(path_yaw) * dx + math.cos(path_yaw) * dy
        heading_error = math.remainder(path_yaw - yaw, 2 * math.pi)
        velocity = here[4]
        if velocity > 0.05:
            scale = 1.0 + settings["track_slow_gain"] * (heading_error * heading_error + lateral * lateral)
            velocity = max(0.25, velocity / scale)
        target = self._ahead(index, max(float(settings["lookahead"]), float(settings["smooth_chord"])))
        alpha = math.atan2(target[2] - y, target[1] - x)
        error = math.remainder(alpha - yaw, 2 * math.pi)
        omega = 0.0
        if math.hypot(target[1] - x, target[2] - y) > 1e-3:
            omega = 2.0 * max(velocity, 0.3) * math.sin(error) / max(float(settings["lookahead"]), 1e-3)
        omega += settings["track_yaw_gain"] * heading_error
        omega -= settings["track_lat_gain"] * lateral
        return velocity, _clamp(omega, settings["max_yaw"]), "track"

    def _ahead(self, index, distance):
        origin = self.rows[index][0]
        chosen = self.rows[index]
        for row in self.rows[index:]:
            chosen = row
            if row[0] - origin >= distance:
                break
        return chosen

    def _nearest(self, x, y):
        best_i = self._index
        best = math.inf
        for index in range(self._index, len(self.rows)):
            row = self.rows[index]
            distance = math.hypot(row[1] - x, row[2] - y)
            if distance < best:
                best, best_i = distance, index
            elif distance > best + 1.5:
                break
        return best_i


def parameterize(points, settings, v0=0.0, yaw=None, free=None):
    """平滑参考线，再按前后向扫描写出带曲率约束的速度。yaw 只用于没有路径切线时的航向。"""
    cleaned = _unique(points)
    if len(cleaned) < 2:
        if not cleaned:
            return Curve([])
        x, y = cleaned[0]
        heading = 0.0 if yaw is None else float(yaw)
        return Curve([(0.0, x, y, heading, 0.0, 0.0, 0.0)], [(x, y)])
    guide = _smooth(cleaned, settings, free)
    stations = _stations(guide, 0.2)
    rows = _speed_profile(stations, settings, v0)
    return Curve(rows, guide)


def hold_then_stop(pose, linear, angular, horizon, settings):
    """一段匀速控制，末端按减速度收到 0。"""
    step = 0.1
    x, y, yaw = pose
    s = 0.0
    rows = []
    count = max(1, int(horizon / step))
    for _ in range(count):
        rows.append((s, x, y, yaw, linear, 0.0, angular))
        yaw += angular * step
        x += linear * math.cos(yaw) * step
        y += linear * math.sin(yaw) * step
        s += abs(linear) * step
    rows.extend(_brake(s, x, y, yaw, linear, settings))
    return Curve(rows)


def controls_then_stop(segments, settings):
    """把 (x, y, yaw, v, ω, 时长) 接成曲线，并在末端补减速。"""
    rows = []
    s = 0.0
    for x, y, yaw, linear, angular, duration in segments:
        rows.append((s, x, y, yaw, linear, 0.0, angular))
        s += abs(linear) * duration
    if not rows:
        return Curve([])
    last = rows[-1]
    rows.extend(_brake(s, last[1], last[2], last[3], last[4], settings))
    return Curve(rows)


def _brake(s, x, y, yaw, speed, settings):
    decel = settings["deceleration"]
    if speed <= 0.05:
        return [(s, x, y, yaw, 0.0, 0.0, 0.0)]
    rows = []
    velocity = speed
    step = 0.1
    while velocity > 0.05:
        rows.append((s, x, y, yaw, velocity, -decel, 0.0))
        velocity = max(0.0, velocity - decel * step)
        x += velocity * math.cos(yaw) * step
        y += velocity * math.sin(yaw) * step
        s += velocity * step
    rows.append((s, x, y, yaw, 0.0, 0.0, 0.0))
    return rows


def _goal_xy(goal):
    if goal is None:
        return None
    if hasattr(goal, "x"):
        return float(goal.x), float(goal.y), goal.yaw
    return float(goal[0]), float(goal[1]), goal[2] if len(goal) > 2 else None


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _smooth(points, settings, free):
    """梯度下降平滑。靠近原路径，并减小转角。走进障碍的一步撤回。"""
    path = [list(point) for point in points]
    original = [tuple(point) for point in path]
    weight_path = float(settings["smooth_path_weight"])
    weight_turn = float(settings["smooth_turn_weight"])
    for _ in range(int(settings["smooth_iterations"])):
        for index in range(1, len(path) - 1):
            current = path[index]
            previous, nxt = path[index - 1], path[index + 1]
            target = original[index]
            trial = [
                current[0] + weight_path * (target[0] - current[0]) + weight_turn * (previous[0] + nxt[0] - 2.0 * current[0]),
                current[1] + weight_path * (target[1] - current[1]) + weight_turn * (previous[1] + nxt[1] - 2.0 * current[1]),
            ]
            if free is not None and not (free(trial[0], trial[1]) and free(
                    0.5 * (trial[0] + previous[0]), 0.5 * (trial[1] + previous[1])) and free(
                    0.5 * (trial[0] + nxt[0]), 0.5 * (trial[1] + nxt[1]))):
                continue
            path[index] = trial
    return [(point[0], point[1]) for point in path]


def _speed_profile(stations, settings, v0):
    """前向从当前速度加速，后向从终点 0 制动。角速度等于速度乘曲率。"""
    speed = float(settings["speed"])
    accel = float(settings["acceleration"])
    decel = float(settings["deceleration"])
    max_yaw = float(settings["max_yaw"])
    min_radius = float(settings["min_radius"])
    chord = float(settings["smooth_chord"])
    cusp = float(settings["cusp_angle"])
    margin = float(settings["xy_tolerance"])
    v0 = max(0.0, min(speed, float(v0)))
    count = len(stations)
    span = [0.2] * count
    for index in range(1, count):
        span[index] = max(1e-3, stations[index][0] - stations[index - 1][0])
    curvature = []
    headings = []
    for index in range(count):
        heading, kappa = _chord_state(stations, index, chord)
        headings.append(heading)
        curvature.append(kappa)
    upcoming = _peak_curvature(curvature, span, chord)
    limit = []
    for kappa in upcoming:
        cap = speed
        if abs(kappa) > 1e-3:
            cap = min(cap, max_yaw / abs(kappa))
        if min_radius > 0.0:
            cap = min(cap, max_yaw * min_radius)
        limit.append(cap)
    velocity = [0.0] * count
    if count > 1:
        velocity[0] = min(limit[0], math.sqrt(v0 * v0 + 2.0 * accel * span[1]))
    for index in range(1, count):
        velocity[index] = min(limit[index], math.sqrt(max(0.0, velocity[index - 1] ** 2 + 2.0 * accel * span[index])))
    velocity[-1] = 0.0
    for index in range(count - 2, -1, -1):
        velocity[index] = min(
            velocity[index],
            math.sqrt(max(0.0, velocity[index + 1] ** 2 + 2.0 * decel * span[index + 1])))
    length = stations[-1][0]
    for index in range(count):
        # 在容差之前就把参考速度降到 0，留给底盘跟随滞后。
        remaining = max(0.0, length - stations[index][0] - margin)
        velocity[index] = min(velocity[index], math.sqrt(2.0 * decel * remaining))
    rows = []
    for index, station in enumerate(stations):
        s, x, y, _path_yaw, _kappa = station
        path_yaw = headings[index]
        if index == count - 1 or velocity[index] <= 1e-6:
            jump = 0.0
            if index + 1 < count:
                jump = math.remainder(stations[index + 1][3] - path_yaw, 2 * math.pi)
            omega = _clamp(math.copysign(max_yaw, jump), max_yaw) if abs(jump) > cusp else 0.0
            rows.append((s, x, y, path_yaw, 0.0, 0.0, omega))
            continue
        accel_cmd = (velocity[min(count - 1, index + 1)] ** 2 - velocity[index] ** 2) / (2.0 * span[min(count - 1, index + 1)])
        omega = _clamp(velocity[index] * curvature[index], max_yaw)
        rows.append((s, x, y, path_yaw, velocity[index], accel_cmd, omega))
    return rows


def _chord_state(stations, index, chord):
    """用前方弦长上的航向和航向差，避免相邻栅格把曲率符号打反。"""
    length = stations[-1][0]
    s = stations[index][0]
    origin = _at_xy(stations, s)
    ahead = _at_xy(stations, min(length, s + max(chord, 1e-3)))
    further = _at_xy(stations, min(length, s + 2.0 * max(chord, 1e-3)))
    if math.hypot(ahead[0] - origin[0], ahead[1] - origin[1]) < 1e-3:
        return stations[index][3], 0.0
    yaw = math.atan2(ahead[1] - origin[1], ahead[0] - origin[0])
    if math.hypot(further[0] - ahead[0], further[1] - ahead[1]) < 1e-3:
        return yaw, 0.0
    yaw_next = math.atan2(further[1] - ahead[1], further[0] - ahead[0])
    kappa = math.remainder(yaw_next - yaw, 2 * math.pi) / max(chord, 1e-3)
    return yaw, kappa


def _peak_curvature(curvature, span, chord):
    """每个点的限速看前方一个弦长内的最大曲率，弯前提前减速。"""
    count = len(curvature)
    peak = []
    for index in range(count):
        worst = curvature[index]
        covered = 0.0
        cursor = index
        while cursor + 1 < count and covered < chord:
            cursor += 1
            covered += span[cursor]
            if abs(curvature[cursor]) > abs(worst):
                worst = curvature[cursor]
        peak.append(worst)
    return peak


def _at_xy(stations, distance):
    if distance <= stations[0][0]:
        return stations[0][1], stations[0][2]
    for index in range(1, len(stations)):
        if stations[index][0] >= distance - 1e-9:
            span = stations[index][0] - stations[index - 1][0]
            scale = 0.0 if span < 1e-6 else (distance - stations[index - 1][0]) / span
            x = stations[index - 1][1] + (stations[index][1] - stations[index - 1][1]) * scale
            y = stations[index - 1][2] + (stations[index][2] - stations[index - 1][2]) * scale
            return x, y
    return stations[-1][1], stations[-1][2]


def _align(goal_yaw, yaw, settings):
    if goal_yaw is None or settings["min_radius"] > 0:
        return 0.0, 0.0, "arrived"
    error = math.remainder(goal_yaw - yaw, 2 * math.pi)
    if abs(error) <= settings["yaw_tolerance"]:
        return 0.0, 0.0, "arrived"
    turn = max(-settings["max_yaw"], min(settings["max_yaw"], 1.2 * error))
    return 0.0, turn, "align"


def _unique(points):
    cleaned = []
    for point in points:
        if not cleaned or math.hypot(point[0] - cleaned[-1][0], point[1] - cleaned[-1][1]) > 1e-3:
            cleaned.append(point)
    return cleaned


def _stations(points, spacing):
    lengths = [0.0]
    for index in range(1, len(points)):
        lengths.append(lengths[-1] + math.hypot(
            points[index][0] - points[index - 1][0], points[index][1] - points[index - 1][1]))
    total = lengths[-1]
    stations = []
    cursor = 0.0
    while cursor < total:
        stations.append(_at(points, lengths, cursor))
        cursor += spacing
    stations.append(_at(points, lengths, total))
    return stations


def _at(points, lengths, distance):
    index = 1
    while index < len(lengths) - 1 and lengths[index] < distance:
        index += 1
    span = lengths[index] - lengths[index - 1]
    scale = 0.0 if span < 1e-6 else (distance - lengths[index - 1]) / span
    x = points[index - 1][0] + (points[index][0] - points[index - 1][0]) * scale
    y = points[index - 1][1] + (points[index][1] - points[index - 1][1]) * scale
    yaw = math.atan2(points[index][1] - points[index - 1][1], points[index][0] - points[index - 1][0])
    kappa = 0.0
    if index + 1 < len(points) and span > 1e-6:
        nxt = math.atan2(points[index + 1][1] - points[index][1], points[index + 1][0] - points[index][0])
        kappa = math.remainder(nxt - yaw, 2 * math.pi) / span
    return distance, x, y, yaw, kappa

"""差速跟踪。角速度向左为正。最小转弯半径为 0 时允许先原地转向。"""
from __future__ import annotations

import math


def _wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def _lookahead(x, y, path, distance):
    nearest = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - x, path[i][1] - y))
    if nearest == len(path) - 1:
        return path[-1]
    covered = 0.0
    for index in range(nearest, len(path) - 1):
        ax, ay = path[index]
        bx, by = path[index + 1]
        length = math.hypot(bx - ax, by - ay)
        if covered + length >= distance:
            scale = 0.0 if length < 1e-6 else (distance - covered) / length
            return ax + scale * (bx - ax), ay + scale * (by - ay)
        covered += length
    return path[-1]


def command(x, y, yaw, path, goal_yaw, *, speed, lookahead, xy_tol, yaw_tol,
            max_yaw, min_radius, final, deceleration):
    """返回纵向速度、横摆角速度和状态。没有路径时速度为零。"""
    if not path:
        return 0.0, 0.0, "no-path"
    gx, gy = path[-1]
    remaining = math.hypot(gx - x, gy - y)
    along = (gx - x) * math.cos(yaw) + (gy - y) * math.sin(yaw)
    # 已经冲过目标、但还在捕获距离内：停车或只调航向，不要掉头开回去。
    if final and along < 0 and remaining <= max(xy_tol * 3, 1.0):
        return _arrive(goal_yaw, yaw, yaw_tol, max_yaw, min_radius)
    if remaining <= xy_tol and not final:
        return 0.0, 0.0, "wait"
    if remaining <= xy_tol and final:
        return _arrive(goal_yaw, yaw, yaw_tol, max_yaw, min_radius)
    target_x, target_y = _lookahead(x, y, path, max(lookahead, speed * 0.5))
    error = _wrap(math.atan2(target_y - y, target_x - x) - yaw)
    # 只有几乎要掉头时才原地转。巡航速度按减速度提前降下来。
    if min_radius <= 0 and abs(error) > 1.2:
        turn = max(-max_yaw, min(max_yaw, 1.2 * error))
        return 0.0, turn, "turn"
    forward = min(speed, math.sqrt(max(0.0, 2.0 * deceleration * remaining)))
    if abs(error) < 1.2:
        forward *= max(0.35, math.cos(error))
    else:
        forward *= 0.2
    turn = max(-max_yaw, min(max_yaw, 1.5 * error))
    if min_radius > 0 and forward > 0.01:
        limit = forward / min_radius
        turn = max(-limit, min(limit, turn))
    return forward, turn, "track"


def _arrive(goal_yaw, yaw, yaw_tol, max_yaw, min_radius):
    if goal_yaw is None or min_radius > 0:
        return 0.0, 0.0, "arrived"
    error = _wrap(goal_yaw - yaw)
    if abs(error) <= yaw_tol:
        return 0.0, 0.0, "arrived"
    turn = max(-max_yaw, min(max_yaw, 1.2 * error))
    return 0.0, turn, "align"

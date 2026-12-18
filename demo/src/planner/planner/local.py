"""局部方法。A* 参考路径之外，按 local_method 选择如何出速度。"""
from __future__ import annotations

import heapq
import math
from random import Random

from .search import blocked, cell_of
from .trajectory import Curve, controls_then_stop, hold_then_stop, parameterize


def choose(method, cost, origin_x, origin_y, resolution, pose, goal, reference, final,
           previous, settings, refresh, cached):
    """只运行指定的局部方法。失败返回空，不改用别的方法。"""
    if isinstance(cached, Curve) and method in ("teb", "hybrid_astar") and not refresh:
        return cached
    speed_now = float(previous[0]) if previous else 0.0
    heading = pose[2]
    free = _free_fn(cost, origin_x, origin_y, resolution, settings["block_cost"])
    if method == "dwa":
        return _dwa(cost, origin_x, origin_y, resolution, pose, goal, reference, previous, settings)
    if method == "teb":
        band = _teb(cost, origin_x, origin_y, resolution, pose, reference, settings)
        if not band:
            return None
        return parameterize(band, settings, speed_now, heading, free)
    if method == "hybrid_astar":
        return _hybrid(cost, origin_x, origin_y, resolution, pose, goal, settings)
    if not reference:
        return None
    return parameterize(reference, settings, speed_now, heading, free)


def _free_fn(cost, origin_x, origin_y, resolution, block):
    def free(x, y):
        return not _occupied(cost, x, y, origin_x, origin_y, resolution, block)
    return free


def _occupied(cost, x, y, origin_x, origin_y, resolution, block):
    cell = cell_of(x, y, origin_x, origin_y, resolution, cost.shape)
    if cell is None:
        return True
    return blocked(cost, cell[0], cell[1], block)


def _hits_obstacle(cost, x, y, origin_x, origin_y, resolution, block, margin=0.0):
    """局部滚动躲开已知障碍。未知格子不算墙。margin 用来躲开贴边。"""
    offsets = [(0.0, 0.0)]
    if margin > 0:
        offsets += [(margin, 0.0), (-margin, 0.0), (0.0, margin), (0.0, -margin)]
    for dx, dy in offsets:
        cell = cell_of(x + dx, y + dy, origin_x, origin_y, resolution, cost.shape)
        if cell is None:
            if dx == 0.0 and dy == 0.0:
                return True
            continue
        if int(cost[cell]) >= block:
            return True
    return False


def _roll(pose, linear, angular, horizon, step):
    x, y, yaw = pose
    path = [(x, y)]
    count = max(1, int(horizon / step))
    for _ in range(count):
        yaw += angular * step
        x += linear * math.cos(yaw) * step
        y += linear * math.sin(yaw) * step
        path.append((x, y))
    return path


def _dwa(cost, origin_x, origin_y, resolution, pose, goal, reference, previous, settings):
    speed, max_yaw = settings["speed"], settings["max_yaw"]
    min_radius = settings["min_radius"]
    block = settings["block_cost"]
    distance = math.hypot(pose[0] - goal.x, pose[1] - goal.y)
    speed = min(speed, math.sqrt(max(0.0, 2.0 * settings["deceleration"] * distance)))
    linear0, angular0 = previous
    # 曲线要等一个重规划周期才重建，窗口按这一整段的加减速展开，而不是单拍控制周期。
    period = settings["replan_period"]
    reachable_low = max(0.0, linear0 - settings["deceleration"] * period)
    reachable_high = linear0 + settings["acceleration"] * period
    linear_high = min(speed, reachable_high)
    linear_low = min(linear_high, reachable_low)
    angular_low = max(-max_yaw, angular0 - 1.5 * period)
    angular_high = min(max_yaw, angular0 + 1.5 * period)
    best = None
    for linear in _samples(linear_low, linear_high, 5):
        for angular in _samples(angular_low, angular_high, 7):
            if min_radius > 0 and linear > 0.05 and abs(angular) > linear / min_radius + 1e-6:
                continue
            spatial = min(0.05, max(resolution, 0.05))
            step = spatial / max(linear, 0.05)
            traj = _roll(pose, linear, angular, 2.5, step)
            if any(_hits_obstacle(cost, x, y, origin_x, origin_y, resolution, block) for x, y in traj):
                continue
            end = traj[-1]
            score = (_path_gap(end, reference)
                     - 0.08 * _path_progress(end, reference)
                     - 0.2 * linear)
            if best is None or score < best[0]:
                best = (score, linear, angular, traj)
    if best is None:
        return None
    curve = hold_then_stop(pose, best[1], best[2], 2.5, settings)
    curve.guide = curve.points()
    curve.direct = True
    return curve


def _teb(cost, origin_x, origin_y, resolution, pose, reference, settings):
    band = _shorten([ (pose[0], pose[1]), *reference ], 10)
    if len(band) < 2:
        return None
    block = settings["block_cost"]
    for _ in range(8):
        updated = [band[0]]
        for index in range(1, len(band) - 1):
            point = band[index]
            point = _push_free(cost, origin_x, origin_y, resolution, point, block)
            previous, nxt = updated[-1], band[index + 1]
            smooth = ((point[0] + previous[0] + nxt[0]) / 3.0,
                      (point[1] + previous[1] + nxt[1]) / 3.0)
            if not _occupied(cost, smooth[0], smooth[1], origin_x, origin_y, resolution, block):
                point = smooth
            updated.append(point)
        updated.append(band[-1])
        band = updated
    return band


def rrt_geometry(cost, origin_x, origin_y, resolution, pose, goal, settings):
    block = settings["block_cost"]
    rng = Random(0)
    nodes = [(pose[0], pose[1])]
    parent = [-1]
    span = max(cost.shape) * resolution
    reached = 0
    for _ in range(100):
        if rng.random() < 0.25:
            sample = (goal.x, goal.y)
        else:
            sample = (pose[0] + rng.uniform(-span, span) * 0.5,
                      pose[1] + rng.uniform(-span, span) * 0.5)
        nearest = min(range(len(nodes)), key=lambda i: math.hypot(nodes[i][0] - sample[0], nodes[i][1] - sample[1]))
        base = nodes[nearest]
        step = 0.45
        length = math.hypot(sample[0] - base[0], sample[1] - base[1])
        if length < 1e-6:
            continue
        scale = min(1.0, step / length)
        nxt = (base[0] + (sample[0] - base[0]) * scale, base[1] + (sample[1] - base[1]) * scale)
        if not _segment_free(cost, origin_x, origin_y, resolution, base, nxt, block):
            continue
        parent.append(nearest)
        nodes.append(nxt)
        reached = len(nodes) - 1
        if math.hypot(nxt[0] - goal.x, nxt[1] - goal.y) <= settings["xy_tolerance"] * 2:
            break
    else:
        return None
    path = []
    while reached >= 0:
        path.append(nodes[reached])
        reached = parent[reached]
    path.reverse()
    return path if len(path) > 1 else None


def _hybrid(cost, origin_x, origin_y, resolution, pose, goal, settings):
    speed, max_yaw = settings["speed"], settings["max_yaw"]
    min_radius = settings["min_radius"]
    block = settings["block_cost"]
    reach = max(settings["xy_tolerance"], 0.45)
    motions = []
    for linear in (1.0, max(0.15, speed * 0.6), speed):
        for angular in (-max_yaw, -0.5 * max_yaw, 0.0, 0.5 * max_yaw, max_yaw):
            if min_radius > 0 and abs(angular) > linear / min_radius + 1e-6:
                continue
            motions.append((linear, angular))
    start = (pose[0], pose[1], pose[2])
    goal_xy = (goal.x, goal.y)
    pending = [( _hybrid_cost(start, goal_xy, 0.0, speed), 0.0, 0 )]
    nodes = [start]
    came = [-1]
    edges = [None]
    best_g = {_bin(start, 0.8): 0.0}
    winner = None
    expansions = 0
    while pending and expansions < 2500:
        _, travelled, index = heapq.heappop(pending)
        node = nodes[index]
        key = _bin(node, 0.8)
        if travelled > best_g.get(key, math.inf) + 1e-6:
            continue
        if math.hypot(node[0] - goal.x, node[1] - goal.y) <= reach:
            winner = index
            break
        expansions += 1
        for linear, angular in motions:
            if math.hypot(node[0] - goal.x, node[1] - goal.y) < 3.0 and linear > 1.2:
                continue
            duration = max(0.8, resolution) / linear
            traj = _roll(node, linear, angular, duration, max(duration / 8.0, 0.02))
            if any(_hits_obstacle(cost, x, y, origin_x, origin_y, resolution, block, 0.25) for x, y in traj[1:]):
                continue
            end = traj[-1]
            yaw = node[2] + angular * duration
            child = (end[0], end[1], yaw)
            child_key = _bin(child, 0.8)
            score = travelled + duration * max(linear, 0.05)
            if score >= best_g.get(child_key, math.inf):
                continue
            best_g[child_key] = score
            came.append(index)
            edges.append((linear, angular, duration))
            nodes.append(child)
            heapq.heappush(pending, (_hybrid_cost(child, goal_xy, score, speed), score, len(nodes) - 1))
    if winner is None:
        return None
    segments = []
    cursor = winner
    while came[cursor] >= 0:
        linear, angular, duration = edges[cursor]
        parent = nodes[came[cursor]]
        segments.append((parent[0], parent[1], parent[2], linear, angular, duration))
        cursor = came[cursor]
    segments.reverse()
    if not segments:
        curve = Curve([(0.0, pose[0], pose[1], pose[2], 0.0, 0.0, 0.0)], direct=True)
        curve.finished = True
        return curve
    curve = controls_then_stop(segments, settings)
    curve.guide = curve.points()
    curve.direct = True
    return curve


def _hybrid_cost(state, goal_xy, travelled, speed):
    return travelled + math.hypot(state[0] - goal_xy[0], state[1] - goal_xy[1]) / max(speed, 0.1)


def _bin(state, resolution):
    yaw_bin = int(round((state[2] % (2 * math.pi)) / (math.pi / 8.0))) % 16
    return int(math.floor(state[0] / resolution)), int(math.floor(state[1] / resolution)), yaw_bin


def _samples(low, high, count):
    if count <= 1 or abs(high - low) < 1e-9:
        return (0.5 * (low + high),)
    step = (high - low) / (count - 1)
    return tuple(low + index * step for index in range(count))


def _path_progress(point, path):
    if not path:
        return 0.0
    nearest = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - point[0], path[i][1] - point[1]))
    return float(nearest)


def _path_gap(point, path):
    if not path:
        return 0.0
    return min(math.hypot(point[0] - x, point[1] - y) for x, y in path)


def _shorten(path, count):
    if len(path) <= count:
        return list(path)
    last = len(path) - 1
    return [path[int(round(index * last / (count - 1)))] for index in range(count)]


def _push_free(cost, origin_x, origin_y, resolution, point, block):
    if not _occupied(cost, point[0], point[1], origin_x, origin_y, resolution, block):
        return point
    best = point
    best_cost = 10**6
    for angle in (i * math.pi / 4 for i in range(8)):
        trial = (point[0] + 0.2 * math.cos(angle), point[1] + 0.2 * math.sin(angle))
        cell = cell_of(trial[0], trial[1], origin_x, origin_y, resolution, cost.shape)
        if cell is None or blocked(cost, cell[0], cell[1], block):
            continue
        value = int(cost[cell])
        if value < best_cost:
            best, best_cost = trial, value
    return best


def _segment_free(cost, origin_x, origin_y, resolution, start, end, block):
    length = math.hypot(end[0] - start[0], end[1] - start[1])
    steps = max(1, int(length / max(resolution, 0.05)))
    for index in range(steps + 1):
        scale = index / steps
        x = start[0] + (end[0] - start[0]) * scale
        y = start[1] + (end[1] - start[1]) * scale
        if _occupied(cost, x, y, origin_x, origin_y, resolution, block):
            return False
    return True

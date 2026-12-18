"""在占据栅格上搜索一条避开高代价格子的路径。"""
from __future__ import annotations

import heapq
import math

import numpy as np

_STEPS = (
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
)


def blocked(cost, row, col, block):
    if row < 0 or col < 0 or row >= cost.shape[0] or col >= cost.shape[1]:
        return True
    value = int(cost[row, col])
    return value < 0 or value >= block


def astar(cost, start, goal, block):
    """返回 (row, col) 列表。起点允许落在膨胀区，其余格子必须低于 block。"""
    if blocked(cost, goal[0], goal[1], block):
        return None
    height, width = cost.shape
    start = (int(start[0]), int(start[1]))
    goal = (int(goal[0]), int(goal[1]))
    if start == goal:
        return [start]
    pending = [(math.hypot(start[0] - goal[0], start[1] - goal[1]), 0.0, start)]
    came = {}
    best = {start: 0.0}
    closed = set()
    while pending:
        _, travelled, cell = heapq.heappop(pending)
        if cell in closed:
            continue
        closed.add(cell)
        if cell == goal:
            path = [cell]
            while cell in came:
                cell = came[cell]
                path.append(cell)
            path.reverse()
            return path
        row, col = cell
        for d_row, d_col, step in _STEPS:
            nxt = (row + d_row, col + d_col)
            if nxt in closed or not (0 <= nxt[0] < height and 0 <= nxt[1] < width):
                continue
            if nxt != start and blocked(cost, nxt[0], nxt[1], block):
                continue
            if d_row and d_col and (
                    blocked(cost, row + d_row, col, block) or blocked(cost, row, col + d_col, block)):
                continue
            penalty = 1.0 + max(0, int(cost[nxt])) / 100.0
            score = travelled + step * penalty
            if score < best.get(nxt, math.inf):
                best[nxt] = score
                came[nxt] = cell
                remain = math.hypot(nxt[0] - goal[0], nxt[1] - goal[1])
                heapq.heappush(pending, (score + remain, score, nxt))
    return None


def nearest_free(cost, goal_xy, origin_x, origin_y, resolution, block):
    """离目标最近、且可以走的格子中心。目标可以在窗口外面。"""
    free = (cost >= 0) & (cost < block)
    if not np.any(free):
        return None
    rows, cols = np.nonzero(free)
    xs = origin_x + (cols.astype(np.float64) + 0.5) * resolution
    ys = origin_y + (rows.astype(np.float64) + 0.5) * resolution
    distance = (xs - goal_xy[0]) ** 2 + (ys - goal_xy[1]) ** 2
    pick = int(np.argmin(distance))
    return int(rows[pick]), int(cols[pick])


def for_planning(cost, block):
    """大图按 2×2 取最保守代价，避免搜索堵住控制周期。"""
    if max(cost.shape) <= 250:
        return cost, 1
    factor = 2
    height, width = cost.shape
    rows, cols = height // factor, width // factor
    view = cost[:rows * factor, :cols * factor].reshape(rows, factor, cols, factor)
    known = view >= 0
    blocked_cell = np.any(view >= block, axis=(1, 3))
    any_known = np.any(known, axis=(1, 3))
    peak = np.where(known, view, -1).max(axis=(1, 3)).astype(np.int16)
    out = np.full((rows, cols), -1, np.int16)
    out[any_known] = peak[any_known]
    out[blocked_cell] = np.int16(block)
    return out, factor


def cell_of(x, y, origin_x, origin_y, resolution, shape):
    col = int(math.floor((x - origin_x) / resolution))
    row = int(math.floor((y - origin_y) / resolution))
    if 0 <= row < shape[0] and 0 <= col < shape[1]:
        return row, col
    return None


def world_of(row, col, origin_x, origin_y, resolution):
    return origin_x + (col + 0.5) * resolution, origin_y + (row + 0.5) * resolution

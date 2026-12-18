"""把当前栅格、车体位姿和目标合成一条路径与一条速度指令。"""
from __future__ import annotations

import math

from .local import choose, rrt_geometry
from .search import astar, cell_of, for_planning, nearest_free, world_of


def global_path(cost, origin_x, origin_y, resolution, pose, goal, settings):
    """全局只返回几何路径。失败时路径为空，不改用另一种全局方法。"""
    if settings.get("global_method", "astar") == "rrt":
        path = rrt_geometry(cost, origin_x, origin_y, resolution, pose, goal, settings)
        if not path:
            return [], False, "no-path"
        return path, True, "track"
    return astar_path(cost, origin_x, origin_y, resolution, pose, goal, settings)


def astar_path(cost, origin_x, origin_y, resolution, pose, goal, settings):
    """A* 参考路径。返回路径、目标格是否就是终点、状态。"""
    block = settings["block_cost"]
    cost, factor = for_planning(cost, block)
    resolution *= factor
    shape = cost.shape
    start = cell_of(pose[0], pose[1], origin_x, origin_y, resolution, shape)
    if start is None:
        return [], False, "pose-outside"
    goal_cell = cell_of(goal.x, goal.y, origin_x, origin_y, resolution, shape)
    if goal_cell is not None and not _blocked(cost, goal_cell, block):
        chosen, final = goal_cell, True
    else:
        chosen = nearest_free(cost, (goal.x, goal.y), origin_x, origin_y, resolution, block)
        final = False
    if chosen is None:
        return [], False, "no-free"
    path_cells = astar(cost, start, chosen, block)
    if not path_cells:
        return [], False, "no-path"
    path = [world_of(row, col, origin_x, origin_y, resolution) for row, col in path_cells]
    if goal_cell is None and path:
        path.append((goal.x, goal.y))
    return path, final, "track"


def steer(cost, origin_x, origin_y, resolution, pose, goal, settings, previous=(0.0, 0.0)):
    """pose、goal 都是 map 系。返回要执行的路径、速度和状态。"""
    path, final, status = global_path(cost, origin_x, origin_y, resolution, pose, goal, settings)
    if not path:
        return [], 0.0, 0.0, status, False
    curve = choose(
        settings["local_method"], cost, origin_x, origin_y, resolution, pose, goal,
        path, final, previous, settings, True, None)
    if curve is None or not curve.rows:
        return [], 0.0, 0.0, "no-trajectory", False
    linear, angular, status = curve.sample(pose[0], pose[1], pose[2], settings, goal)
    return curve.points() or path, linear, angular, status, final


def _blocked(cost, cell, block):
    value = int(cost[cell])
    return value < 0 or value >= block


def yaw_of_pose(x, y, z, w):
    norm2 = x * x + y * y + z * z + w * w
    if not 0.95 <= norm2 <= 1.05 or not all(map(math.isfinite, (x, y, z, w))):
        raise ValueError("车体姿态无效")
    return math.atan2(2 * (w * z + x * y), norm2 - 2 * (y * y + z * z))

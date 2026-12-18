"""规划参数检查。不依赖 ROS。"""
from __future__ import annotations

import math


DEFAULTS = {
    "map_topic": "/local_map",
    "pose_topic": "/rover/map_pose",
    "goal_topic": "/goal_pose",
    "cmd_topic": "/rover/cmd_vel",
    "plan_topic": "/plan",
    "trajectory_topic": "/local_trajectory",
    "map_frame": "map",
    "block_cost": 80,
    "speed": 0.35,
    # 与差速车 max_acceleration / max_deceleration 对齐，减速留一点余量。
    "acceleration": 1.5,
    "deceleration": 2.0,
    "max_yaw": 1.0,
    "min_radius": 0.0,
    "lookahead": 0.8,
    # 参考线平滑：贴合原路径的权重、减小转角的权重、迭代次数、曲率弦长。
    "smooth_path_weight": 0.4,
    "smooth_turn_weight": 0.3,
    "smooth_iterations": 40,
    "smooth_chord": 1.0,
    # 大于该航向跳变才当作折返，插入一段原地转。
    "cusp_angle": 1.57,
    # 跟踪增益。只消除偏差，不改参考速度。
    "track_yaw_gain": 1.2,
    "track_lat_gain": 0.8,
    "track_slow_gain": 0.8,
    "xy_tolerance": 0.20,
    "yaw_tolerance": 0.15,
    "pose_timeout": 0.5,
    "map_timeout": 1.0,
    "control_rate": 20.0,
    "replan_period": 0.5,
    # 全局只出几何。astar 是栅格搜索，rrt 是采样搜索。
    "global_method": "astar",
    # 局部只把全局路径变成轨迹。pursuit、dwa、teb、hybrid_astar。
    "local_method": "pursuit",
    "use_sim_time": True,
}

GLOBAL_METHODS = ("astar", "rrt")
METHODS = ("pursuit", "dwa", "teb", "hybrid_astar")


def _text(name, value):
    if not isinstance(value, str) or not value.strip() or any(ch.isspace() for ch in value.strip()):
        raise ValueError(f"{name} 必须是不含空白的字符串")
    return value.strip()


def _number(name, value, allow_zero=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} 必须是有限数值")
    if value < 0 or (value == 0 and not allow_zero):
        raise ValueError(f"{name} 必须大于 0" if not allow_zero else f"{name} 不能为负")
    return float(value)


def configure(values):
    merged = dict(DEFAULTS)
    unknown = set(values) - set(DEFAULTS)
    if unknown:
        raise ValueError("未知参数: " + ", ".join(sorted(unknown)))
    merged.update(values)
    block = _number("block_cost", merged["block_cost"])
    if not 1 <= block <= 100:
        raise ValueError("block_cost 必须在 1 到 100 之间")
    rate = _number("control_rate", merged["control_rate"])
    if rate > 50:
        raise ValueError("control_rate 最大为 50 Hz")
    method = _text("local_method", merged["local_method"]).lower()
    if method not in METHODS:
        raise ValueError("local_method 只能是 " + "、".join(METHODS))
    global_method = _text("global_method", merged["global_method"]).lower()
    if global_method not in GLOBAL_METHODS:
        raise ValueError("global_method 只能是 " + "、".join(GLOBAL_METHODS))
    return {
        "map_topic": _text("map_topic", merged["map_topic"]),
        "pose_topic": _text("pose_topic", merged["pose_topic"]),
        "goal_topic": _text("goal_topic", merged["goal_topic"]),
        "cmd_topic": _text("cmd_topic", merged["cmd_topic"]),
        "plan_topic": _text("plan_topic", merged["plan_topic"]),
        "trajectory_topic": _text("trajectory_topic", merged["trajectory_topic"]),
        "map_frame": _text("map_frame", merged["map_frame"]),
        "block_cost": int(block),
        "speed": _number("speed", merged["speed"]),
        "acceleration": _number("acceleration", merged["acceleration"]),
        "deceleration": _number("deceleration", merged["deceleration"]),
        "max_yaw": _number("max_yaw", merged["max_yaw"]),
        "min_radius": _number("min_radius", merged["min_radius"], allow_zero=True),
        "lookahead": _number("lookahead", merged["lookahead"]),
        "smooth_path_weight": _number("smooth_path_weight", merged["smooth_path_weight"], allow_zero=True),
        "smooth_turn_weight": _number("smooth_turn_weight", merged["smooth_turn_weight"], allow_zero=True),
        "smooth_iterations": int(_number("smooth_iterations", merged["smooth_iterations"])),
        "smooth_chord": _number("smooth_chord", merged["smooth_chord"]),
        "cusp_angle": _number("cusp_angle", merged["cusp_angle"]),
        "track_yaw_gain": _number("track_yaw_gain", merged["track_yaw_gain"], allow_zero=True),
        "track_lat_gain": _number("track_lat_gain", merged["track_lat_gain"], allow_zero=True),
        "track_slow_gain": _number("track_slow_gain", merged["track_slow_gain"], allow_zero=True),
        "xy_tolerance": _number("xy_tolerance", merged["xy_tolerance"]),
        "yaw_tolerance": _number("yaw_tolerance", merged["yaw_tolerance"]),
        "pose_timeout": _number("pose_timeout", merged["pose_timeout"]),
        "map_timeout": _number("map_timeout", merged["map_timeout"]),
        "control_rate": rate,
        "replan_period": _number("replan_period", merged["replan_period"]),
        "local_method": method,
        "global_method": global_method,
        "use_sim_time": bool(merged["use_sim_time"]),
    }

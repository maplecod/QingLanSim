"""局部地图参数检查。不依赖 ROS。"""
from __future__ import annotations

import math


DEFAULTS = {
    # 差速车顶置单线激光。留空的一行不订阅。
    # 巡检车改为 ["/car/lidar/front/scan", "/car/lidar/rear/scan"]。
    # 不要订阅合并后的 /car/lidar/top/scan，它的空箱不能用来画空闲。
    "scan_topics": ["/rover/lidar/top/scan", ""],
    "map_frame": "map",
    "base_frame": "base_link",
    "map_topic": "/local_map",
    "resolution": 0.05,
    "width_m": 20.0,
    "height_m": 20.0,
    # 水平膨胀半径。巡检车轮距 0.56 m，0.35 m 约等于车体半宽再留一点余量。
    "inflation_radius": 0.35,
    # 0 表示沿用激光消息自己的量程。
    "min_range": 0.0,
    "max_range": 0.0,
    "hit_probability": 0.75,
    "miss_probability": 0.35,
    "occupied_probability": 0.65,
    "free_probability": 0.35,
    "odds_clip": 4.0,
    "publish_rate": 5.0,
    "use_sim_time": True,
}


def one_topic(value):
    if value is None:
        return ""
    if not isinstance(value, str):
        raise ValueError("话题必须是字符串")
    text = value.strip()
    if any(ch.isspace() for ch in text):
        raise ValueError("话题不能包含空白: " + text)
    return text


def active_topics(values):
    if values is None:
        raise ValueError("scan_topics 不能为空")
    if isinstance(values, str):
        values = [values]
    names = []
    seen = set()
    for item in values:
        name = one_topic(item)
        if not name or name in seen:
            continue
        seen.add(name)
        names.append(name)
    if not names:
        raise ValueError("至少填写一路激光扫描话题")
    return names


def frame_name(name, value):
    if not isinstance(value, str):
        raise ValueError(f"{name} 必须是字符串")
    text = value.strip()
    if not text or any(ch.isspace() for ch in text):
        raise ValueError(f"{name} 必须是不含空白的坐标系名")
    return text


def positive(name, value, allow_zero=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} 必须是有限数值")
    if value < 0 or (value == 0 and not allow_zero):
        raise ValueError(f"{name} 必须大于 0" if not allow_zero else f"{name} 不能为负")
    return float(value)


def unit_interval(name, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} 必须是 0 到 1 之间的数值")
    if not 0.0 < float(value) < 1.0:
        raise ValueError(f"{name} 必须在 0 和 1 之间")
    return float(value)


def configure(values):
    """把配置字典收成节点可直接使用的参数。缺项由 DEFAULTS 补齐。"""
    merged = dict(DEFAULTS)
    unknown = set(values) - set(DEFAULTS)
    if unknown:
        raise ValueError("未知参数: " + ", ".join(sorted(unknown)))
    for key, value in values.items():
        merged[key] = value
    topics = active_topics(merged["scan_topics"])
    map_topic = one_topic(merged["map_topic"])
    if not map_topic:
        raise ValueError("map_topic 不能为空")
    resolution = positive("resolution", merged["resolution"])
    width = positive("width_m", merged["width_m"])
    height = positive("height_m", merged["height_m"])
    for name, meters in (("width_m", width), ("height_m", height)):
        count = int(round(meters / resolution))
        if count < 1 or count > 2000:
            raise ValueError(f"{name} 对应的格子数必须在 1 到 2000 之间")
    hit = unit_interval("hit_probability", merged["hit_probability"])
    miss = unit_interval("miss_probability", merged["miss_probability"])
    occupied = unit_interval("occupied_probability", merged["occupied_probability"])
    free = unit_interval("free_probability", merged["free_probability"])
    if hit <= 0.5:
        raise ValueError("hit_probability 必须大于 0.5")
    if miss >= 0.5:
        raise ValueError("miss_probability 必须小于 0.5")
    if not free < occupied:
        raise ValueError("free_probability 必须小于 occupied_probability")
    rate = positive("publish_rate", merged["publish_rate"])
    if rate > 30:
        raise ValueError("publish_rate 最大为 30 Hz")
    return {
        "scan_topics": topics,
        "map_frame": frame_name("map_frame", merged["map_frame"]),
        "base_frame": frame_name("base_frame", merged["base_frame"]),
        "map_topic": map_topic,
        "resolution": resolution,
        "width_m": width,
        "height_m": height,
        "inflation_radius": positive("inflation_radius", merged["inflation_radius"], allow_zero=True),
        "min_range": positive("min_range", merged["min_range"], allow_zero=True),
        "max_range": positive("max_range", merged["max_range"], allow_zero=True),
        "hit_probability": hit,
        "miss_probability": miss,
        "occupied_probability": occupied,
        "free_probability": free,
        "odds_clip": positive("odds_clip", merged["odds_clip"]),
        "publish_rate": rate,
        "use_sim_time": bool(merged["use_sim_time"]),
    }

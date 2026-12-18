"""话题与数值参数的检查。不依赖 ROS。"""
from __future__ import annotations

import math


def one_topic(name, value):
    """空白表示不订阅。返回去掉首尾空白后的话题名。"""
    if value is None:
        return ""
    if not isinstance(value, str):
        raise ValueError(f"{name} 必须是字符串")
    text = value.strip()
    if any(ch.isspace() for ch in text):
        raise ValueError(f"{name} 不能包含空白")
    return text


def topic_list(values):
    """接受单个字符串或字符串列表。保留空字符串，便于配置里按位置预留接口。"""
    if values is None:
        return []
    if isinstance(values, str):
        values = [values]
    return [one_topic("话题", item) for item in values]


def active_topics(values):
    """去掉空接口并去重，保留顺序。"""
    names = []
    seen = set()
    for name in topic_list(values):
        if name and name not in seen:
            seen.add(name)
            names.append(name)
    return names


def camera_pairs(image, depth, images, depths):
    """第 i 路彩色图与第 i 路深度图成对。两边都留空的接口不订阅。"""
    image_slots = topic_list(images)
    depth_slots = topic_list(depths)
    if not any(image_slots) and not any(depth_slots):
        image_slots = [one_topic("image_topic", image)]
        depth_slots = [one_topic("depth_topic", depth)]
    count = max(len(image_slots), len(depth_slots))
    pairs = []
    seen = set()
    for index in range(count):
        color = image_slots[index] if index < len(image_slots) else ""
        distance = depth_slots[index] if index < len(depth_slots) else ""
        if not color and not distance:
            continue
        if color and color == distance:
            raise ValueError("同一路相机的彩色图和深度图不能是同一个话题")
        key = (color, distance)
        if key in seen:
            continue
        seen.add(key)
        pairs.append(key)
    return pairs


def selection(image, depth, scans, clouds, images=None, depths=None):
    cameras = camera_pairs(image, depth, images, depths)
    scans = active_topics(scans)
    clouds = active_topics(clouds)
    overlap = set(scans) & set(clouds)
    if overlap:
        raise ValueError("激光扫描和点云不能使用同一个话题: " + ", ".join(sorted(overlap)))
    if not cameras and not scans and not clouds:
        raise ValueError("至少填写一路相机、激光或点云。留空的接口不会订阅。")
    return cameras, scans, clouds


# 与 config/view.yaml 一致。文件缺失时节点仍订阅当前差速车已有的传感器。
DEFAULTS = {
    "image_topic": "",
    "depth_topic": "",
    "image_topics": ["/rover/camera/front/image", ""],
    "depth_topics": ["/rover/camera/front/depth_image", ""],
    "scan_topics": ["/rover/lidar/top/scan", ""],
    "cloud_topics": [
        "/rover/lidar/top/points",
        "/rover/camera/front/points",
        "/rover/radar/front/detections",
        "/rover/radar/rear/detections",
        "/rover/radar/front/raw",
        "/rover/radar/rear/raw",
        "",
    ],
    "reliability": "best_effort",
    "stale_sec": 1.0,
    "bev_range_m": 30.0,
    "max_points": 8000,
    "depth_scale": 0.0,
    "depth_clip_m": 10.0,
    # map 让点云留在场地上。改成 base_link 后视角会跟着车体走。
    "fixed_frame": "map",
    "use_sim_time": True,
}


def positive(name, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} 必须是大于 0 的有限数值")
    return float(value)


def depth_scale(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
        raise ValueError("depth_scale 必须是 0（按编码自动）或正数")
    return float(value)


def count_limit(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("max_points 必须是正整数")
    if isinstance(value, float) and not value.is_integer():
        raise ValueError("max_points 必须是正整数")
    number = int(value)
    if number < 1:
        raise ValueError("max_points 必须是正整数")
    return number


def reliability(value):
    if value not in ("best_effort", "reliable"):
        raise ValueError("reliability 只能是 best_effort 或 reliable")
    return value


def _has_topic(value):
    if isinstance(value, str):
        return bool(value.strip())
    if isinstance(value, (list, tuple)):
        return any(isinstance(item, str) and item.strip() for item in value)
    return False


def load_defaults():
    """配置文件优先。文件里一个话题都没有时，保留差速车默认传感器。"""
    from pathlib import Path
    values = dict(DEFAULTS)
    candidates = [Path(__file__).resolve().parents[1] / "config" / "view.yaml"]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.insert(0, Path(get_package_share_directory("sensor_view")) / "config" / "view.yaml")
    except Exception:
        pass
    path = next((item for item in candidates if item.is_file()), None)
    if path is None:
        return values
    try:
        import yaml
        loaded = yaml.safe_load(path.read_text(encoding="utf8"))["sensor_view"]["ros__parameters"]
    except Exception:
        return values
    topic_names = (
        "image_topic", "depth_topic", "image_topics", "depth_topics", "scan_topics", "cloud_topics")
    if not any(_has_topic(loaded.get(name)) for name in topic_names):
        loaded = {name: value for name, value in loaded.items() if name not in topic_names}
    for name in DEFAULTS:
        if name in loaded:
            values[name] = loaded[name]
    return values

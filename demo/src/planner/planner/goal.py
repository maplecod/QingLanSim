"""目标位姿的检查。不依赖 ROS。"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Goal:
    x: float
    y: float
    yaw: float | None


def yaw_of(x, y, z, w):
    """四元数的航向。范数接近 0 表示只给了位置，不要求最终朝向。"""
    if not all(map(math.isfinite, (x, y, z, w))):
        raise ValueError("目标朝向无效")
    norm2 = x * x + y * y + z * z + w * w
    if norm2 < 1e-8:
        return None
    if not 0.95 <= norm2 <= 1.05:
        raise ValueError("目标朝向无效")
    return math.atan2(2 * (w * z + x * y), norm2 - 2 * (y * y + z * z))


def read_goal(frame_id, x, y, qx, qy, qz, qw, map_frame="map"):
    """map 系下的平面目标。z 不参与规划。"""
    if str(frame_id).strip() != map_frame:
        raise ValueError(f"目标坐标系必须是 {map_frame}")
    if not all(map(math.isfinite, (x, y))):
        raise ValueError("目标位置无效")
    return Goal(float(x), float(y), yaw_of(qx, qy, qz, qw))

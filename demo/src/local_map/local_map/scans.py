"""把一帧激光扫描变成地图水平面上的射线端点。不依赖 ROS。"""
from __future__ import annotations

import math

import numpy as np


def _rotation(quaternion):
    x, y, z, w = (float(v) for v in quaternion)
    if not all(map(math.isfinite, (x, y, z, w))):
        raise ValueError("姿态无效")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not 0.95 <= norm <= 1.05:
        raise ValueError("姿态无效")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
        [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
        [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
    ], dtype=np.float64)


def beams(translation, quaternion, ranges, angle_min, angle_increment, range_min, range_max, floor, ceiling):
    """返回传感器原点的水平坐标、端点水平坐标，以及该端点是否为命中。

    floor、ceiling 为 0 时采用消息量程。无回波清到量程末端，不记为命中。
    低于最小量程或非数值的波束丢掉。
    """
    if len(translation) != 3 or len(quaternion) != 4:
        raise ValueError("传感器位姿无效")
    origin = np.asarray(translation, dtype=np.float64)
    if not np.isfinite(origin).all():
        raise ValueError("传感器位置无效")
    rotation = _rotation(quaternion)
    distance = np.asarray(ranges, dtype=np.float64).reshape(-1)
    count = int(distance.shape[0])
    if not math.isfinite(angle_min) or not math.isfinite(angle_increment):
        raise ValueError("激光角度无效")
    if count > 1 and angle_increment == 0:
        raise ValueError("多束激光的角增量不能为 0")
    if not all(map(math.isfinite, (range_min, range_max, floor, ceiling))):
        raise ValueError("量程无效")
    lo = float(range_min)
    hi = float(range_max)
    if floor > 0:
        lo = max(lo, float(floor))
    if ceiling > 0:
        hi = min(hi, float(ceiling))
    if not 0 <= lo < hi:
        raise ValueError("量程无效")
    if count == 0:
        return origin[:2].copy(), np.zeros((0, 2), np.float64), np.zeros(0, np.bool_)
    angles = float(angle_min) + np.arange(count, dtype=np.float64) * float(angle_increment)
    finite = np.isfinite(distance)
    hit = finite & (distance >= lo) & (distance <= hi)
    clear = np.isinf(distance) | (finite & (distance > hi))
    use = hit | clear
    if not np.any(use):
        return origin[:2].copy(), np.zeros((0, 2), np.float64), np.zeros(0, np.bool_)
    length = np.where(hit, distance, hi)
    local = np.zeros((count, 3), np.float64)
    local[:, 0] = length * np.cos(angles)
    local[:, 1] = length * np.sin(angles)
    world = local @ rotation.T + origin
    return origin[:2].copy(), world[use, :2], hit[use]

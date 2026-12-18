"""把标准传感器载荷解码成数组。不依赖 rclpy。

图像返回 BGR，便于直接交给 OpenCV。深度统一成米。
测距结果在消息自己的坐标系里：x 向前，y 向左，单位米。
点云优先使用 x、y。没有这两项时，用 range 与 azimuth：
x = range cos(azimuth)，y = range sin(azimuth)，azimuth 为弧度。
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


_KINDS = {
    1: (np.int8, 1),
    2: (np.uint8, 1),
    3: (np.int16, 2),
    4: (np.uint16, 2),
    5: (np.int32, 4),
    6: (np.uint32, 4),
    7: (np.float32, 4),
    8: (np.float64, 8),
}
_DEPTH = {"32fc1": (np.float32, 4, 1.0), "16uc1": (np.uint16, 2, 0.001), "mono16": (np.uint16, 2, 0.001)}
_VALUES = ("radial_velocity", "velocity", "snr", "intensity", "reflectivity", "range")


@dataclass(frozen=True)
class Field:
    name: str
    offset: int
    datatype: int
    count: int = 1


@dataclass(frozen=True)
class Cloud:
    xy: np.ndarray
    values: np.ndarray | None
    value_name: str


def _u8(data):
    if isinstance(data, np.ndarray) and data.dtype == np.uint8:
        raw = data.reshape(-1)
    else:
        view = memoryview(data)
        raw = np.frombuffer(view if view.format == "B" else view.cast("B"), dtype=np.uint8)
    return raw


def _rows(data, height, step):
    if not isinstance(height, (int, np.integer)) or not isinstance(step, (int, np.integer)):
        raise ValueError("图像尺寸无效")
    height, step = int(height), int(step)
    if height <= 0 or step <= 0:
        raise ValueError("图像尺寸无效")
    raw = _u8(data)
    need = step * height
    if raw.size < need:
        raise ValueError("图像缓冲区短于步长乘高度")
    return raw[:need].reshape(height, step)


def image_bgr(data, height, width, step, encoding):
    """彩色或灰度图转成自己拥有的 BGR uint8 数组。"""
    if not isinstance(width, (int, np.integer)) or int(width) <= 0:
        raise ValueError("图像宽度无效")
    width = int(width)
    enc = encoding.lower()
    channels = {"rgb8": 3, "bgr8": 3, "8uc3": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError("不支持的图像编码 " + encoding)
    rows = _rows(data, height, step)
    if step < width * channels:
        raise ValueError("图像步长小于一行像素")
    if enc == "mono8":
        gray = rows[:, :width]
        return np.repeat(gray[:, :, None], 3, axis=2)
    pixels = rows[:, :width * channels].reshape(height, width, channels)
    if enc == "rgb8":
        ordered = pixels[:, :, ::-1]
    elif enc == "rgba8":
        ordered = pixels[:, :, 2::-1]
    elif enc == "bgra8":
        ordered = pixels[:, :, :3]
    else:
        ordered = pixels[:, :, :3]
    return np.array(ordered, dtype=np.uint8, copy=True)


def depth_meters(data, height, width, step, encoding, is_bigendian, scale):
    """深度图转成米。scale 为 0 时，32FC1 按米，16UC1 与 mono16 按毫米。"""
    if not isinstance(width, (int, np.integer)) or int(width) <= 0:
        raise ValueError("深度宽度无效")
    width = int(width)
    enc = encoding.lower()
    if enc not in _DEPTH:
        raise ValueError("不支持的深度编码 " + encoding)
    if isinstance(scale, bool) or not isinstance(scale, (int, float)) or not math.isfinite(scale) or scale < 0:
        raise ValueError("depth_scale 无效")
    base, item, auto = _DEPTH[enc]
    rows = _rows(data, height, step)
    if step < width * item:
        raise ValueError("深度步长小于一行像素")
    endian = ">" if is_bigendian else "<"
    dtype = np.dtype(base).newbyteorder(endian)
    body = np.ascontiguousarray(rows[:, :width * item]).view(dtype).reshape(height, width)
    factor = np.float32(auto if scale == 0 else scale)
    meters = np.empty(body.shape, np.float32)
    np.multiply(body, factor, out=meters, casting="unsafe")
    return meters


def depth_visual(meters, clip_m):
    """把米制深度画成 BGR。非正值、非有限值和超过 clip 的像素为暗色。"""
    if not math.isfinite(clip_m) or clip_m <= 0:
        raise ValueError("depth_clip_m 必须大于 0")
    depth = np.asarray(meters, dtype=np.float32)
    if depth.ndim != 2:
        raise ValueError("深度必须是二维数组")
    valid = np.isfinite(depth) & (depth > 0) & (depth <= clip_m)
    tone = np.zeros(depth.shape, np.float32)
    tone[valid] = depth[valid] / np.float32(clip_m)
    image = np.empty(depth.shape + (3,), np.uint8)
    image[:, :, 0] = (255 * (1 - tone)).astype(np.uint8)
    image[:, :, 1] = (255 * (1 - np.abs(tone - 0.5) * 2)).astype(np.uint8)
    image[:, :, 2] = (255 * tone).astype(np.uint8)
    image[~valid] = (24, 24, 24)
    return image


def scan_xy(ranges, angle_min, angle_increment, range_min, range_max):
    """LaserScan 转成传感器系 xy。丢掉非有限值；量程上下限有效时再按量程过滤。"""
    distance = np.asarray(ranges, dtype=np.float64)
    if distance.ndim != 1:
        raise ValueError("激光扫描必须是一维距离数组")
    if not math.isfinite(angle_min) or not math.isfinite(angle_increment):
        raise ValueError("激光角度无效")
    count = distance.shape[0]
    if count == 0:
        return np.zeros((0, 2), np.float32)
    angles = angle_min + np.arange(count, dtype=np.float64) * angle_increment
    keep = np.isfinite(distance) & (distance >= 0)
    if math.isfinite(range_min) and math.isfinite(range_max) and range_max > range_min:
        keep &= (distance >= range_min) & (distance <= range_max)
    distance = distance[keep]
    angles = angles[keep]
    points = np.empty((distance.shape[0], 2), np.float32)
    points[:, 0] = distance * np.cos(angles)
    points[:, 1] = distance * np.sin(angles)
    return points


def _body(data, width, height, point_step, row_step):
    if any(not isinstance(v, (int, np.integer)) for v in (width, height, point_step, row_step)):
        raise ValueError("点云尺寸无效")
    width, height, point_step, row_step = (int(v) for v in (width, height, point_step, row_step))
    if width < 0 or height < 0 or point_step <= 0 or row_step < width * point_step:
        raise ValueError("点云尺寸无效")
    if width == 0 or height == 0:
        return np.zeros((0, point_step), np.uint8)
    raw = _u8(data)
    need = row_step * height
    if raw.size < need:
        raise ValueError("点云缓冲区短于行步长乘高度")
    rows = raw[:need].reshape(height, row_step)
    used = rows[:, :width * point_step]
    return np.ascontiguousarray(used).reshape(height * width, point_step)


def _field(fields, name):
    found = [field for field in fields if field.name == name]
    if not found:
        return None
    field = found[0]
    if field.count != 1:
        raise ValueError(f"字段 {name} 必须是标量")
    if field.datatype not in _KINDS:
        raise ValueError(f"字段 {name} 的类型无法读取")
    return field


def _column(body, field, is_bigendian):
    base, size = _KINDS[field.datatype]
    if field.offset < 0 or field.offset + size > body.shape[1]:
        raise ValueError(f"字段 {field.name} 超出点步长")
    dtype = np.dtype(base).newbyteorder(">" if is_bigendian else "<")
    chunk = np.ascontiguousarray(body[:, field.offset:field.offset + size])
    return chunk.view(dtype).reshape(-1).astype(np.float64, copy=False)


def cloud_xy(data, width, height, point_step, row_step, fields, is_bigendian, max_points):
    """PointCloud2 转成传感器系 xy，并选出一个可用于着色的标量列。"""
    if not isinstance(max_points, int) or isinstance(max_points, bool) or max_points < 1:
        raise ValueError("max_points 必须是正整数")
    body = _body(data, width, height, point_step, row_step)
    x_field, y_field = _field(fields, "x"), _field(fields, "y")
    if x_field is not None and y_field is not None:
        horizontal = _column(body, x_field, is_bigendian)
        vertical = _column(body, y_field, is_bigendian)
    else:
        range_field, azimuth_field = _field(fields, "range"), _field(fields, "azimuth")
        if range_field is None or azimuth_field is None:
            raise ValueError("点云需要 x 和 y，或者 range 和 azimuth")
        distance = _column(body, range_field, is_bigendian)
        azimuth = _column(body, azimuth_field, is_bigendian)
        horizontal = distance * np.cos(azimuth)
        vertical = distance * np.sin(azimuth)
    value_name = ""
    column = None
    for name in _VALUES:
        field = _field(fields, name)
        if field is not None:
            column = _column(body, field, is_bigendian)
            value_name = name
            break
    keep = np.isfinite(horizontal) & np.isfinite(vertical)
    points = np.column_stack((horizontal[keep], vertical[keep])).astype(np.float32, copy=False)
    values = None if column is None else column[keep].astype(np.float32, copy=False)
    if points.shape[0] > max_points:
        stride = int(math.ceil(points.shape[0] / max_points))
        points = points[::stride]
        if values is not None:
            values = values[::stride]
    return Cloud(np.ascontiguousarray(points), None if values is None else np.ascontiguousarray(values), value_name)

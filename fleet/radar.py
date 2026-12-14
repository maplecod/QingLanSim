"""毫米波雷达的检测级近似模型，输入为独立视场的 GPU 射线点云。

仅近似几何可见性、有限距离角度分辨率与等效信噪比。不模拟电磁波、
材质雷达截面、穿透、多径和真实多普勒。此模块可在没有 ROS 的机器上测试。
"""
from array import array
from collections import defaultdict
from math import atan2, cos, floor, hypot, isfinite, isnan, log10, nan, radians, sin
from random import Random
from struct import Struct


# 传感器系 X 向前、Y 向左、Z 向上。角度为弧度，信噪比为 dB。
# 速度为连续帧估计的相对距离变化率，单位 m/s。正值远离，负值接近。
FIELDS = ("x", "y", "z", "range", "azimuth", "elevation", "radial_velocity", "snr")
RECORD = Struct("<8f")
DEFAULTS = dict(min_range=0.25, max_range=60.0, rate=12.0, range_resolution=0.15,
                azimuth_resolution_deg=3.0, elevation_resolution_deg=5.0,
                noise_std=0.025, min_snr_db=8.0, velocity_limit=12.0,
                seed=41, max_returns=256)


def xyz_from_cloud(msg):
    """按字段偏移和行步幅读取，支持大小端和额外字段，不假设每点恰好 12 字节。"""
    if msg.width == 0 or msg.height == 0:
        return
    stride = int(msg.point_step)
    row = int(msg.row_step)
    raw = memoryview(msg.data).cast("B")
    if stride <= 0 or row < msg.width * stride or len(raw) < row * msg.height:
        raise ValueError("PointCloud2 行宽、点步幅或缓冲区长度无效")
    endian = ">" if msg.is_bigendian else "<"
    fields = {f.name: f for f in msg.fields}
    parsers = []
    for name in "xyz":
        field = fields.get(name)
        if field is None or field.datatype not in (7, 8) or field.count != 1:
            raise ValueError(f"点云缺少标量浮点字段 {name}")
        reader = Struct(endian + ("f" if field.datatype == 7 else "d"))
        if field.offset < 0 or field.offset + reader.size > stride:
            raise ValueError(f"点云字段 {name} 偏移越界")
        parsers.append((reader.unpack_from, field.offset))
    (px, ox), (py, oy), (pz, oz) = parsers
    for j in range(msg.height):
        base = j * row
        for i in range(base, base + stride * msg.width, stride):
            yield px(raw, i + ox)[0], py(raw, i + oy)[0], pz(raw, i + oz)[0]


class RadarModel:
    """每台雷达独立持有随机数和帧历史，输入点已处于该传感器坐标系。"""

    def __init__(self, spec):
        cfg = {**DEFAULTS, **spec}
        for key in DEFAULTS:
            if (isinstance(cfg[key], bool) or not isinstance(cfg[key], (int, float))
                    or not isfinite(cfg[key])):
                raise ValueError(f"{key} 必须是有限数值")
        if not 0 <= cfg["min_range"] < cfg["max_range"]:
            raise ValueError("雷达量程无效")
        if not isinstance(cfg["max_returns"], int) or cfg["max_returns"] < 1:
            raise ValueError("max_returns 必须是正整数")
        if not isinstance(cfg["seed"], int):
            raise ValueError("seed 必须为整数")
        for key in ("rate", "range_resolution", "azimuth_resolution_deg",
                    "elevation_resolution_deg", "velocity_limit"):
            if cfg[key] <= 0:
                raise ValueError(f"{key} 必须大于 0")
        if cfg["noise_std"] < 0:
            raise ValueError("noise_std 不能为负")
        self.cfg = cfg
        self.da = radians(cfg["azimuth_resolution_deg"])
        self.de = radians(cfg["elevation_resolution_deg"])
        self.random = Random(cfg["seed"])
        self.last_ns = None
        self.history = {}

    def _cells(self, points):
        cfg = self.cfg
        lo, hi, dr = cfg["min_range"], cfg["max_range"], cfg["range_resolution"]
        accum = {}
        for x, y, z in points:
            if not (isfinite(x) and isfinite(y) and isfinite(z)):
                continue
            xy = hypot(x, y)
            r = hypot(xy, z)
            if r <= 0 or not lo <= r <= hi:
                continue
            a = floor(atan2(y, x) / self.da + .5)
            e = floor(atan2(z, xy) / self.de + .5)
            k = floor(r / dr + .5)
            total, count = accum.get((a, e, k), (0., 0))
            accum[(a, e, k)] = total + r, count + 1
        returns = []
        for (a, e, k), (total, count) in accum.items():
            true_range = total / count
            # 等效点散射体的简化功率模型：10 m 处 40 dB，回波按距离四次方衰减。
            # 同单元采样增益封顶，避免仅调高射线密度就无限增大信号。
            snr = 40. - 40. * log10(max(true_range, .1) / 10.) + min(4., 10. * log10(count))
            if snr >= cfg["min_snr_db"]:
                returns.append((snr, a, e, k, true_range))
        # 先保留信号最强的单元，返回顺序固定，便于重放。
        returns.sort(key=lambda t: (-t[0], t[1], t[2], t[3]))
        return returns[:cfg["max_returns"]]

    def process(self, points, stamp_ns):
        """返回每点 8 个浮点值。时间单位为纳秒，以传感器采样时间为准。"""
        cfg = self.cfg
        cells = self._cells(points)
        current = defaultdict(list)
        for _, a, e, _, r in cells:
            current[(a, e)].append(r)
        dt = 0.0 if self.last_ns is None else (stamp_ns - self.last_ns) * 1e-9
        # 丢帧、倒带、重复时刻、异常短间隔均不估速。绝对时间不参与距离计算。
        usable = .1 <= dt * cfg["rate"] <= 2.5
        if dt < 0:
            self.random.seed(cfg["seed"])
        limit = dt * cfg["velocity_limit"]
        result = []
        for snr, a, e, k, raw_range in cells:
            speed = nan
            if usable:
                # 只接受同角度单元内双向唯一的关联。换角、遮挡或多解时不填零。
                # 使用合并前的平均距离，避免量化台阶和显示噪声制造速度尖峰。
                prev = [r for r in self.history.get((a, e), ())
                        if abs(raw_range - r) <= limit + 1e-10]
                if len(prev) == 1:
                    peers = [r for r in current[(a, e)] if abs(prev[0] - r) <= limit + 1e-10]
                    if len(peers) == 1:
                        speed = (raw_range - prev[0]) / dt
            r = k * cfg["range_resolution"] + self.random.gauss(0, cfg["noise_std"])
            r = min(cfg["max_range"], max(cfg["min_range"], r))
            az, elev = a * self.da, e * self.de
            horizontal = r * cos(elev)
            result.append((horizontal * cos(az), horizontal * sin(az), r * sin(elev),
                           r, az, elev, speed, snr))
        self.last_ns, self.history = stamp_ns, current
        return result


def _cloud(records, stamp, frame, cloud_type, field_type):
    out = cloud_type()
    out.header.stamp = stamp
    out.header.frame_id = frame
    out.height, out.width = 1, len(records)
    out.is_bigendian = False
    out.is_dense = all(not isnan(record[6]) for record in records)
    out.point_step = RECORD.size
    out.row_step = RECORD.size * out.width
    out.fields = [field_type(name=name, offset=i*4, datatype=field_type.FLOAT32, count=1)
                  for i, name in enumerate(FIELDS)]
    out.data = array("B", b"".join(RECORD.pack(*r) for r in records))
    return out


class RadarEndpoint:
    def __init__(self, node, spec):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2, PointField
        self.cloud_type, self.field_type = PointCloud2, PointField
        self.frame = spec["frame"]
        self.logger = node.get_logger()
        self.model = RadarModel(spec)
        self.topic = spec["topic"].rstrip("/")
        self.publisher = node.create_publisher(PointCloud2, self.topic + "/detections", 5)
        self.subscriber = node.create_subscription(
            PointCloud2, self.topic + "/raw", self._receive, qos_profile_sensor_data)
        self.warned = False

    def _receive(self, msg):
        timestamp = msg.header.stamp
        ns = timestamp.sec * 1_000_000_000 + timestamp.nanosec
        try:
            rows = self.model.process(xyz_from_cloud(msg), ns)
        except (ValueError, TypeError, BufferError) as exc:
            if not self.warned:
                self.logger.warning(f"{self.topic}/raw 点云解析失败，丢弃此帧：{exc}")
            self.warned = True
            self.model.last_ns = None
            return
        self.warned = False
        self.publisher.publish(_cloud(rows, timestamp, self.frame, self.cloud_type, self.field_type))


def attach(node, spec):
    """订阅 topic/raw，发布 topic/detections。调用方保留返回值以便管理实例。"""
    return RadarEndpoint(node, spec)

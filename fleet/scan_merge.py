"""将两部水平单线雷达的实测端点变换到同一车体系虚拟帧。

点云保留两台雷达的所有有效端点。扫描按方位分箱取最近端点，不填补空箱。
由于两个物理原点不同，虚拟扫描的空箱和射线内部都不能用于推断可通行区域。
需要清除栅格或进行射线追踪时，请分别使用两份原始扫描及其各自的 TF。
"""
from array import array
from functools import partial
from math import atan2, cos, floor, hypot, inf, isfinite, pi, sin
from struct import Struct

FRAME = 'lidar_top'
PREFIX = '/car/lidar/top'
SOURCES = ('lidar_front', 'lidar_rear')
BINS = 720
STEP = 2*pi/BINS
XYZ = Struct('<fff')


def _sources(cfg):
    table = {s['name']:s for s in cfg['sensors'] if s.get('enabled', True)}
    return tuple(table[name] for name in SOURCES)


def merge_enabled(cfg):
    """由已解析的传感器配置判断兼容输出是否可用，保留用户自定义话题。"""
    for s in cfg['sensors']:
        if not s.get('enabled', True):
            continue
        topic = s['topic']
        if (FRAME in (s['name'], s.get('frame'), s.get('optical'))
                or topic == PREFIX or topic.startswith(PREFIX+'/')):
            return False
    try:
        front, rear = _sources(cfg)
    except KeyError:
        return False
    for s in (front, rear):
        if s['kind'] != 'lidar' or s['vertical_samples'] != 1:
            return False
        if any(abs(v) > 1e-9 for v in s['rpy'][:2]):
            return False
    return (front['rate'] == rear['rate'] and front['topic'] != rear['topic']
            and abs(front['xyz'][2]-rear['xyz'][2]) < 1e-9)


def origin(cfg):
    """虚拟帧相对于 base_link 的位置，三个轴与车体平行。"""
    return (.36, 0., _sources(cfg)[0]['xyz'][2])


class ExactPair:
    """每个输入最多缓存四帧。仅同一仿真纳秒配对，回退时清空两路缓存。"""
    def __init__(self):
        self.prev = [None, None]
        self.buffers = [{}, {}]

    def push(self, side, stamp_ns, msg):
        previous = self.prev[side]
        if previous == stamp_ns:
            return None
        if previous is not None and stamp_ns < previous:
            self.prev = [None, None]
            self.buffers = [{}, {}]
        self.prev[side] = stamp_ns
        current, other = self.buffers[side], self.buffers[1-side]
        current[stamp_ns] = msg
        if len(current) > 4:
            del current[next(iter(current))]
        if stamp_ns not in other:
            return None
        pair = tuple(queue[stamp_ns] for queue in self.buffers)
        for queue in self.buffers:
            for key in tuple(queue):
                if key <= stamp_ns:
                    del queue[key]
        return pair


def project(cfg, scans):
    """输入按前、后顺序排列的 LaserScan，输出分箱距离、原始投影端点和最大半径。"""
    ox, oy, _ = origin(cfg)
    limit = 0.
    bins = [inf]*BINS
    points = []
    scans = tuple(scans)
    if len(scans) != len(SOURCES):
        raise ValueError('合并扫描需要前后两帧')
    for sensor, scan in zip(_sources(cfg), scans):
        if not all(isfinite(x) for x in (scan.angle_min, scan.angle_increment,
                                         scan.range_min, scan.range_max)):
            raise ValueError('激光扫描角度或量程无效')
        dx, dy = sensor['xyz'][0]-ox, sensor['xyz'][1]-oy
        direction = sensor['rpy'][2] + scan.angle_min
        limit = max(limit, scan.range_max + hypot(dx,dy))
        for index, distance in enumerate(scan.ranges):
            if not (isfinite(distance) and scan.range_min <= distance <= scan.range_max):
                continue
            angle = direction + index*scan.angle_increment
            x = dx + distance*cos(angle)
            y = dy + distance*sin(angle)
            points.append((x, y, 0.))
            r = hypot(x,y)
            if r > 0.:
                k = floor((atan2(y,x)+pi)/STEP + .5) % BINS
                bins[k] = min(bins[k], r)
    return bins, points, limit


class ScanMerger:
    def __init__(self, node, cfg):
        from rclpy.qos import qos_profile_sensor_data as qos
        from sensor_msgs.msg import LaserScan, PointCloud2, PointField
        self.node = node
        self.cfg = cfg
        self.sync = ExactPair()
        self.period = 1./_sources(cfg)[0]['rate']
        self.scan_type = LaserScan
        self.cloud_type = PointCloud2
        self.fields = [PointField(name=c, offset=i*4, datatype=PointField.FLOAT32, count=1)
                       for i,c in enumerate('xyz')]
        self.scan_pub = node.create_publisher(LaserScan, PREFIX+'/scan', qos)
        self.cloud_pub = node.create_publisher(PointCloud2, PREFIX+'/points', qos)
        self.subscriptions = [
            node.create_subscription(LaserScan, s['topic']+'/scan', partial(self.receive,i), qos)
            for i,s in enumerate(_sources(cfg))]

    def receive(self, side, msg):
        stamp = msg.header.stamp
        pair = self.sync.push(side, stamp.sec*1_000_000_000+stamp.nanosec, msg)
        if pair is None:
            return
        try:
            bins, points, limit = project(self.cfg, pair)
        except ValueError as exc:
            self.node.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        out = self.scan_type()
        out.header.frame_id = FRAME
        out.header.stamp = stamp
        out.angle_min = -pi
        out.angle_max = pi-STEP
        out.angle_increment = STEP
        out.scan_time = self.period
        out.time_increment = 0.
        # 量程相对于虚拟原点，单个物理雷达的截断范围已在投影前处理。
        out.range_min = 0.
        out.range_max = limit
        out.ranges = array('f',bins)
        self.scan_pub.publish(out)
        cloud = self.cloud_type()
        cloud.header = out.header
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = self.fields
        cloud.is_bigendian = False
        cloud.is_dense = True
        cloud.point_step = XYZ.size
        cloud.row_step = XYZ.size*cloud.width
        cloud.data = array('B',b''.join(XYZ.pack(*p) for p in points))
        self.cloud_pub.publish(cloud)


def attach(node, cfg):
    """由传感器进程调用，调用者持有返回对象。"""
    return ScanMerger(node,cfg) if merge_enabled(cfg) else None

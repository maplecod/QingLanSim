"""Gazebo Classic 地面车原生 ROS 1 节点。控制和感知各自处理时间与回调。"""
import argparse
import json
import os
from functools import partial
from math import pi
from pathlib import Path
from threading import Event, Lock, RLock
import time
from types import SimpleNamespace

from fleet import perception, radar, scan_merge
from fleet.controller import CHANNELS, Controller
from qinglan_io.channels import velocity
from qinglan_rover.controller import RoverController
from qinglan_rover.node import static_transforms as rover_transforms
from . import GROUND, LEGS, WHEELED


class Drive:
    """rospy 的指令、里程计和看门狗可能在三个线程中同时运行。"""

    def __init__(self, ros, kind, params):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Float64

        if kind not in WHEELED:
            raise ValueError("此机型不使用车速控制器")
        self.ros = ros
        self.twist = Twist
        self.scalar = Float64
        self.rover = kind == "rover"
        self.lock = RLock()
        self.enabled = True
        self.stopped = Event()
        if self.rover:
            self.ctrl = RoverController(params)
            self.pub = ros.Publisher("/rover/drive", Twist, queue_size=1)
        else:
            self.ctrl = Controller(params)
            self.pubs = [ros.Publisher("/" + kind + "/actuator/" + name, Float64, queue_size=1)
                         for name in CHANNELS]
            self.odom = ros.Subscriber("/" + kind + "/odom", Odometry, self.feedback, queue_size=1,
                                       tcp_nodelay=True)
        self.sub = ros.Subscriber(velocity(kind).topic, Twist, self.command, queue_size=1,
                                  tcp_nodelay=True)

    def command(self, msg):
        with self.lock:
            if self.enabled and not self.stopped.is_set():
                self.ctrl.command(msg.linear.x, msg.angular.z, time.monotonic())

    def enable(self, request):
        # 墙钟回调在 Gazebo 暂停时仍会运行。边界两侧清空旧速度和 PI 积分。
        with self.lock:
            self.enabled = request.data and not self.stopped.is_set()
            self.ctrl.reset()
            if self.rover:
                self.pub.publish(self.twist())
            else:
                self.publish_car(self.ctrl.target)
            return True, ""

    def publish_car(self, target):
        for pub, value in zip(self.pubs, target.outputs()):
            pub.publish(self.scalar(data=float(value)))

    def feedback(self, msg):
        with self.lock:
            if self.enabled and not self.stopped.is_set():
                twist = msg.twist.twist
                self.publish_car(self.ctrl.feedback(twist.linear.x, twist.angular.z,
                                                     msg.header.stamp.to_sec(), time.monotonic()))

    def tick(self):
        with self.lock:
            if self.stopped.is_set() or not self.enabled:
                return
            now = time.monotonic()
            if self.rover:
                sim = self.ros.Time.now().to_sec()
                out = self.twist()
                out.linear.x, out.angular.z = self.ctrl.sample(now, sim, ros_clock=True)
                self.pub.publish(out)
            elif self.ctrl.stale(now):
                self.publish_car(self.ctrl.tick(now))

    def stop(self):
        with self.lock:
            if self.stopped.is_set():
                return
            self.stopped.set()
            self.ctrl.reset()
            if self.rover:
                self.pub.publish(self.twist())
            else:
                self.publish_car(self.ctrl.target)

    def run(self):
        # 不使用 rospy.Timer，仿真暂停时 /clock 停止也必须按墙钟清除过期速度。
        period = .04 if self.rover else .025
        while not self.stopped.wait(period) and not self.ros.is_shutdown():
            self.tick()


def static_frames(ros, kind, sensors):
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster

    transforms = (rover_transforms(sensors) if kind == "rover" else
                  perception.static_transforms(sensors, merge=kind == "car"))
    broadcaster = StaticTransformBroadcaster()
    frames = []
    stamp = ros.Time.now()
    for parent, child, xyz, quat in transforms:
        msg = TransformStamped()
        msg.header.stamp, msg.header.frame_id = stamp, parent
        msg.child_frame_id = child
        t, q = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = xyz
        q.x, q.y, q.z, q.w = quat
        frames.append(msg)
    if frames:
        # ROS 1 的 /tf_static 每个发布者只锁存最后一条消息。
        broadcaster.sendTransform(frames)
    return broadcaster


def xyz_cloud(stamp, frame, width, height, payload, dense):
    from sensor_msgs.msg import PointCloud2, PointField

    out = PointCloud2()
    out.header.stamp, out.header.frame_id = stamp, frame
    out.height, out.width = height, width
    out.is_bigendian, out.is_dense = False, dense
    out.point_step, out.row_step = 12, width * 12
    out.fields = [PointField(name=c, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, c in enumerate("xyz")]
    out.data = payload
    return out


class Radar:
    def __init__(self, ros, sensor):
        from sensor_msgs.msg import PointCloud2, PointField

        self.ros, self.sensor = ros, sensor
        self.cloud, self.field = PointCloud2, PointField
        self.model = radar.RadarModel(sensor)
        self.lock = Lock()
        topic = sensor["topic"]
        self.pub = ros.Publisher(topic + "/detections", PointCloud2, queue_size=2)
        size = sensor["horizontal_samples"] * sensor["vertical_samples"] * 16 + 65536
        self.sub = ros.Subscriber(topic + "/raw", PointCloud2, self.receive,
                                  queue_size=1, buff_size=size)

    def receive(self, msg):
        stamp = msg.header.stamp
        with self.lock:
            try:
                rows = self.model.process(radar.xyz_from_cloud(msg), stamp.to_nsec())
            except (ValueError, TypeError, BufferError) as exc:
                self.model.last_ns = None
                self.ros.logwarn_throttle(5., "无效雷达点云 %s" % exc)
                return
            cloud = radar._cloud(rows, stamp, self.sensor["frame"], self.cloud, self.field)
            # Noetic 的 uint8[] 序列化接受 bytes。
            cloud.data = bytes(cloud.data)
            self.pub.publish(cloud)


class Depth:
    def __init__(self, ros, sensor):
        from sensor_msgs.msg import CameraInfo, Image, PointCloud2

        self.ros, self.sensor = ros, sensor
        self.info = None
        topic = sensor["topic"]
        self.pub = ros.Publisher(topic + "/points", PointCloud2, queue_size=1)
        self.cam = ros.Subscriber(topic + "/camera_info", CameraInfo, self.calibration, queue_size=1)
        size = sensor["width"] * sensor["height"] * 4 + 65536
        self.sub = ros.Subscriber(topic + "/depth_image", Image, self.receive,
                                  queue_size=1, buff_size=size)

    def calibration(self, msg):
        # 转成不可变的内参快照，避免图像回调读取一半更新的矩阵。
        self.info = SimpleNamespace(width=msg.width, height=msg.height, k=tuple(msg.K))

    def receive(self, msg):
        info = self.info
        if info is None or self.pub.get_num_connections() == 0:
            return
        sensor = self.sensor
        try:
            xyz = perception.project(msg, info, sensor["min_range"], sensor["max_range"])
        except (ValueError, TypeError, BufferError, IndexError) as exc:
            self.ros.logwarn_throttle(5., "无效深度图或内参 %s" % exc)
            return
        self.pub.publish(xyz_cloud(msg.header.stamp, sensor["optical"], msg.width, msg.height,
                                   xyz.tobytes(), False))


class ScanPair:
    """Classic 两个 RaySensor 可能跨物理步采样。只使用 2 ms 内唯一的最近帧。"""
    def __init__(self):
        self.previous = [None, None]
        self.buffers = [{}, {}]

    def push(self, side, msg):
        t = msg.header.stamp.to_nsec()
        prev = self.previous[side]
        if prev == t:
            return None
        if prev is not None and t < prev:
            self.previous = [None, None]
            self.buffers = [{}, {}]
        self.previous[side] = t
        mine, other = self.buffers[side], self.buffers[1 - side]
        mine[t] = msg
        if len(mine) > 4:
            del mine[next(iter(mine))]
        if not other:
            return None
        nearest = min(other, key=lambda x: abs(t - x))
        if abs(nearest - t) > 2_000_000:
            return None
        keys = (t, nearest) if side == 0 else (nearest, t)
        pair = tuple(self.buffers[i][key] for i, key in enumerate(keys))
        # 同一物理扫描不重复使用，同步成功后淘汰两路更老的缓存。
        for i, limit in enumerate(keys):
            for key in tuple(self.buffers[i]):
                if key <= limit:
                    del self.buffers[i][key]
        return pair


class MergedScan:
    def __init__(self, ros, cfg):
        from sensor_msgs.msg import LaserScan, PointCloud2

        self.ros, self.cfg, self.scan_type = ros, cfg, LaserScan
        self.lock = Lock()
        self.sync = ScanPair()
        sensors = {s["name"]: s for s in cfg["sensors"]}
        sources = [sensors[name] for name in scan_merge.SOURCES]
        self.period = 1. / sources[0]["rate"]
        self.scans = ros.Publisher(scan_merge.PREFIX + "/scan", LaserScan, queue_size=2)
        self.points = ros.Publisher(scan_merge.PREFIX + "/points", PointCloud2, queue_size=2)
        self.subs = [ros.Subscriber(s["topic"] + "/scan", LaserScan, partial(self.receive, index),
                                    queue_size=4, buff_size=max(65536, s["horizontal_samples"] * 16))
                     for index, s in enumerate(sources)]

    def receive(self, side, msg):
        with self.lock:
            pair = self.sync.push(side, msg)
            if pair is None:
                return
            stamp = max((s.header.stamp for s in pair), key=lambda s: s.to_nsec())
            try:
                bins, points, limit = scan_merge.project(self.cfg, pair)
            except ValueError as exc:
                self.ros.logwarn_throttle(5., str(exc))
                return
            out = self.scan_type()
            out.header.stamp, out.header.frame_id = stamp, scan_merge.FRAME
            out.angle_min, out.angle_max, out.angle_increment = -pi, pi - scan_merge.STEP, scan_merge.STEP
            out.scan_time, out.time_increment = self.period, 0.
            out.range_min, out.range_max, out.ranges = 0., limit, bins
            self.scans.publish(out)
            payload = b"".join(scan_merge.XYZ.pack(*p) for p in points)
            self.points.publish(xyz_cloud(stamp, scan_merge.FRAME, len(points), 1, payload, True))


def attach_sensors(ros, kind, cfg):
    devices = [static_frames(ros, kind, cfg["sensors"])]
    if kind == "car" and scan_merge.merge_enabled(cfg):
        devices.append(MergedScan(ros, cfg))
    for sensor in cfg["sensors"]:
        if sensor["kind"] == "mmwave":
            devices.append(Radar(ros, sensor))
        elif sensor["kind"] == "depth":
            devices.append(Depth(ros, sensor))
    return devices


def main():
    import rospy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=GROUND)
    parser.add_argument("devices", type=Path)
    args = parser.parse_args(rospy.myargv()[1:])
    cfg = json.loads(args.devices.read_text(encoding="utf8"))
    rospy.init_node("qinglan_ground")
    devices = attach_sensors(rospy, args.kind, cfg)
    if args.kind in LEGS:
        # 姿态伺服和关节反馈由 Classic 的物理步直接驱动，Python 端只处理传感器。
        rospy.loginfo("已接入 %s 的 %d 组感知与静态变换", args.kind, len(devices))
        rospy.spin()
        return
    drive = Drive(rospy, args.kind, cfg["vehicle"])
    if os.getenv("QINGLAN_CLASSIC_SESSION"):
        from std_srvs.srv import SetBool
        drive.enabled = False
        drive.gate = rospy.Service(os.environ["QINGLAN_CLASSIC_SESSION"] + "/enable_drive",
                                   SetBool, drive.enable)
    rospy.on_shutdown(drive.stop)
    rospy.loginfo("已接入 %s，启动 %d 组感知与静态变换", args.kind, len(devices))
    try:
        drive.run()
    finally:
        drive.stop()


if __name__ == "__main__":
    main()

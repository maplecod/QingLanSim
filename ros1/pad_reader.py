"""Noetic 下视相机双尺度 ArUco 识别。仅发布降落板观测，不发送飞行控制。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import math
import sys
from threading import RLock
import time
from types import SimpleNamespace

from qinglan_io.channels import pad_results
from tools import read_pad


def detector_for(cv2):
    """旧版 OpenCV 可能只提供 Dictionary_get 和工厂式的检测参数构造函数。"""
    ar = getattr(cv2, "aruco", None)
    if ar is not None and not hasattr(ar, "ArucoDetector"):
        api = SimpleNamespace(**vars(ar))
        if not hasattr(api, "getPredefinedDictionary"):
            api.getPredefinedDictionary = ar.Dictionary_get
        if hasattr(api, "DetectorParameters_create"):
            api.DetectorParameters = api.DetectorParameters_create
        return read_pad.make_detector(SimpleNamespace(aruco=api))
    return read_pad.make_detector(cv2)


class _Log:
    """只为复用识别核心中的状态和错误日志提供适配。"""
    def __init__(self, ros):
        self.ros = ros

    def get_logger(self):
        return self

    def info(self, text, throttle_duration_sec):
        self.ros.loginfo_throttle(throttle_duration_sec, text)

    def warning(self, text, throttle_duration_sec):
        self.ros.logwarn_throttle(throttle_duration_sec, text)


class Reader(read_pad.PadReader):
    """复用单帧计算、单任务丢帧策略、过期检查与七种结果消息的填充。"""
    def __init__(self, ros, worker, cv2, detector, topic, camera_info, timeout):
        from geometry_msgs.msg import PolygonStamped, Point32, PointStamped, PoseStamped
        from sensor_msgs.msg import Image, CameraInfo
        from std_msgs.msg import Bool, Int32, String

        self.node = _Log(ros)
        self.worker, self.cv2, self.detector = worker, cv2, detector
        self.timeout = timeout
        self.lock = RLock()
        self.closed = False
        self.pending = self.last_id = self.last_frame = self.last_blank = None
        self.image_time = self.info = None
        self.types = (Bool, String, Int32, PolygonStamped, Point32, PointStamped, PoseStamped)
        types = {t.__name__: t for t in self.types}
        self.pubs = {p.topic.rsplit("/", 1)[1]: ros.Publisher(
            p.topic, types[p.message.split("/")[1]], queue_size=1) for p in pad_results()}
        self.cam = ros.Subscriber(camera_info, CameraInfo, self.camera, queue_size=1)
        self.sub = ros.Subscriber(topic, Image, self.receive, queue_size=1, buff_size=8 * 1024 * 1024)

    def camera(self, info):
        # ROS 1 CameraInfo 中的内参和畸变字段为大写 K、D。
        with self.lock:
            self.info = SimpleNamespace(header=info.header, width=info.width, height=info.height,
                                        k=info.K, d=info.D, distortion_model=info.distortion_model)

    def receive(self, msg):
        # rospy 的图像和标定回调都可能与主线程轮询同时执行。
        with self.lock:
            if self.closed:
                return
            stamp = msg.header.stamp.to_nsec()
            if self.image_time is not None and stamp < self.image_time:
                # 复位或回放倒带。丢弃上一个时间段尚未发布的识别结果。
                if self.pending is not None:
                    self.pending[2].cancel()
                self.pending = self.last_frame = self.last_blank = None
                if self.info and self.info.header.stamp.to_nsec() > stamp:
                    self.info = None
            self.image_time = stamp
            super().receive(msg)

    def poll(self):
        with self.lock:
            if not self.closed:
                super().poll()

    def close(self):
        with self.lock:
            self.closed = True
            if self.pending is not None:
                self.pending[2].cancel()
        self.sub.unregister()
        self.cam.unregister()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--topic", default=read_pad.PREFIX + "/image", help="下视原始图像")
    p.add_argument("--camera-info", default=read_pad.PREFIX + "/camera_info", help="下视相机内参")
    p.add_argument("--timeout", type=float, default=.5, help="结果失效秒数，使用单调时钟")
    # 保留原始 sys.argv 给 rospy.init_node 解析 ROS 1 的名称重映射。
    args = p.parse_args([a for a in (sys.argv[1:] if argv is None else argv) if ":=" not in a])
    if not math.isfinite(args.timeout) or args.timeout < .05:
        p.error("--timeout 必须为不小于 0.05 秒的有限数值")
    try:
        import cv2
        import rospy
    except ImportError as exc:
        p.error("请加载 ROS Noetic 并安装含 aruco 的 OpenCV。%s" % exc)
    try:
        detector = detector_for(cv2)
    except (AttributeError, ValueError, cv2.error) as exc:
        p.error("当前 OpenCV 缺少可用的 ArUco 检测器。%s" % exc)
    rospy.init_node("qinglan_pad_reader")
    with ThreadPoolExecutor(max_workers=1) as worker:
        reader = Reader(rospy, worker, cv2, detector, args.topic, args.camera_info, args.timeout)
        try:
            # /clock 暂停时也要撤回 visible、pose_valid，不能用 rospy.Timer 计时。
            while not rospy.is_shutdown():
                reader.poll()
                time.sleep(min(.02, args.timeout / 2))
        finally:
            reader.close()


if __name__ == "__main__":
    main()

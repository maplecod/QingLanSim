"""订阅标准传感器话题并显示。不发布控制，也不把不同坐标系叠到一起。"""
from __future__ import annotations

import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan, PointCloud2

from sensor_view.canvas import banner, blank, compose, draw_bev, fit
from sensor_view.decode import Field, cloud_xy, depth_meters, depth_visual, image_bgr, scan_xy
from sensor_view.params import DEFAULTS, count_limit, depth_scale, load_defaults, positive, reliability, selection


IMAGE_W, IMAGE_H, VIEW = 960, 540, 360


class _Slot:
    def __init__(self, topic):
        self.topic = topic
        self.lock = threading.Lock()
        self.image = None
        self.points = None
        self.values = None
        self.value_name = ""
        self.frame_id = ""
        self.wall = 0.0

    def store(self, **fields):
        with self.lock:
            for key, value in fields.items():
                setattr(self, key, value)
            self.wall = time.monotonic()

    def read(self):
        with self.lock:
            return {
                "image": None if self.image is None else self.image.copy(),
                "points": None if self.points is None else self.points.copy(),
                "values": None if self.values is None else self.values.copy(),
                "value_name": self.value_name,
                "frame_id": self.frame_id,
                "wall": self.wall,
            }


def _short(topic):
    parts = [part for part in topic.split("/") if part]
    return "/".join(parts[-2:]) if parts else topic


class SensorView(Node):
    def __init__(self, **kwargs):
        super().__init__("sensor_view", **kwargs)
        self.failed = ""
        self.show_depth = False
        self._warned = {}
        self.cameras = []
        self.color_slot = None
        self.ranges = []
        try:
            self._configure()
        except ValueError as exc:
            self.failed = str(exc)

    def _configure(self):
        defaults = load_defaults()
        for name, value in defaults.items():
            # use_sim_time 由 rclpy 预先声明，再声明会报错。RViz2 启动时单独读取。
            if name == "use_sim_time":
                continue
            self.declare_parameter(name, value)
        get = lambda name: self.get_parameter(name).value
        try:
            cameras, scans, clouds = selection(
                get("image_topic"), get("depth_topic"), get("scan_topics"), get("cloud_topics"),
                get("image_topics"), get("depth_topics"))
        except ValueError as exc:
            if "至少" not in str(exc):
                raise
            self.get_logger().warning("配置里没有可订阅的话题，改用差速车默认传感器")
            cameras, scans, clouds = selection(
                "", "", DEFAULTS["scan_topics"], DEFAULTS["cloud_topics"],
                DEFAULTS["image_topics"], DEFAULTS["depth_topics"])
        self.stale_sec = positive("stale_sec", get("stale_sec"))
        self.bev_range = positive("bev_range_m", get("bev_range_m"))
        self.max_points = count_limit(get("max_points"))
        self.depth_scale = depth_scale(get("depth_scale"))
        self.depth_clip = positive("depth_clip_m", get("depth_clip_m"))
        mode = reliability(get("reliability"))
        policy = ReliabilityPolicy.BEST_EFFORT if mode == "best_effort" else ReliabilityPolicy.RELIABLE
        qos = QoSProfile(
            reliability=policy, durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=5)
        for color, distance in cameras:
            color_slot = depth_slot = None
            if color:
                color_slot = _Slot(color)
                self.create_subscription(Image, color, lambda msg, held=color_slot: self._image(msg, held, False), qos)
                self.get_logger().info("订阅 Image " + color)
            if distance:
                depth_slot = _Slot(distance)
                self.create_subscription(Image, distance, lambda msg, held=depth_slot: self._image(msg, held, True), qos)
                self.get_logger().info("订阅 Image " + distance)
            self.cameras.append((color_slot, depth_slot))
        self.color_slot = self.cameras[0][0] if self.cameras else None
        for topic in scans:
            slot = _Slot(topic)
            self.ranges.append(slot)
            self.create_subscription(LaserScan, topic, lambda msg, held=slot: self._scan(msg, held), qos)
            self.get_logger().info("订阅 LaserScan " + topic)
        for topic in clouds:
            slot = _Slot(topic)
            self.ranges.append(slot)
            self.create_subscription(PointCloud2, topic, lambda msg, held=slot: self._cloud(msg, held), qos)
            self.get_logger().info("订阅 PointCloud2 " + topic)

    def _warn(self, topic, text):
        now = time.monotonic()
        if now - self._warned.get(topic, 0.0) < 5.0:
            return
        self._warned[topic] = now
        self.get_logger().warning(topic + " " + text)

    def _image(self, msg, slot, depth):
        try:
            if depth:
                meters = depth_meters(
                    msg.data, msg.height, msg.width, msg.step, msg.encoding,
                    msg.is_bigendian, self.depth_scale)
                picture = depth_visual(meters, self.depth_clip)
            else:
                picture = image_bgr(msg.data, msg.height, msg.width, msg.step, msg.encoding)
        except ValueError as exc:
            self._warn(slot.topic, str(exc))
            return
        # 断流按收到消息的墙钟计算，实物和暂停的仿真都不用仿真时钟。
        slot.store(image=picture, frame_id=msg.header.frame_id or "")

    def _scan(self, msg, slot):
        try:
            points = scan_xy(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        except ValueError as exc:
            self._warn(slot.topic, str(exc))
            return
        slot.store(points=points, values=None, value_name="", frame_id=msg.header.frame_id or "")

    def _cloud(self, msg, slot):
        try:
            fields = [Field(field.name, field.offset, field.datatype, field.count) for field in msg.fields]
            cloud = cloud_xy(
                msg.data, msg.width, msg.height, msg.point_step, msg.row_step,
                fields, msg.is_bigendian, self.max_points)
        except ValueError as exc:
            self._warn(slot.topic, str(exc))
            return
        slot.store(points=cloud.xy, values=cloud.values, value_name=cloud.value_name,
                   frame_id=msg.header.frame_id or "")

    def toggle_depth(self):
        if any(color is not None and depth is not None for color, depth in self.cameras):
            self.show_depth = not self.show_depth

    def _title(self, slot, sample, now, detail):
        if sample["wall"] == 0.0:
            return "WAITING " + _short(slot.topic), False
        age = now - sample["wall"]
        frame = sample["frame_id"] or "-"
        text = f"{_short(slot.topic)} {frame} {age:.2f}s {detail}"
        stale = age > self.stale_sec
        return ("STALE " + text) if stale else text, stale

    def _image_panel(self, now):
        if not self.cameras:
            return None
        height = IMAGE_H if len(self.cameras) == 1 else max(180, IMAGE_H // len(self.cameras))
        panels = [self._one_camera(color, depth, now, height) for color, depth in self.cameras]
        return panels[0] if len(panels) == 1 else np.vstack(panels)

    def _one_camera(self, color, depth, now, height):
        use_depth = depth is not None and (self.show_depth or color is None)
        slot = depth if use_depth else color
        sample = slot.read()
        if sample["image"] is None:
            detail = ""
        else:
            rows, cols = sample["image"].shape[:2]
            detail = f"{cols}x{rows}"
        text, stale = self._title(slot, sample, now, detail)
        if color is not None and depth is not None:
            text += " | D depth"
        if sample["image"] is None:
            return blank(IMAGE_W, height, text, stale)
        return banner(fit(sample["image"], IMAGE_W, height), text, stale)

    def _range_panel(self, slot, now):
        sample = slot.read()
        count = 0 if sample["points"] is None else sample["points"].shape[0]
        detail = f"n={count}"
        if sample["value_name"]:
            detail += " " + sample["value_name"]
        text, stale = self._title(slot, sample, now, detail)
        if sample["points"] is None:
            return blank(VIEW, VIEW, text, stale)
        return draw_bev(sample["points"], sample["values"], text, self.bev_range, VIEW, stale)

    def render(self, now=None):
        moment = time.monotonic() if now is None else now
        image = self._image_panel(moment)
        views = [self._range_panel(slot, moment) for slot in self.ranges]
        return compose(image, views, IMAGE_W, IMAGE_H, VIEW)


def main(args=None):
    rclpy.init(args=args)
    node = SensorView()
    if node.failed:
        text = node.failed
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(text)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        import cv2
    except ImportError:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("需要安装 python3-opencv")
    title = "sensor_view"
    try:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    except cv2.error as exc:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("无法打开显示窗口: " + str(exc)) from exc
    shown = False
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.01)
            frame = node.render()
            cv2.imshow(title, frame)
            visible = cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE)
            if visible >= 1:
                shown = True
            elif shown:
                break
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
            if key in (ord("d"), ord("D")):
                node.toggle_depth()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

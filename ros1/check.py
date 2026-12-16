"""Noetic 运行验收。默认只订阅，--drive-test 仅用于独立的青岚虚拟车。"""
import argparse
from collections import Counter
import math
from pathlib import Path
from threading import Lock
import time

from qinglan_frames.geometry import checked_pose, rotate
from fleet.articulation import joint_table
from qinglan_io.channels import velocity
from . import GROUND, LEGS, WHEELED
from tools.ros_interfaces import ports_for


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def stamp_ns(stamp):
    require(stamp.secs >= 0 and 0 <= stamp.nsecs < 10**9, "无效的 ROS 1 时间戳")
    return stamp.secs * 10**9 + stamp.nsecs


def pose_values(point, quat):
    return checked_pose((point.x, point.y, point.z, quat.x, quat.y, quat.z, quat.w))


def inspect(port, msg):
    """按 ROS 1 原生字段检查载荷。合法的无回波点云也必须有正确的字段定义。"""
    header = msg.header
    require(not port.frame or header.frame_id == port.frame,
            f"坐标系应为 {port.frame}，收到 {header.frame_id}")
    if port.group != "joint":
        require(header.frame_id, "缺少坐标系")
    if port.group in ("pose", "odom"):
        pose = msg.pose if port.group == "pose" else msg.pose.pose
        p = pose_values(pose.position, pose.orientation)
        if port.group == "odom":
            child = port.frame.rsplit("/", 1)[0] + "/base_link" if "/" in port.frame else "base_link"
            require(msg.child_frame_id == child, f"里程计子帧应为 {child}")
            v = msg.twist.twist
            require(math.isfinite(v.linear.x) and math.isfinite(v.angular.z), "里程计速度无效")
            return p, v.linear.x, v.angular.z
        return p
    if port.message == "sensor_msgs/Imu":
        q = msg.orientation
        checked_pose((0., 0., 0., q.x, q.y, q.z, q.w))
        require(all(math.isfinite(x) for v in (msg.angular_velocity, msg.linear_acceleration)
                    for x in (v.x, v.y, v.z)), "IMU 数据无效")
    elif port.message == "sensor_msgs/CameraInfo":
        require(msg.width and msg.height and len(msg.K) == 9 and
                all(math.isfinite(v) and v > 0 for v in (msg.K[0], msg.K[4])), "相机内参无效")
    elif port.message == "sensor_msgs/Image":
        require(msg.encoding and min(msg.width, msg.height, msg.step) > 0 and
                len(msg.data) == msg.step * msg.height, "图像布局无效")
        if port.topic.endswith("/depth_image"):
            require(msg.encoding in ("32FC1", "16UC1", "mono16"), "深度编码无效")
    elif port.message == "sensor_msgs/LaserScan":
        require(msg.ranges and msg.angle_increment > 0 and
                msg.range_max > msg.range_min >= 0, "扫描参数无效")
    elif port.message == "sensor_msgs/PointCloud2":
        fields = {f.name for f in msg.fields if f.count == 1 and f.datatype in (7, 8)
                  and 0 <= f.offset <= msg.point_step - (4 if f.datatype == 7 else 8)}
        require(set("xyz") <= fields and msg.point_step >= 12 and
                msg.row_step >= msg.width * msg.point_step and
                len(msg.data) == msg.row_step * msg.height, "点云布局无效")
        if port.topic.endswith("/detections"):
            from fleet.radar import FIELDS
            require(set(FIELDS) <= fields, "毫米波检测字段不全")
    elif port.message == "sensor_msgs/JointState":
        require(len(msg.name) == len(msg.position) >= 2 and len(set(msg.name)) == len(msg.name)
                and all(map(math.isfinite, msg.position)), "关节反馈不完整、重名或角度非有限数")


class Probe:
    def __init__(self, kind, config=None):
        self.kind = kind
        self.ports = [p for p in ports_for(kind, config) if not p.input_to_sim]
        self.expected = {p.frame for p in self.ports if p.group in ("sensor", "raw")
                         and p.frame and p.frame != "base_link"}
        self.link = ("odom", "base_link") if kind in GROUND else ("world", f"ql_{kind}/base_link")
        joints = joint_table(kind) if kind in LEGS else []
        self.joint_names = {j["name"] for j in joints}
        self.links = {(j["parent"], j["child"]) for j in joints}
        self.link_stamps = {}
        self.active_links = set()
        self.lock = Lock()
        self.count, self.last, self.arrival, self.errors = Counter(), {}, {}, {}
        self.static_frames = set()
        self.odom = None

    def receive(self, msg, p):
        key = p.topic
        with self.lock:
            try:
                require(msg._type == p.message, "消息类型不符")
                if p.group == "clock":
                    ns = stamp_ns(msg.clock)
                elif p.group in ("tf", "static_tf"):
                    # 仅核对这台载具的动态链路。静态外参锁存一次即可，可分多包到达。
                    ns = None
                    for tr in msg.transforms:
                        edge = (tr.header.frame_id, tr.child_frame_id)
                        if p.group == "tf" and edge != self.link:
                            if edge in self.links:
                                pose_values(tr.transform.translation, tr.transform.rotation)
                                t = stamp_ns(tr.header.stamp)
                                last = self.link_stamps.get(edge, t)
                                if t > last:
                                    self.active_links.add(edge)
                                elif t < last:
                                    self.active_links.discard(edge)
                                self.link_stamps[edge] = t
                            continue
                        pose_values(tr.transform.translation, tr.transform.rotation)
                        ns = stamp_ns(tr.header.stamp)
                        if p.group == "static_tf":
                            self.static_frames.add(tr.child_frame_id)
                    if ns is None:
                        return
                else:
                    ns = stamp_ns(msg.header.stamp)
                    value = inspect(p, msg)
                    if self.joint_names and p.message == "sensor_msgs/JointState":
                        require(set(msg.name) == self.joint_names and len(msg.velocity) == len(msg.name)
                                and all(map(math.isfinite, msg.velocity)), "关节名或速度反馈异常")
                    if p.group == "odom":
                        self.odom = value
                if ns < self.last.get(key, -1):
                    self.count[key] = 0
                if ns != self.last.get(key):
                    self.count[key] += 1
                    self.arrival[key] = time.monotonic()
                self.last[key] = ns
                self.errors.pop(key, None)
            except (ValueError, AttributeError, TypeError, IndexError) as exc:
                self.errors[key] = str(exc)
                self.count[key] = 0

    def pending(self):
        with self.lock:
            issues = {}
            for p in self.ports:
                if p.group == "static_tf":
                    missing = self.expected - self.static_frames
                    if missing:
                        issues[p.topic] = "缺少外参 " + ", ".join(sorted(missing))
                elif self.count[p.topic] < 2:
                    issues[p.topic] = f"需要至少两个递增时间戳，已收到 {self.count[p.topic]}"
            missing_links = self.links - self.active_links
            if missing_links:
                issues["/tf"] = "缺少关节 TF 或时间戳未递增 " + ", ".join(sorted(c for _, c in missing_links))
            if time.monotonic() - self.arrival.get("/clock", -math.inf) > 1.:
                issues["/clock"] = "仿真时钟未运行"
            return {**issues, **self.errors}

    def feedback(self):
        with self.lock:
            odom = f"/{self.kind}/odom"
            for key in ("/clock", odom):
                require(key not in self.errors and self.count[key] >= 2 and
                        time.monotonic() - self.arrival[key] < .4, key + " 中断或时间回退")
            return self.last["/clock"], self.last[odom], self.odom


def check_graph(ros, master, kind, topic):
    require(kind in WHEELED and ros.get_param("/use_sim_time", False) is True and
            ros.get_param("/qinglan/classic_kind", "") == kind, "未确认独立青岚仿真车辆")
    publishers, subscribers, _ = master.getSystemState()
    pub = dict(publishers)
    require(len(pub.get("/clock", [])) == 1 and pub["/clock"] == pub.get(f"/{kind}/odom"),
            "时钟和里程计必须来自同一个 Gazebo 进程")
    require(set(dict(subscribers).get(topic, [])) == {"/qinglan_ground"} and
            not set(pub.get(topic, [])) - {ros.get_name()}, "速度话题有额外控制源或非仿真订阅者")


def drive_test(probe, ros, master, twist):
    """限墙钟、仿真时间和位移，触发任意限制均发零速。"""
    topic = velocity(probe.kind).topic
    check_graph(ros, master, probe.kind, topic)
    pub = ros.Publisher(topic, twist, queue_size=1, latch=False)
    try:
        deadline = time.monotonic() + 2.
        while not pub.get_num_connections() and time.monotonic() < deadline and not ros.is_shutdown():
            time.sleep(.05)
        check_graph(ros, master, probe.kind, topic)
        clock, odom_stamp, (start, v, w) = probe.feedback()
        require(abs(v) < .02 and abs(w) < .05, "车辆尚未停稳")
        fx, fy, _ = rotate(start[3:], (1., 0., 0.))
        cmd = twist()
        cmd.linear.x = .15
        deadline = time.monotonic() + 4.
        while True:
            now, stamp, (pose, _, _) = probe.feedback()
            require(not ros.is_shutdown() and pub.get_num_connections() == 1, "控制连接异常")
            require(now >= clock and stamp >= odom_stamp, "仿真复位")
            dx, dy = pose[0] - start[0], pose[1] - start[1]
            distance = dx * fx + dy * fy
            require(distance >= -.02 and abs(dx * fy - dy * fx) < .05, "车辆运动方向异常")
            if distance >= .10:
                break
            require(time.monotonic() < deadline and now - clock < 2 * 10**9, "未检测到有效前进")
            pub.publish(cmd)
            time.sleep(.05)
        stop_stamp = stamp
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            pub.publish(twist())
            time.sleep(.05)
            _, stamp, (_, v, w) = probe.feedback()
            if stamp > stop_stamp and abs(v) < .02 and abs(w) < .05:
                print(f"直行反馈 {distance:.3f} m，已确认停车。")
                return
        raise ValueError("已发零速，未确认停车反馈")
    finally:
        try:
            for _ in range(3):
                pub.publish(twist())
                time.sleep(.04)
        finally:
            pub.unregister()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=(*GROUND, "quad", "plane"))
    parser.add_argument("--config", type=Path, help="与正在运行的地面平台相同的 TOML")
    parser.add_argument("--timeout", type=float, default=30., help="观测等待墙钟秒数")
    parser.add_argument("--drive-test", action="store_true", help="仅单车仿真空场，低速直行约 10 cm 并停车")
    args = parser.parse_args(argv)
    if args.drive_test and args.kind not in WHEELED:
        parser.error("--drive-test 只支持单台仿真车辆")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须是正数")
    try:
        probe = Probe(args.kind, args.config)
        import rospy
        from rosgraph import Master
        from roslib.message import get_message_class
        from geometry_msgs.msg import Twist
    except (ImportError, OSError, ValueError) as exc:
        parser.error(f"{exc}，请检查配置并加载 ROS Noetic 环境")
    master = Master("/qinglan_check")
    if not master.is_online():
        parser.error("ROS Master 不可达，请先启动仿真")
    rospy.init_node("qinglan_check", anonymous=True, disable_signals=True)
    subs = []
    try:
        for p in probe.ports:
            msg = get_message_class(p.message)
            require(msg is not None, "找不到 ROS 消息 " + p.message)
            subs.append(rospy.Subscriber(p.topic, msg, probe.receive, callback_args=p,
                                         queue_size=4, buff_size=8 * 1024 * 1024))
        deadline = time.monotonic() + args.timeout
        while not rospy.is_shutdown():
            pending = probe.pending()
            if not pending:
                print(f"{args.kind} 通过 {len(probe.ports)} 个观测话题检查。")
                if args.drive_test:
                    drive_test(probe, rospy, master, Twist)
                return 0
            if time.monotonic() >= deadline:
                types = dict(rospy.get_published_topics())
                for p in probe.ports:
                    if p.topic in pending:
                        got = types.get(p.topic, "未发布")
                        print(f"{p.topic} 期望 {p.message}，当前 {got}，{pending[p.topic]}")
                return 1
            time.sleep(.05)
        return 1
    except KeyboardInterrupt:
        return 130
    except (ValueError, OSError, rospy.ROSException) as exc:
        print("验收失败", exc)
        return 1
    finally:
        for sub in subs:
            sub.unregister()
        rospy.signal_shutdown("验收结束")


if __name__ == "__main__":
    raise SystemExit(main())

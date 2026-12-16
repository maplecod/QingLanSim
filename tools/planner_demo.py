#!/usr/bin/env python3
"""青岚仿真短直线示例。只在 starter 默认起点前方畅通时使用，无避障功能。

在已加载 ROS 2 的独立终端运行。先停止键盘与其他速度源。
  python3 tools/planner_demo.py rover --observe-only
  python3 tools/planner_demo.py car --distance 2.0
"""
import argparse
import math
import signal
import sys
import time
from dataclasses import dataclass


PERIOD = 0.05  # 20 Hz，墙钟调度，暂停仿真也能停车
STALE = 0.35
MAX_SKEW_NS = 250_000_000


def timestamp(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('无效的仿真时间')
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    @classmethod
    def read(cls, msg, source='odom'):
        if source == 'map':
            if msg.header.frame_id != 'map':
                raise ValueError('统一位姿应使用 map 坐标系')
            pose = msg.pose
        else:
            if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_link'):
                raise ValueError('要求里程计坐标系为 odom → base_link')
            pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not all(map(math.isfinite, (p.x, p.y, p.z))) or not .95 <= norm2 <= 1.05:
            raise ValueError('位置或姿态无效')
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), norm2 - 2*(q.y*q.y + q.z*q.z))
        return cls(p.x, p.y, yaw)


class Planner:
    """先验证两个时间流，再沿初始车头方向跟踪直线。任何结束状态都锁定零速。"""
    def __init__(self, distance, speed, timeout, observe, now, source='odom'):
        self.source=source
        self.distance, self.speed, self.observe = distance, speed, observe
        self.deadline = now + timeout
        self.streams = {}
        self.current = self.origin = None
        self.result = None
        self.message = '等待递增的 /clock、位姿和控制端'

    def stop(self, reason, code=1):
        if self.result is None:
            self.result, self.message = code, reason
        return 0., 0.

    def update(self, topic, stamp, now, pose=None):
        # 重发同一仿真时间的消息不能刷新墙钟看门狗。
        prev = self.streams.get(topic)
        if prev:
            if stamp < prev[0]:
                self.stop(topic + ' 时间回退，请重新启动示例')
                return
            if stamp == prev[0]:
                return
            if self.origin and (now - prev[1] > STALE or stamp - prev[0] > 400_000_000):
                self.stop(topic + ' 数据中断')
                return
            if self.origin and pose is not None:
                dt = (stamp - prev[0]) * 1e-9
                if math.hypot(pose.x - self.current.x, pose.y - self.current.y) > .1 + 1.5 * dt:
                    self.stop('位姿突跳')
                    return
        self.streams[topic] = (stamp, now, prev is not None)
        if pose is not None:
            self.current = pose

    def tick(self, now, connected):
        if self.result is not None:
            return 0., 0.
        if now >= self.deadline:
            return self.stop('墙钟超时，检查仿真播放状态和 ROS 2 连接')
        clock, odom = self.streams.get('clock'), self.streams.get('odom')
        fresh = (clock and odom and self.current and
                 all(valid and 0 <= now-wall < STALE for _, wall, valid in (clock, odom))
                 and abs(clock[0] - odom[0]) <= MAX_SKEW_NS)
        if not fresh or not (connected or self.observe):
            if self.origin:
                return self.stop('时钟、位姿或控制订阅中断，请检查后重新启动')
            return 0., 0.
        p = self.current
        if self.observe:
            return self.stop(f'观测正常，{self.source} 位姿 ({p.x:.3f}, {p.y:.3f}, {p.yaw:.3f} rad)', 0)
        if self.origin is None:
            self.origin = p
        # 以起步位姿建局部直线，不假定 odom 原点或偏航等于地图原点。
        a = self.origin
        dx, dy = p.x - a.x, p.y - a.y
        c, s = math.cos(a.yaw), math.sin(a.yaw)
        progress, lateral = c*dx + s*dy, -s*dx + c*dy
        heading = math.remainder(a.yaw - p.yaw, 2*math.pi)
        remaining = self.distance - progress
        detail = f'沿线 {progress:.3f} m，横向 {lateral:.3f} m'
        if not all(map(math.isfinite, (progress, lateral, heading))):
            return self.stop('相对位置无效')
        if abs(lateral) > .15 or abs(heading) > .45 or progress < -.06 or remaining < -.08:
            return self.stop('超出短直线演示范围，' + detail)
        if remaining <= .03:
            if abs(lateral) > .06:
                return self.stop('到达终点截面但横向误差偏大，' + detail)
            return self.stop('已进入终点容差，' + detail, 0)
        # 两种车使用同一种曲率命令。阿克曼车不能原地转向。
        v = min(self.speed, max(.05, 1.25*remaining))
        curvature = max(-.55, min(.55, 2.4*heading - 2.0*lateral))
        self.message = detail + f'，请求 {v:.2f} m/s'
        return v, v * curvature


def run(node, ros, opts):
    from geometry_msgs.msg import Twist
    if opts.source == 'map':
        from geometry_msgs.msg import PoseStamped as PoseMessage
        topic = '/map_pose'
    else:
        from nav_msgs.msg import Odometry as PoseMessage
        topic = '/odom'
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    prefix = '/' + opts.vehicle
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    planner = Planner(opts.distance, opts.speed, opts.timeout, opts.observe_only, time.monotonic(), opts.source)

    def receive(msg):
        try:
            if isinstance(msg, Clock):
                planner.update('clock', timestamp(msg.clock), time.monotonic())
            else:
                planner.update('odom', timestamp(msg.header.stamp), time.monotonic(), Pose.read(msg, opts.source))
        except ValueError as exc:
            planner.stop(str(exc))

    node.create_subscription(Clock, '/clock', receive, qos)
    node.create_subscription(PoseMessage, prefix+topic, receive, qos)
    pub = None if opts.observe_only else node.create_publisher(Twist, prefix+'/cmd_vel', 1)
    node.get_logger().info('仅观测，不发布指令' if pub is None else
                           f'仿真直线示例，无避障。控制 {prefix}/cmd_vel，目标 {opts.distance:g} m')
    next_tick = next_log = time.monotonic()
    try:
        while ros.ok():
            now = time.monotonic()
            if now < next_tick:
                ros.spin_once(node, timeout_sec=next_tick-now)
                continue
            next_tick = now + PERIOD
            v, w = planner.tick(now, pub is not None and pub.get_subscription_count() > 0)
            if pub is not None:
                msg = Twist()
                msg.linear.x, msg.angular.z = v, w
                pub.publish(msg)
            if now >= next_log or planner.result is not None:
                node.get_logger().info(planner.message)
                next_log = now + 1.
            if planner.result is not None:
                return planner.result
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        if pub is not None and ros.ok():
            for _ in range(3):
                pub.publish(Twist())
                time.sleep(PERIOD)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('vehicle', choices=('car','rover','sedan','offroad'))
    ap.add_argument('--source', choices=('map','odom'), default='map', help='默认使用 map_pose，odom 选择局部里程计')
    ap.add_argument('--observe-only', action='store_true', help='仅验证时钟和位姿，收到同步数据后退出')
    ap.add_argument('--distance', type=float, default=2., help='沿起步方向直行的距离，默认 2 m')
    ap.add_argument('--speed', type=float, default=.35, help='请求速度上限，默认 0.35 m/s')
    ap.add_argument('--timeout', type=float, default=60., help='等待和运行的总墙钟秒数，默认 60')
    opts = ap.parse_args(argv)
    if not .1 <= opts.distance <= 5 or not .1 <= opts.speed <= .5:
        ap.error('短直线示例支持距离 0.1～5 m，速度 0.1～0.5 m/s')
    if not math.isfinite(opts.timeout) or opts.timeout <= 0:
        ap.error('超时必须为有限正数')
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
    except ImportError:
        ap.error('请在已加载 ROS 2 Jazzy 环境的终端运行')
    # 正常中断时先发送零速，再关闭 ROS 上下文。
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('qinglan_'+opts.vehicle+'_planner_demo')
    previous = signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        return run(node, rclpy, opts)
    finally:
        signal.signal(signal.SIGTERM, previous)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())

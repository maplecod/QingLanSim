#!/usr/bin/env python3
"""给仿真腿式机器人发送具名关节角。使用实测反馈作为插值起点，不发布底盘速度。"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    sys.dont_write_bytecode = True

from fleet.articulation import joint_table, update_targets
from fleet.legged import presets
from fleet.profiles import LEGS


def desired(kind, pose, edits):
    table = joint_table(kind)
    values = {}
    if pose:
        poses = presets(kind)
        if pose not in poses:
            raise ValueError("该模型可用姿态 " + ", ".join(poses))
        values = dict.fromkeys((row["name"] for row in table), 0.)
        values.update(poses[pose])
    names, positions = [], []
    for assignment in edits:
        name, sep, angle = assignment.partition("=")
        if not sep:
            raise ValueError("--joint 需要 关节名=角度（弧度）")
        names.append(name)
        positions.append(float(angle))
    if names:
        values = update_targets(table, values, names, positions)
    return update_targets(table, {}, values.keys(), values.values())


def motion(table, current, goal, duration):
    """平滑起停。五次多项式的最大斜率为 1.875，按各关节速度限值延长运动。"""
    start = {}
    for j in table:
        key = j["name"]
        if key not in goal:
            continue
        v = current.get(key)
        if v is None or not math.isfinite(v):
            raise ValueError("缺少关节实测值 " + key)
        start[key] = min(max(v, j["lower"]), j["upper"])
        duration = max(duration, 1.875 * abs(goal[key]-start[key]) / j["velocity"])
    def sample(elapsed):
        t = max(0., min(1., elapsed/duration))
        s = t*t*t*(10.+t*(-15.+6.*t))
        return {k: start[k] + (goal[k]-start[k])*s for k in goal} if t < 1. else dict(goal)
    return duration, sample


def send(opts, goal):
    from sensor_msgs.msg import JointState
    src = "/" + opts.kind + "/joint_states"
    dst = "/" + opts.kind + "/joint_targets"
    # 反馈的仿真时间控制过渡进度，断流时用单调时钟退出，避免暂停后跳到终点。
    received = []
    def receive(msg):
        s = msg.header.stamp
        t = s.to_nsec() if opts.ros1 else s.sec*10**9 + s.nanosec
        angles = {key.rsplit("::", 1)[-1]: a for key, a in zip(msg.name, msg.position)}
        received[:] = [(t, angles, time.monotonic())]
    if opts.ros1:
        import rospy
        rospy.init_node("qinglan_posture", anonymous=True)
        if (not rospy.get_param("/use_sim_time", False) or
                rospy.get_param("/qinglan/classic_kind", "") != opts.kind):
            raise RuntimeError("请先启动对应的 Noetic 仿真机型")
        pub = rospy.Publisher(dst, JointState, queue_size=1)
        sub = rospy.Subscriber(src, JointState, receive, queue_size=1)
        def spin():
            if rospy.is_shutdown():
                raise RuntimeError("ROS Master 已关闭")
            time.sleep(.015)
        ready = pub.get_num_connections
        def close():
            sub.unregister()
            pub.unregister()
    else:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        rclpy.init(args=[])
        node = rclpy.create_node("qinglan_posture")
        pub = node.create_publisher(JointState, dst, 1)
        node.create_subscription(JointState, src, receive, qos_profile_sensor_data)
        def spin():
            rclpy.spin_once(node, timeout_sec=.02)
        ready = pub.get_subscription_count
        def close():
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    try:
        deadline = time.monotonic() + opts.timeout
        while not (received and ready()):
            spin()
            if time.monotonic() > deadline:
                raise RuntimeError("未接通 " + src + " 和 " + dst)
        begin, initial, _ = received[0]
        duration, sample = motion(joint_table(opts.kind), initial, goal, opts.duration)
        last, changed = begin-1, time.monotonic()
        while True:
            spin()
            t, _, arrived = received[0]
            if t < last or not ready():
                raise RuntimeError("仿真时间回退或控制端断开")
            if time.monotonic() - min(changed, arrived) > opts.timeout:
                raise RuntimeError("关节反馈停止或仿真暂停")
            if t == last:
                continue
            last, changed = t, time.monotonic()
            elapsed = (t-begin)*1.e-9
            v = sample(elapsed)
            out = JointState()
            out.name = list(v)
            out.position = list(v.values())
            pub.publish(out)
            if elapsed >= duration:
                # 同一终点短时重发，避免最后一帧仍在队列中就销毁进程。
                for _ in range(3):
                    spin()
                    pub.publish(out)
                print(f"已发送 {len(v)} 个关节目标，过渡用时 {elapsed:.2f} s，请查看 {src} 实测值。")
                return
    finally:
        close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("kind", choices=LEGS)
    ap.add_argument("pose", nargs="?", help="stand、crouch，人形另支持 wave")
    ap.add_argument("--ros1", action="store_true", help="使用 Noetic；默认 ROS 2")
    ap.add_argument("--joint", action="append", default=[], help="单关节名=弧度，可重复")
    ap.add_argument("--list", action="store_true", help="离线查看关节与限位")
    ap.add_argument("--dry-run", action="store_true", help="离线校验并输出目标，不连接仿真器")
    ap.add_argument("--duration", type=float, default=2., help="过渡时间下限，仿真秒")
    ap.add_argument("--timeout", type=float, default=8., help="连接或断流超时，墙钟秒")
    opts = ap.parse_args(argv)
    if opts.list:
        print("姿态", ", ".join(presets(opts.kind)))
        for j in joint_table(opts.kind):
            print(f"{j['name']:26} [{j['lower']:6.3f},{j['upper']:6.3f}] rad  {j['velocity']:5g} rad/s")
        return
    if not (opts.pose or opts.joint):
        ap.error("请提供预设姿态或 --joint 名称=弧度")
    if not all(math.isfinite(x) and x > 0. for x in (opts.duration, opts.timeout)):
        ap.error("时间需为有限正数")
    try:
        goal = desired(opts.kind, opts.pose, opts.joint)
        if opts.dry_run:
            print(json.dumps(goal, indent=2))
            return
        send(opts, goal)
    except (ImportError, ValueError, RuntimeError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()

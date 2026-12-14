#!/usr/bin/env python3
"""在 sim 或 real 中检查 PX4 接口。可在 -- 后传入同一 ROS 2 节点命令。"""
import argparse
from collections import Counter
import math
import os
from pathlib import Path
import shlex
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(ROOT))
    sys.dont_write_bytecode = True

from qinglan_io.px4 import CORE, PX4, algorithm_args, bindings

CONFIG = ROOT / "config/px4_io.json"


def load_versions(dry_run):
    try:
        from px4_msgs import msg
        return {name: getattr(getattr(msg, name), "MESSAGE_VERSION", 0) for name in PX4.values()}
    except (ImportError, AttributeError) as exc:
        if dry_run:
            print("未加载匹配的 px4_msgs，仅预览基础名，在线时会解析版本后缀。", file=sys.stderr)
            return {}
        raise RuntimeError(f"请加载与 PX4 固件匹配的 px4_msgs 环境。{exc}") from exc


def problems(node, required, counts):
    """用远端端点检查类型与方向。不能把检查器自己的订阅误认成飞控。"""
    pending = []
    for route in required:
        name = route.actual
        outgoing = route.port.input_to_sim
        endpoints = (node.get_subscriptions_info_by_topic(name) if outgoing
                     else node.get_publishers_info_by_topic(name))
        if not endpoints:
            pending.append(name + (" 缺订阅端" if outgoing else " 缺发布端"))
        elif any(e.topic_type != route.port.ros2_type for e in endpoints):
            pending.append(f"{name} 需要 {route.port.ros2_type}，发现 " +
                           ", ".join(sorted({e.topic_type for e in endpoints})))
        elif not outgoing and len(endpoints) != 1:
            pending.append(f"{name} 有 {len(endpoints)} 个发布端，检查域、命名空间及重复桥接")
        elif not outgoing and counts[name] < (2 if route.port.topic in CORE else 1):
            pending.append(f"{name} 仅收到 {counts[name]} 帧")
    return pending


def check(routes, timeout):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    required = [r for r in routes if r.required]
    counts = Counter()

    def counter(name):
        def receive(_msg):
            counts[name] += 1
        return receive

    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node("qinglan_px4_check_" + str(os.getpid()))
        for r in required:
            if not r.port.input_to_sim:
                try:
                    cls = get_message(r.port.ros2_type)
                except (AttributeError, ImportError) as exc:
                    raise RuntimeError(f"请加载 {r.port.ros2_type} 所在工作区。{exc}") from exc
                node.create_subscription(cls, r.actual, counter(r.actual), qos_profile_sensor_data)
        # 用单调时钟限制等待时间，避免仿真暂停时永久等待。
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            pending = problems(node, required, counts)
            if not pending:
                print("接口检查通过，未发送任何飞行指令。", flush=True)
                return
            if time.monotonic() >= deadline:
                raise RuntimeError("接口检查超时，未启动算法。请核对 Agent、域、版本和传感器驱动。\n" +
                                   "\n".join(pending))
            until = min(deadline, time.monotonic() + 0.2)
            while time.monotonic() < until and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=max(0.0, until - time.monotonic()))
        raise KeyboardInterrupt
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(description=__doc__, epilog="示例  python3 tools/px4_io.py sim quad --payload -- ros2 run my_pkg my_node")
    ap.add_argument("mode", choices=("sim", "real"))
    ap.add_argument("kind", choices=("quad", "plane"))
    ap.add_argument("--config", type=Path, default=CONFIG)
    ap.add_argument("--namespace", help="覆盖飞控命名空间，示例 /uav1")
    ap.add_argument("--state-topic", help="改用 extra_inputs 中的已有飞控状态话题，跳过原生 PX4 检查")
    ap.add_argument("--payload", action="store_true", help="还要求该机型的全部载荷反馈有数据")
    ap.add_argument("--require", action="append", default=[], metavar="TOPIC", help="额外检查算法侧完整话题名，可重复")
    ap.add_argument("--dry-run", action="store_true", help="离线打印接口和命令，不连接 ROS 或执行节点")
    ap.add_argument("--timeout", type=float, default=15.0)
    sep = argv.index("--") if "--" in argv else len(argv)
    args, command = ap.parse_args(argv[:sep]), argv[sep+1:]
    if sep < len(argv) and not command:
        ap.error("-- 后应提供节点命令")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        ap.error("--timeout 应为正数")
    try:
        ns = args.namespace
        if args.state_topic and ns is not None:
            ap.error("--namespace 仅适用于原生 PX4 话题，请在 topics 中设置附加输入的映射")
        if args.mode == "sim" and ns is None and not args.state_topic:
            ns = os.environ.get("PX4_UXRCE_DDS_NS")
        sim_time, routes = bindings(args.config.expanduser(), args.mode, args.kind,
                                    require=args.require, payload=args.payload, namespace=ns,
                                    state_topic=args.state_topic,
                                    versions={} if args.state_topic else load_versions(args.dry_run))
        cmd = algorithm_args(command, sim_time, routes)
        print(f"{args.mode} {args.kind}  ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}  "
              f"use_sim_time={sim_time}  * 为必检接口")
        for r in routes:
            way = "写" if r.port.input_to_sim else "读"
            print("*" if r.required else " ", way, r.port.topic, "=>", r.actual, r.port.ros2_type)
        if args.dry_run:
            if cmd:
                print(shlex.join(cmd))
            return 0
        sys.stdout.flush()
        check(routes, args.timeout)
        if cmd:
            os.execvp(cmd[0], cmd)
        return 0
    except KeyboardInterrupt:
        return 130
    except (AttributeError, ImportError, OSError, RuntimeError, ValueError) as exc:
        print(f"未能接入 PX4。{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

"""飞控和机载载荷共用的 ROS 2 接口。只配置算法节点，不转发数据。"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path

from .channels import Channel, CLOCK, aircraft

CORE = (
    "/fmu/out/vehicle_local_position",
    "/fmu/out/vehicle_attitude",
    "/fmu/out/vehicle_status",
)
PX4 = {
    CORE[0]: "VehicleLocalPosition",
    CORE[1]: "VehicleAttitude",
    CORE[2]: "VehicleStatus",
    "/fmu/out/vehicle_odometry": "VehicleOdometry",
    "/fmu/out/vehicle_global_position": "VehicleGlobalPosition",
    "/fmu/out/sensor_combined": "SensorCombined",
    "/fmu/out/vehicle_command_ack": "VehicleCommandAck",
    "/fmu/in/offboard_control_mode": "OffboardControlMode",
    "/fmu/in/trajectory_setpoint": "TrajectorySetpoint",
    "/fmu/in/vehicle_command": "VehicleCommand",
}
NAME = re.compile(r"(/[A-Za-z_][A-Za-z0-9_]*)+")
TYPE = re.compile(r"[a-z][a-z0-9_]*/msg/[A-Z][A-Za-z0-9]*")


@dataclass(frozen=True)
class Binding:
    port: Channel
    actual: str
    required: bool
    suffix: str = ""

    def remaps(self):
        # 兼容代码中使用基础名和已追加 MESSAGE_VERSION 的节点。
        base = self.port.topic
        for name in ([base, base + self.suffix] if self.suffix else [base]):
            if name != self.actual:
                yield name + ":=" + self.actual


def _valid_topic(name):
    return isinstance(name, str) and NAME.fullmatch(name) and "__" not in name


def _payload(kind):
    return [p for p in aircraft(kind) if p.group in ("sensor", "joint", "command")]


def bindings(config: Path, mode, kind, *, require=(), payload=False, namespace=None, versions=None,
             state_topic=None):
    """返回时钟策略、算法与驱动间的映射。离线预览可不加载 ROS 消息。"""
    data = json.loads(config.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or mode not in ("sim", "real") or kind not in ("quad", "plane"):
        raise ValueError("需要 sim/real 配置和 quad/plane 机型")
    profile = data.get(mode)
    if not isinstance(profile, dict) or set(profile) != {"namespace", "use_sim_time", "topics"}:
        raise ValueError(f"{mode} 配置应包含 namespace、use_sim_time 和 topics")
    ns = profile["namespace"] if namespace is None else namespace
    if not isinstance(ns, str):
        raise ValueError("namespace 应为字符串")
    ns = "/" + ns.strip("/") if ns.strip("/") else ""
    if ns and not _valid_topic(ns):
        raise ValueError(f"无效 namespace {ns}")
    sim_time = profile["use_sim_time"]
    if not isinstance(sim_time, bool) or (mode == "real" and sim_time):
        raise ValueError("use_sim_time 只允许布尔值，实机必须为 false")

    ports = [Channel(name, "px4_msgs/" + msg, "command" if name.startswith("/fmu/in/") else "state")
             for name, msg in PX4.items()]
    extra, overrides = data.get("extra_inputs", {}), profile["topics"]
    if not isinstance(extra, dict) or not isinstance(overrides, dict):
        raise ValueError("extra_inputs 和 topics 应为对象")
    allowed = {p.topic for k in ("quad", "plane") for p in _payload(k)}
    for topic, msg in extra.items():
        if (not _valid_topic(topic) or topic in allowed or topic.startswith("/fmu/")
                or topic == "/clock" or not isinstance(msg, str) or not TYPE.fullmatch(msg)):
            raise ValueError(f"无效或重复的附加输入 {topic} {msg}")
        allowed.add(topic)
        ports.append(Channel(topic, msg.replace("/msg/", "/"), "extra"))
    for name, target in overrides.items():
        if name not in allowed or not _valid_topic(target) or target.startswith("/fmu/"):
            raise ValueError(f"无效的载荷或附加话题映射 {name} -> {target}")

    if state_topic is not None:
        if state_topic not in extra:
            raise ValueError("--state-topic 必须选用 extra_inputs 中的接口")
        # 已有飞控通信节点可独立提供状态，无须再连接一套 PX4 原生接口。
        ports = [p for p in ports if p.group == "extra"]
    ports.extend(_payload(kind))
    required = set(CORE if state_topic is None else [state_topic]).union(require)
    if payload:
        required.update(p.topic for p in ports if p.group in ("sensor", "joint"))
    if sim_time:
        ports.append(CLOCK)
        required.add(CLOCK.topic)
    unknown = required.difference(p.topic for p in ports)
    if unknown:
        raise ValueError("该机型没有这些接口 " + ", ".join(sorted(unknown)))
    result = []
    for p in ports:
        suffix = ""
        if p.topic in PX4:
            version = (versions or {}).get(PX4[p.topic], 0)
            if version:
                suffix = f"_v{version}"
            actual = ns + p.topic + suffix
        else:
            actual = overrides.get(p.topic, p.topic)
        result.append(Binding(p, actual, p.topic in required, suffix))
    if len({b.actual for b in result}) != len(result):
        raise ValueError("多个算法接口指向同一个话题，请检查 topics")
    return sim_time, result


def algorithm_args(command, sim_time, routes):
    if not command:
        return []
    if command[:2] == ["ros2", "launch"]:
        raise ValueError("请使用 ros2 run 或节点可执行文件。launch 文件请在 Node 中配置 remappings")
    args = [*command, "--ros-args", "-p", "use_sim_time:=" + str(sim_time).lower()]
    for binding in routes:
        for rule in binding.remaps():
            args.extend(["-r", rule])
    return args

"""保留原有四轮车与飞行器装配入口。话题和 Gazebo 转换规则由共用模块维护。"""
from qinglan_io import channels as spec
from qinglan_io.ros2_gz import bridge_table, bridge_yaml, ground_interfaces
from . import scan_merge
from .profiles import LEGS


def channels(cfg, kind="car"):
    kind = cfg["vehicle"].get("kind", kind)
    merged = (scan_merge.PREFIX, scan_merge.FRAME) if kind == "car" and scan_merge.merge_enabled(cfg) else None
    names = ()
    if kind in LEGS:
        from .articulation import joint_table
        names = tuple(j["name"] for j in joint_table(kind))
    return spec.ground(kind, cfg, merged=merged, joints=names)


def interfaces(cfg, kind="car"):
    return ground_interfaces(channels(cfg, kind))


def aircraft(kind, existing=()):
    return bridge_table(spec.aircraft(kind), queue=3, existing=existing)

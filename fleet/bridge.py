"""保留原有四轮车与飞行器装配入口。话题和 Gazebo 转换规则由共用模块维护。"""
from qinglan_io import channels as spec
from qinglan_io.ros2_gz import bridge_table, bridge_yaml, ground_interfaces
from . import scan_merge


def channels(cfg):
    merged = (scan_merge.PREFIX, scan_merge.FRAME) if scan_merge.merge_enabled(cfg) else None
    return spec.ground("car", cfg, merged=merged)


def interfaces(cfg):
    return ground_interfaces(channels(cfg))


def aircraft(kind, existing=()):
    return bridge_table(spec.aircraft(kind), queue=3, existing=existing)

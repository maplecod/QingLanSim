"""将标准话题映射成 ROS 1 接入清单。只描述接口，不启动网关。"""
from .channels import unique


def manifest(channels, *, sensors=False, only=(), control=False):
    """默认只观察。感知可按话题选取，执行器和原始毫米波回波永不向规划器暴露。"""
    ports = unique(channels)
    wanted = set(only)
    missing = wanted - {p.topic for p in ports if p.group == "sensor"}
    if missing:
        raise ValueError("配置中没有这些可选传感器话题 " + ", ".join(sorted(missing)))
    if sensors and wanted:
        raise ValueError("全部感知和指定话题只能选一种")
    if control and not any(p.group == "command" for p in ports):
        raise ValueError("该载具没有可转发的控制输入，飞行命令请使用 PX4 接口")
    result = []
    for p in ports:
        if p.group == "command":
            if not control:
                continue
        elif p.group == "sensor":
            if not sensors and p.topic not in wanted:
                continue
        elif p.group not in {"clock", "tf", "static_tf", "pose", "odom", "joint", "pad"}:
            continue
        result.append({
            "topic": p.topic, "direction": "ROS1_TO_ROS2" if p.input_to_sim else "ROS2_TO_ROS1",
            "ros1_type": p.message, "ros2_type": p.ros2_type, "group": p.group,
            "frame_id": p.frame or None,
        })
    return result

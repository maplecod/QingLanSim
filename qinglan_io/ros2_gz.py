"""将接口定义投影为原有 ros_gz_bridge 配置和车辆观测清单。"""
import json
from . import channels as ch


GZ_TYPES = {
    "rosgraph_msgs/Clock": "Clock", "nav_msgs/Odometry": "Odometry",
    "sensor_msgs/Imu": "IMU", ch.TF: "Pose_V", ch.TWIST: "Twist", ch.SCALAR: "Double",
    ch.SCAN: "LaserScan", ch.CLOUD: "PointCloudPacked", ch.IMAGE: "Image",
    ch.INFO: "CameraInfo", "sensor_msgs/JointState": "Model",
}


def bridge_table(ports, *, queue, existing=()):
    table = list(existing)
    seen = {r["ros_topic_name"] for r in table}
    for p in ports:
        if p.gz_topic is None:
            continue
        if p.topic in seen:
            if p == ch.CLOCK:
                continue  # 车机联合场景共用同一时钟
            raise ValueError("桥接话题重复 " + p.topic)
        seen.add(p.topic)
        row = dict(ros_topic_name=p.topic, gz_topic_name=p.gz_topic,
                   ros_type_name=p.ros2_type, gz_type_name="gz.msgs." + GZ_TYPES[p.message],
                   direction="ROS_TO_GZ" if p.input_to_sim else "GZ_TO_ROS", lazy=False)
        if p.group in {"sensor", "raw", "joint"}:
            row.update(qos_profile="SENSOR_DATA", publisher_queue=queue, subscriber_queue=queue)
        elif p.group == "clock":
            row["qos_profile"] = "CLOCK"
        table.append(row)
    return table


def ground_interfaces(ports):
    outputs = [dict(topic=p.topic, msg=p.ros2_type, frame=p.frame) for p in ports
               if p.group in {"clock", "odom", "sensor", "raw"}]
    return bridge_table(ports, queue=4), outputs


def bridge_yaml(table):
    return "".join(("  " if i else "- ") + key + ": " + json.dumps(v, ensure_ascii=False) + "\n"
                   for b in table for i, (key, v) in enumerate(b.items()))


def local_odometry_bridge(path, sources, extra):
    """仅重排 bridge_yaml 生成的本次扁平表，保留 Gazebo 端口和其他控制／感知通道。"""
    rows = []
    for line in path.read_text(encoding="utf8").splitlines():
        if line.startswith("- "):
            rows.append({})
        key, value = line[2:].split(": ", 1)
        rows[-1][key] = json.loads(value)
    for kind, source in sources.items():
        # 桥内只移除底盘的 odom → base_link。关节和传感器 TF 仍由各自节点维护。
        rows = [row for row in rows if not (row["ros_topic_name"] == "/tf"
                and row["gz_topic_name"] == f"/{kind}/tf")]
        odom, = (row for row in rows if row["ros_topic_name"] == f"/{kind}/odom")
        odom["ros_topic_name"] = source
    rows.extend(extra)
    if len({row["ros_topic_name"] for row in rows}) != len(rows):
        raise ValueError("里程计与已配置的 ROS 桥接话题重复")
    path.write_text(bridge_yaml(rows), encoding="utf8")

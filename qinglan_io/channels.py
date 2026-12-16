"""按载具配置描述消息语义和方向。不创建节点，不导入任一版本的 ROS。"""
from __future__ import annotations
from dataclasses import dataclass


@dataclass(frozen=True)
class Channel:
    topic: str
    message: str              # 标准消息的 包名/类型名
    group: str                # 按接口用途选择，避免按前缀误转执行器
    frame: str = ""
    gz_topic: str | None = None  # 仅直连 Gazebo Transport 的接口有值

    @property
    def ros2_type(self):
        package, name = self.message.split("/")
        return f"{package}/msg/{name}"

    @property
    def input_to_sim(self):
        return self.group in {"command", "actuator"}


CLOCK = Channel("/clock", "rosgraph_msgs/Clock", "clock", gz_topic="/clock")
TF = "tf2_msgs/TFMessage"
TWIST = "geometry_msgs/Twist"
CLOUD = "sensor_msgs/PointCloud2"
SCAN = "sensor_msgs/LaserScan"
IMAGE = "sensor_msgs/Image"
INFO = "sensor_msgs/CameraInfo"
SCALAR = "std_msgs/Float64"


def unique(channels):
    result = list(channels)
    seen = set()
    for port in result:
        if port.topic in seen:
            raise ValueError("话题重复 " + port.topic)
        seen.add(port.topic)
    return result


def map_pose(kind):
    return Channel(f"/{kind}/map_pose", "geometry_msgs/PoseStamped", "pose", "map")


def pad_results():
    """tools/read_pad.py 独立运行时才有这些输出。"""
    fields = {
        "visible": "std_msgs/Bool", "qr": "std_msgs/String", "marker_id": "std_msgs/Int32",
        "corners": "geometry_msgs/PolygonStamped", "center_px": "geometry_msgs/PointStamped",
        "pose": "geometry_msgs/PoseStamped", "pose_valid": "std_msgs/Bool",
    }
    return [Channel("/quad/landing/" + name, msg, "pad") for name, msg in fields.items()]


def velocity(kind):
    return Channel(f"/{kind}/cmd_vel", TWIST, "command")


def ground(kind, cfg, *, merged=None, joints=()):
    """地面平台共用传感器，关节和底盘指令互斥。"""
    if kind not in ("rover", "car", "sedan", "offroad", "humanoid", "quadruped"):
        raise ValueError("未知地面载具")
    if bool(joints) != (kind in ("humanoid", "quadruped")):
        raise ValueError("关节清单和平台类型不一致")
    base = "/" + kind
    ports = [CLOCK]
    if kind == "rover":
        ports.append(Channel("/rover/drive", TWIST, "actuator", gz_topic="/rover/drive"))
    else:
        for name in joints or ("steer_left", "steer_right", "wheel_rl", "wheel_rr"):
            topic = base + "/actuator/" + name
            ports.append(Channel(topic, SCALAR, "actuator", gz_topic=topic))
    ports.extend([
        Channel(base + "/odom", "nav_msgs/Odometry", "odom", "odom", base + "/odom"),
        Channel("/tf", TF, "tf", gz_topic=base + "/tf"),
    ])
    if kind not in ("rover", "car"):
        ports.append(Channel(base + "/imu", "sensor_msgs/Imu", "sensor", "base_link", base + "/imu"))
    for device in cfg["sensors"]:
        topic, gz, frame = device["topic"], device["gz"], device["frame"]
        if device["kind"] == "lidar":
            if device["vertical_samples"] == 1:
                ports.append(Channel(topic + "/scan", SCAN, "sensor", frame, gz))
            ports.append(Channel(topic + "/points", CLOUD, "sensor", frame, gz + "/points"))
        elif device["kind"] == "mmwave":
            ports.append(Channel(topic + "/raw", CLOUD, "raw", frame, gz + "/points"))
            ports.append(Channel(topic + "/detections", CLOUD, "sensor", frame))
        elif device["kind"] == "depth":
            for suffix, msg in (("/depth_image", IMAGE), ("/image", IMAGE), ("/camera_info", INFO)):
                ports.append(Channel(topic + suffix, msg, "sensor", device["optical"], gz + suffix))
            # 光学点云由深度图和相机内参计算，不直接桥接 Gazebo 的原始点云。
            ports.append(Channel(topic + "/points", CLOUD, "sensor", device["optical"]))
        else:
            raise ValueError("未知传感器 " + device["kind"])
    if merged:
        prefix, frame = merged
        ports.extend([Channel(prefix + "/scan", SCAN, "sensor", frame),
                      Channel(prefix + "/points", CLOUD, "sensor", frame)])
    if cfg["sensors"]:
        ports.append(Channel("/tf_static", TF, "static_tf"))
    ports.append(map_pose(kind))
    if joints:
        ports.append(Channel(base + "/joint_states", "sensor_msgs/JointState", "joint",
                             gz_topic=base + "/joint_states"))
        ports.append(Channel(base + "/joint_targets", "sensor_msgs/JointState", "command"))
    else:
        ports.append(velocity(kind))
    return unique(ports)


def aircraft(kind):
    """飞行运动由 PX4 负责。此处只列感知、位姿和云台。"""
    ports = [CLOCK]

    def direct(topic, message, group="sensor"):
        ports.append(Channel(topic, message, group, gz_topic=topic))

    if kind == "quad":
        for side in ("up", "down"):
            direct(f"/quad/lidar/{side}/points", CLOUD)
        prefix = "/quad/landing"
    elif kind == "plane":
        prefix = "/plane/gimbal"
        for axis in ("yaw", "pitch"):
            direct(f"{prefix}/{axis}_cmd", SCALAR, "command")
        direct(prefix + "/joint_states", "sensor_msgs/JointState", "joint")
    else:
        raise ValueError("未知飞行器")
    direct(prefix + "/image", IMAGE)
    direct(prefix + "/camera_info", INFO)
    # 单独标明仿真对照数据。三端从场景位姿派生，不桥接到 PX4 或重写其原生估计。
    ports.append(Channel(f"/{kind}/sim_local_odom", "nav_msgs/Odometry", "odom",
                         f"ql_{kind}/sim_odom"))
    ports.extend([Channel("/tf", TF, "tf"), map_pose(kind)])
    return unique(ports)

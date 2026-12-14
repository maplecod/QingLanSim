"""将青岚载具的感知设备转换为 Gazebo Classic 11 / ROS Noetic 插件。"""
import xml.etree.ElementTree as ET
from . import GROUND, NEW


def _plugin(sensor, library, **options):
    plugin = ET.SubElement(sensor, "plugin", name="ql_ros1_" + sensor.attrib["name"],
                           filename="lib" + library + ".so")
    for name, value in options.items():
        ET.SubElement(plugin, name).text = str(value)
    return plugin


def _remove(node, *names):
    for name in names:
        for child in node.findall(name):
            node.remove(child)


def _ray(sensor, topic, frame, device_kind):
    # Classic 的 CPU ray 使用碰撞几何。保留原采样角度、量程、噪声和频率。
    beam = sensor.find("lidar")
    if beam is None:
        raise ValueError("缺少 lidar 配置 " + sensor.attrib["name"])
    sensor.set("type", "ray")
    beam.tag = "ray"
    options = dict(frameName=frame, pointsTopic=topic + (
        "/raw" if device_kind == "mmwave" else "/points"))
    if device_kind == "lidar" and int(beam.findtext("scan/vertical/samples", "1")) == 1:
        options["scanTopic"] = topic + "/scan"
    _plugin(sensor, "qinglan_ray", **options)


def _camera(sensor, topic, frame, kind, depth):
    camera = sensor.find("camera")
    if camera is None:
        raise ValueError("缺少 camera 配置 " + sensor.attrib["name"])
    _remove(camera, "optical_frame_id", "camera_info_topic")
    name = "ql_" + kind + "_" + sensor.attrib["name"]
    # ROS 话题使用绝对路径。每台设备独立的 cameraName 避免动态配置服务重名。
    options = dict(robotNamespace="/", cameraName=name, frameName=frame,
                   updateRate=0, imageTopicName=topic + "/image",
                   cameraInfoTopicName=topic + "/camera_info")
    library = "gazebo_ros_camera"
    if depth:
        sensor.set("type", "depth")
        library = "gazebo_ros_openni_kinect"
        # 公开 /points 由统一投影节点产生。原生点云留在单独的诊断命名空间，
        # 无订阅者时 OpenNI 插件不会计算它。
        internal = "/qinglan_internal/" + name
        options.update(depthImageTopicName=topic + "/depth_image",
                       depthImageCameraInfoTopicName=internal + "/depth_camera_info",
                       pointCloudTopicName=internal + "/points",
                       pointCloudCutoff=camera.findtext("clip/near"),
                       pointCloudCutoffMax=camera.findtext("clip/far"),
                       useDepth16UC1Format="false", hackBaseline=0)
    _plugin(sensor, library, **options)


def convert_sensors(model, kind, cfg=None):
    """仅处理本机感知载荷。PX4 自身的 IMU、定位、空速等设备由 PX4 适配器管理。"""
    if kind not in GROUND and kind not in ("quad", "plane"):
        raise ValueError("未知载具 " + kind)
    if kind in GROUND and cfg is None:
        raise ValueError("车辆传感器转换需要解析后的配置")
    devices = {s["name"]: s for s in cfg["sensors"]} if cfg is not None else {}
    for sensor in model.findall("link/sensor"):
        name, original = sensor.attrib["name"], sensor.attrib["type"]
        if kind in NEW and name == "body_imu" and original == "imu":
            # Noetic 插件每个物理步都回调，按传感器采样率限制发布，避免重复发送同一帧。
            _remove(sensor, "topic", "gz_frame_id")
            _plugin(sensor, "gazebo_ros_imu_sensor", robotNamespace="/" + kind,
                    topicName="/" + kind + "/imu", frameName="base_link",
                    updateRateHZ=sensor.findtext("update_rate", "100"), gaussianNoise=0,
                    initialOrientationAsReference="false")
            continue
        if original not in ("gpu_lidar", "rgbd_camera", "camera"):
            continue
        if kind in GROUND:
            if name not in devices:
                continue
            spec = devices[name]
            topic, frame = spec["topic"], spec.get("optical", spec["frame"])
            device_kind = spec["kind"]
        elif ((kind == "quad" and name in ("lidar_up", "lidar_down", "landing_camera"))
              or (kind == "plane" and name == "gimbal_camera")):
            topic, frame = sensor.findtext("topic"), sensor.findtext("gz_frame_id")
            if not topic or not frame:
                raise ValueError("飞行器载荷缺少话题或坐标系 " + name)
            if original == "camera" and topic.endswith("/image"):
                topic = topic[:-len("/image")]
            device_kind = "lidar" if original == "gpu_lidar" else "camera"
        else:
            continue
        _remove(sensor, "topic", "gz_frame_id")
        if original == "gpu_lidar":
            _ray(sensor, topic, frame, device_kind)
        else:
            _camera(sensor, topic, frame, kind, original == "rgbd_camera")
    return model

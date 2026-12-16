#!/usr/bin/env python3
"""Ubuntu / Gazebo Harmonic 只读联调。静态检查无需启动仿真，实时检查需先启动对应示例。"""
import argparse
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor


ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(ROOT))
    sys.dont_write_bytecode = True

from fleet.articulation import joint_table
from fleet.profiles import NEW, LEGS
from tools.ros_interfaces import ports_for

KINDS = ("car", "quad", "plane", *NEW)
GROUND = ("car", *NEW)
DEMOS = {k: ROOT / "worlds" / f"demo_{k}.sdf" for k in KINDS}


def run(args, timeout):
    """所有命令均为只读。独立保留 stdout，避免把 stderr 中的提示当成消息。"""
    try:
        result = subprocess.run(args, timeout=timeout, capture_output=True,
                                encoding="utf-8", errors="replace", cwd=ROOT)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f"{timeout:g} 秒内未完成 {' '.join(args[:3])}")
    if result.returncode:
        detail = (result.stderr.strip() or result.stdout.strip())[:480]
        raise RuntimeError(f"{' '.join(args[:3])} 返回 {result.returncode}。{detail}")
    return result.stdout, result.stderr


def static_checks(timeout):
    models = ROOT / "models"
    samples=[ROOT / "worlds" / name for name in ("demo_dock.sdf","demo_pad_check.sdf","demo_rover.sdf")]
    files = set(models.glob("*/model.sdf")) | {models / f"ql_{k}" / "model.sdf" for k in KINDS}
    failed = 0
    for path in [*DEMOS.values(), *samples, *sorted(files)]:
        label = path.relative_to(ROOT)
        try:
            if not path.is_file():
                raise RuntimeError("缺少文件")
            out, err = run(["gz", "sdf", "-k", str(path)], timeout)
            report = (out + "\n" + err).strip()
            if re.search(r"(?i)\b(?:error|invalid)\b|\[Err\]", report):
                raise RuntimeError(report[:640])
            if not re.search(r"(?im)^\s*valid\.?\s*$", report):
                raise RuntimeError("未识别到 gz sdf 的 Valid 结果，请手动核对版本及输出。" + report[:280])
            print(f"[通过] {label}")
            if err.strip():
                print("  诊断", err.strip()[:480])
        except (RuntimeError, OSError) as exc:
            print(f"[未通过] {label}  {exc}")
            failed += 1
    print("仅检查 SDF 格式和语义。插件加载、网格显示及物理行为需在仿真中核对。")
    return int(bool(failed))


def check_gz(topic, pattern, timeout):
    count = "2" if topic.endswith("/clock") else "1"
    out, err = run(["gz", "topic", "-t", topic, "-e", "-n", count], timeout)
    if count == "2":
        stamps = []
        for block in re.findall(r"\bsim\s*\{([^}]*)\}", out):
            parts = dict(re.findall(r"\b(sec|nsec):\s*(\d+)", block))
            stamps.append(int(parts.get("sec", 0)) * 10**9 + int(parts.get("nsec", 0)))
        if len(stamps) < 2 or stamps[-1] <= stamps[0]:
            raise RuntimeError("未读到递增的 sim 时间，请检查暂停状态或 gz topic 输出格式")
        return "仿真时间递增"
    if not re.search(pattern, out):
        raise RuntimeError("未识别到预期消息或模型名。" + err.strip()[:180])
    return "已收到"


def check_actuator(topic, msg, timeout):
    # 先查端点，避免把检查工具自身的 echo 订阅算作仿真插件。
    info, _ = run(["gz", "topic", "-i", "-t", topic], timeout)
    pubs, subs = set(), set()
    section = None
    for line in info.splitlines():
        line = line.strip()
        if line.startswith("Publishers"):
            section = pubs
        elif line.startswith("Subscribers"):
            section = subs
        elif section is not None and msg in line and "://" in line:
            section.add(line.split(",")[0].strip())
    if not pubs or not subs:
        raise RuntimeError(f"未确认 {msg} 的发布和订阅两端。请核对 gz topic -i -t {topic} 的输出")
    # PX4 的 ESC 接口也会订阅自己的输出，需看到独立的接收端。
    if not subs.difference(pubs):
        raise RuntimeError("仅发现同地址收发，无法确认独立的 Gazebo 接收端")
    out, err = run(["gz", "topic", "-t", topic, "-e", "-n", "1"], timeout)
    if msg == "gz.msgs.Actuators":
        values = re.findall(r"\bvelocity:\s*(\S+)", out)
        expected = 4 if topic.startswith("/ql_quad/") else 1
        if len(values) < expected or not all(math.isfinite(float(x)) for x in values):
            raise RuntimeError(f"未读到 {expected} 路有效电机速度，请核对 PX4 输出与消息格式")
    elif out and not out.strip():
        # Proto3 的 Double.data=0 可能只输出换行。必须已正常完成 -n 1。
        return "收发端已发现，收到空白帧（可能为零值）"
    else:
        value = re.search(r"\bdata:\s*(\S+)", out)
        if not value or not math.isfinite(float(value.group(1))):
            raise RuntimeError("未读到有效舵机值。" + err.strip()[:160])
    return "收发端已发现，已收到命令帧"


def check_ros(topic, msg, timeout):
    out, _ = run(["ros2", "topic", "echo", topic, msg, "--once",
                  "--qos-reliability", "best_effort"], timeout)
    if msg == "nav_msgs/msg/Odometry":
        if not all(re.search(r"(?m)^" + key + ":", out) for key in ("header", "pose", "twist")):
            raise RuntimeError("未读到有效的 ROS 2 里程计消息")
    else:
        sample = re.search(r"(?m)^data:\s*(\S+)", out)
        if not sample or not math.isfinite(float(sample.group(1))):
            raise RuntimeError("未读到有效的 ROS 2 控制器输出")
    return "ROS 2 已收到"


def joint_values(text, field):
    """ros2 topic echo 的普通列表或行内列表。只解析 JointState 的简单标量字段。"""
    section = re.search(r"(?ms)^" + field + r":(.*?)(?=^\w+:|^---|\Z)", text)
    if not section:
        raise RuntimeError("关节反馈缺少 " + field)
    block = section[1].strip()
    values = (block[1:-1].split(",") if block.startswith("[") and block.endswith("]")
              else re.findall(r"(?m)^[ \t]*-[ \t]+(.+)$", block))
    return [value.strip().strip("'\"") for value in values]


def check_joints(topic, text):
    kind = topic.split("/")[1]
    if kind not in LEGS:
        if not all("gimbal_" + axis in text for axis in ("yaw", "pitch")):
            raise RuntimeError("未确认云台的两个关节名称")
        return "云台偏航与俯仰状态已收到"
    expected = {j["name"] for j in joint_table(kind)}
    names = [s.rsplit("::", 1)[-1] for s in joint_values(text, "name")]
    angles = joint_values(text, "position")
    if len(names) != len(expected) or set(names) != expected:
        raise RuntimeError(f"{kind} 应反馈全部 {len(expected)} 个不同的具名关节")
    if len(angles) != len(names) or not all(math.isfinite(float(a)) for a in angles):
        raise RuntimeError("关节位置不完整或存在非有限数值")
    return f"已收到 {len(names)} 个关节的实际角度"


def check_imu(text):
    for field, axes in (("orientation", "xyzw"), ("angular_velocity", "xyz"),
                        ("linear_acceleration", "xyz")):
        pattern = "(?m)^" + field + ":" + "".join(r"\s+" + a + r":\s*(\S+)" for a in axes)
        match = re.search(pattern, text)
        if not match or not all(math.isfinite(float(x)) for x in match.groups()):
            raise RuntimeError("IMU 数据缺失或无效 " + field)
        if field == "orientation" and not math.isclose(math.hypot(*map(float, match.groups())),
                                                      1., abs_tol=.01):
            raise RuntimeError("IMU 姿态四元数未归一化")
    return "已收到 IMU 姿态、角速度及线加速度"


def check_payload(topic, msg, timeout):
    # 只取带头的 ROS 2 消息摘要，避免图像或点云的二进制数据淹没终端。
    flags = [] if msg.endswith("JointState") else ["--no-arr"]
    out, _ = run(["ros2", "topic", "echo", topic, msg, "--once", *flags,
                  "--qos-reliability", "best_effort"], timeout)
    if msg.endswith("Imu"):
        return check_imu(out)
    if msg.endswith("JointState"):
        return check_joints(topic, out)
    if msg.endswith("LaserScan"):
        steps = re.search(r"(?m)^angle_increment:\s*(\S+)",out)
        if not steps or not math.isfinite(float(steps[1])) or float(steps[1]) <= 0:
            raise RuntimeError("无有效水平扫描角分辨率")
        if topic.startswith("/car/") and not math.isclose(float(steps[1]), math.pi/360, rel_tol=.001):
            raise RuntimeError("默认激光数据应为 0.5 度角分辨率")
        return "已收到水平扫描"
    if msg.endswith("Int32"):
        match = re.search(r"(?m)^data:\s*(-?\d+)", out)
        if not match or int(match[1]) not in (0,31):
            raise RuntimeError("当前没有看到任一登记标记")
        return "当前标记 ID "+match[1]
    if msg.endswith("PoseStamped"):
        xyz = re.search(r"position:\s+x:\s*(\S+)\s+y:\s*(\S+)\s+z:\s*(\S+)", out)
        if not xyz or not all(math.isfinite(float(v)) for v in xyz.groups()) or float(xyz[3])<=0:
            raise RuntimeError("未取得有效的板面相对位姿")
        return "相机光学系下的降落板中心 (m) "+str(tuple(round(float(v),4) for v in xyz.groups()))
    if msg.endswith("String"):
        if "QL-PAD-01" not in out:
            raise RuntimeError("未识别到目标平台。仅在静态验码场景使用此检查")
        return "已识别 QL-PAD-01"
    values=dict(re.findall(r"(?m)^(height|width):\s*(\d+)",out))
    if (topic.endswith("/detections") and values.get("height") == "1"
            and values.get("width") == "0" and re.search(r"(?m)^row_step:\s*0\s*$", out)):
        return "已收到毫米波检测帧，当前无目标"
    if int(values.get("width","0"))<1 or int(values.get("height","0"))<1:
        raise RuntimeError("未读到有效的宽度与高度")
    return "已收到 %s × %s" % (values["width"],values["height"])


def payload_checks(kind, timeout, config=None):
    jobs=[]
    if kind in NEW:
        # 按实际配置检查。多线激光雷达只发布点云，单线雷达额外检查水平扫描。
        jobs.extend((p.topic, p.ros2_type) for p in ports_for(kind, config)
                    if p.group in ("sensor", "raw", "joint"))
    elif kind == "car":
        jobs.append(("/car/imu", "sensor_msgs/msg/Imu"))
        for head in ("front","rear","top"):
            jobs.append((f"/car/lidar/{head}/scan","sensor_msgs/msg/LaserScan"))
            jobs.append((f"/car/lidar/{head}/points","sensor_msgs/msg/PointCloud2"))
    elif kind in ("quad","check"):
        if kind == "quad":
            for direction in ("up","down"):
                jobs.append(("/quad/lidar/"+direction+"/points","sensor_msgs/msg/PointCloud2"))
        prefix="/quad/landing"
        if kind=="check":
            jobs.extend([(prefix+"/qr","std_msgs/msg/String"), (prefix+"/marker_id","std_msgs/msg/Int32"),
                         (prefix+"/pose","geometry_msgs/msg/PoseStamped")])
    else:
        prefix="/plane/gimbal"
        jobs.append((prefix+"/joint_states","sensor_msgs/msg/JointState"))
    if kind not in GROUND:
        jobs.extend([(prefix+"/image","sensor_msgs/msg/Image"),(prefix+"/camera_info","sensor_msgs/msg/CameraInfo")])
    failed=0
    with ThreadPoolExecutor(max_workers=5) as pool:
        pending=[(t,pool.submit(check_payload,t,m,timeout)) for t,m in jobs]
        for topic,probe in pending:
            try:print(f"[通过] {topic}  {probe.result()}")
            except (RuntimeError,OSError,ValueError) as exc:
                print(f"[未确认] {topic}  {exc}")
                failed+=1
    return int(bool(failed))


def live_checks(kind, world, timeout):
    model = "ql_" + kind
    base = "/world/" + world
    jobs = [(check_gz, base + "/clock", ""),
            (check_gz, base + "/pose/info", rf'\bname:\s*"{model}"')]
    if kind in GROUND:
        for port in ports_for(kind):
            if port.group in ("odom", "actuator"):
                jobs.append((check_ros, port.topic, port.ros2_type))
            elif port.group == "joint" or port.message == "sensor_msgs/Imu":
                jobs.append((check_payload, port.topic, port.ros2_type))
    else:
        link = f"{base}/model/{model}/link/"
        for sensor in ("imu", "air_pressure", "magnetometer", "navsat"):
            jobs.append((check_gz, f"{link}base_link/sensor/{sensor}_sensor/{sensor}", r"\bheader\s*\{"))
        jobs.append((check_actuator, f"/{model}/command/motor_speed", "gz.msgs.Actuators"))
        if kind == "plane":
            jobs.append((check_gz, link + "airspeed_link/sensor/air_speed/air_speed", r"\bheader\s*\{"))
            for index in range(6):
                jobs.append((check_actuator, f"/model/{model}/servo_{index}", "gz.msgs.Double"))
    failed = 0
    print(f"只读检查 {world} / {model}。不解锁、不发布指令。", flush=True)
    with ThreadPoolExecutor(max_workers=8) as pool:
        probes = [(topic, pool.submit(fn, topic, arg, timeout)) for fn, topic, arg in jobs]
        for topic, probe in probes:
            try:
                print(f"[通过] {topic}  {probe.result()}", flush=True)
            except (RuntimeError, OSError, ValueError) as exc:
                failed += 1
                print(f"[未确认] {topic}  {exc}", flush=True)
    print(f"共 {len(jobs)} 项，已确认 {len(jobs) - failed} 项。仅检查通信，无法证明执行器动作或闭环稳定性。")
    if failed:
        print("检查世界名、运行状态、GZ_PARTITION 和 gz topic 的 -n/-i 支持。不同版本输出格式可能无法识别。")
        if kind in GROUND:
            print("确认 ROS 2 环境、ROS_DOMAIN_ID、桥接与控制器已启动，ros2 topic echo 支持 --once。")
        else:
            print("确认 PX4 已绑定此模型。未解锁时部分版本可能不发送执行器帧，无需为本检查解锁。")
            if kind == "plane":
                print("部分版本使用内建空速或仅输出前四路舵机，请检查本机 4003 机架参数及 Gazebo 空速插件。")
    return int(bool(failed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--payload", choices=(*KINDS, "check"), help="检查 ROS 2 载荷。check 用于 dock --start check 及已启动的识别节点")
    parser.add_argument("--config", type=Path, help="与新地面平台 --payload 对应的传感器 TOML")
    parser.add_argument("--live", choices=KINDS, help="仅检查正在运行的示例，默认仅检查 SDF")
    parser.add_argument("--world", help="实际 SDF 中的世界名，默认从对应 demo 读取")
    parser.add_argument("--timeout", type=float, default=12, help="每次命令超时秒数，默认 12")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须是正有限数")
    if args.world and not args.live:
        parser.error("--world 需与 --live 一起使用")
    if args.config and args.payload not in NEW:
        parser.error("--config 搭配 --payload sedan、offroad、humanoid 或 quadruped 使用")
    if args.payload:
        if args.live:parser.error("--payload 和 --live 请分别执行")
        if not shutil.which("ros2"):parser.error("请先加载 ROS 2")
        try:
            return payload_checks(args.payload, args.timeout, args.config)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    for cmd in (["gz", "ros2"] if args.live in GROUND else ["gz"]):
        if not shutil.which(cmd):
            parser.error(f"找不到 {cmd}。请安装 Gazebo Harmonic，并在检查地面平台时加载 ROS 2 环境")
    paths = [str(ROOT / "models"), str(ROOT / "worlds"), os.getenv("GZ_SIM_RESOURCE_PATH", "")]
    os.environ["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(filter(None, paths))
    if not args.live:
        return static_checks(args.timeout)
    try:
        world = args.world or ET.parse(DEMOS[args.live]).find("world").attrib["name"]
    except (OSError, ET.ParseError, KeyError, AttributeError) as exc:
        parser.error(f"无法读取默认世界名，请指定 --world。{exc}")
    try:
        return live_checks(args.live, world, args.timeout)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    sys.exit(main())

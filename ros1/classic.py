"""从共用模型临时装配 Gazebo Classic 11 世界及 Noetic 启动文件。"""
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET

from fleet.assemble import (DEFAULT_SCENE, NAME, ROOT, SHOWCASE, build_world,
                            quad_pose_on_car, scene_file, xml)
from qinglan_frames.catalog import scene_key, to_local, write_manifest
from qinglan_rover.build import world_file
from qinglan_rover.chassis import RADIUS, TRACK
from . import GROUND, LEGS, NEW, WHEELED
from .sensors import convert_sensors


# flight.px4_runtime 固定使用实例 0。这里连接 PX4 的伴飞计算机 UDP 端口，
# 与 Classic 动力学插件连接的 TCP 4560 相互独立。
SITL_FCU_URL = "udp://:14540@127.0.0.1:14580"


def mavros_url(args):
    """将可选 MAVROS 参数解析为一个字面量地址，不在离线导出时导入 ROS。"""
    url = getattr(args, "fcu_url", None)
    if not getattr(args, "mavros", False):
        if url is not None:
            raise ValueError("--fcu-url 需要同时指定 --mavros")
        return None
    if args.kind not in ("quad", "plane", "dock") or args.no_px4 or args.start == "check":
        raise ValueError("--mavros 需要启用 PX4 的 quad、plane 或动态 dock 场景")
    if url is None:
        return SITL_FCU_URL
    if not url.strip() or "$(" in url or any(ord(c) < 32 for c in url):
        raise ValueError("--fcu-url 需要非空的连接地址，不能包含控制字符或 roslaunch 替换表达式")
    return url.strip()


def check_mavros():
    """仅在实际启动 MAVROS 前检查 Noetic 包，允许 catkin 覆盖系统安装。"""
    for package in ("mavros", "mavros_msgs"):
        result = subprocess.run(["rospack", "find", package], capture_output=True, text=True)
        path = result.stdout.strip()
        if result.returncode or not path:
            raise RuntimeError(f"缺少 ROS 1 包 {package}，请加载 Noetic 工作区并按 docs/PX4_MAVROS.md 安装依赖")
        if package == "mavros" and not (Path(path) / "launch/px4.launch").is_file():
            raise RuntimeError(f"找不到 {path}/launch/px4.launch，请检查 ROS 1 MAVROS 的安装")


def value(parent, key, text):
    child = parent.find(key)
    if child is None:
        child = ET.SubElement(parent, key)
    child.text = str(text)


def classic_world(root, flight=False):
    """把世界的物理引擎和相机视角换成 Classic 语义，保留静态几何和光源。"""
    root.set("version", "1.7")
    world = root.find("world")
    for plugin in world.findall("plugin"):
        if plugin.get("filename", "").startswith("gz-sim-"):
            world.remove(plugin)
    gui = world.find("gui")
    if gui is not None:
        view = gui.findtext("plugin[@filename='MinimalScene']/camera_pose")
        world.remove(gui)
        if view:
            camera = ET.SubElement(ET.SubElement(world, "gui"), "camera", name="user_camera")
            value(camera, "pose", view)
            clip = ET.SubElement(camera, "clip")
            value(clip, "near", 0.025)
            value(clip, "far", 12000)
    physics = world.find("physics")
    if physics is None:
        physics = ET.SubElement(world, "physics")
    physics.set("type", "ode")
    physics.set("name", "qinglan_ode")
    value(physics, "max_step_size", 0.004 if flight else 0.001)
    value(physics, "real_time_update_rate", 250 if flight else 1000)
    value(physics, "real_time_factor", 1)
    # Classic 依据 file:// 解析本机网格，输出目录和工程根目录可以不同。
    for uri in world.iter("uri"):
        if uri.text and Path(uri.text).is_absolute():
            uri.text = "file://" + Path(uri.text).as_posix()
    return world


def payload_frames(model, kind):
    """直接从载荷安装位姿导出外参，避免在 TF 节点中维护第二套数值。"""
    if kind in LEGS:
        from fleet.articulation import joint_table
        return [dict(parent=j["parent"], child=j["child"], xyz=j["xyz"],
                     joint=j["name"], axis=j["axis"]) for j in joint_table(kind)]
    frames = []
    if kind not in ("quad", "plane"):
        return frames
    for link in model.findall("link"):
        for sensor in link.findall("sensor"):
            if sensor.get("type") not in ("gpu_lidar", "camera"):
                continue
            frames.append(dict(parent=NAME[kind] + "/" + link.get("name"),
                               child=sensor.findtext("gz_frame_id"),
                               pose=list(map(float, sensor.findtext("pose", "0 0 0 0 0 0").split())),
                               optical=sensor.get("type") == "camera"))
    if kind == "plane":
        for name, parent in (("gimbal_yaw", "base_link"), ("gimbal_pitch", "gimbal_yaw_link")):
            child = name + "_link"
            def xyz(link_name):
                node = model.find("link[@name='" + link_name + "']")
                return [float(x) for x in node.findtext("pose", "0 0 0 0 0 0").split()[:3]]
            frames.append(dict(parent="ql_plane/" + parent, child="ql_plane/" + child, joint=name,
                               xyz=[x-y for x, y in zip(xyz(child), xyz(parent))]))
    return frames


def convert_model(model, kind, cfg, *, fixed=False, px4=None):
    for plugin in model.findall("plugin"):
        model.remove(plugin)
    # Gazebo Sim 的 IMU 等由 PX4 Classic 的传感器套件接替。
    for link in model.findall("link"):
        for sensor in link.findall("sensor"):
            if kind in NEW and sensor.get("name") == "body_imu" and sensor.get("type") == "imu":
                continue
            if sensor.get("type") not in ("camera", "gpu_lidar", "rgbd_camera"):
                link.remove(sensor)
    frames = payload_frames(model, kind)
    convert_sensors(model, kind, cfg)
    if px4 and kind in ("plane", "quad"):
        from .flight import attach_px4
        attach_px4(model, kind, px4)
    if not fixed:
        plugin = ET.SubElement(model, "plugin", name="qinglan_" + kind + "_drive",
                               filename="libqinglan_drive.so")
        value(plugin, "kind", kind)
        if kind in LEGS:
            value(plugin, "servo_names", " ".join(f["joint"] for f in frames))
        elif kind in WHEELED:
            value(plugin, "command_timeout", cfg["vehicle"]["command_timeout"])
        if kind == "rover":
            value(plugin, "wheel_radius", RADIUS)
            value(plugin, "wheel_separation", TRACK)
    return frames


def make_launch(folder, kind, ground, fixed, px4, gui, qr, rviz=False, *, fcu_url=None):
    """roslaunch 负责 ROS Master、Gazebo、原生节点退出和进程清理。"""
    root = ET.Element("launch")
    for name, v in (("/use_sim_time", "true"), ("/qinglan/classic_kind", kind)):
        ET.SubElement(root, "param", name=name, value=v)
    ET.SubElement(root, "env", name="QINGLAN_ROOT", value=str(ROOT))
    ET.SubElement(root, "env", name="PYTHONDONTWRITEBYTECODE", value="1")
    env = os.environ.copy()
    paths = [str(Path(p)/"lib") for p in env.get("CMAKE_PREFIX_PATH", "").split(os.pathsep) if p]
    paths.extend(env.get("GAZEBO_PLUGIN_PATH", "").split(os.pathsep))
    env["GAZEBO_PLUGIN_PATH"] = os.pathsep.join(dict.fromkeys(filter(None, paths)))
    if px4:
        from .flight import px4_environment
        from fleet.flight_limits import write_limits
        air = "quad" if kind == "dock" else kind
        _, env = px4_environment(px4, air, env)
        write_limits(folder, air)
    for name in ("GAZEBO_PLUGIN_PATH", "GAZEBO_MODEL_PATH", "LD_LIBRARY_PATH"):
        if env.get(name) and (px4 or name == "GAZEBO_PLUGIN_PATH"):
            ET.SubElement(root, "env", name=name, value=env[name])
    start = ET.SubElement(root, "include", file="$(find gazebo_ros)/launch/empty_world.launch")
    for arg, val in (("world_name", shlex.quote(str(folder/"sim.world"))), ("paused", "false"),
                     ("use_sim_time", "true"), ("physics", "ode"), ("server_required", "true"),
                     ("gui", str(gui).lower()), ("gui_required", str(gui).lower())):
        ET.SubElement(start, "arg", name=arg, value=val)

    def node(module, *args):
        ET.SubElement(root, "node", pkg="qinglan_classic", type="qinglan_node",
                      name="qinglan_" + module, output="screen", required="true",
                      args=" ".join(shlex.quote(str(v)) for v in (module, *args)))
    if px4:
        node("px4", air, px4, folder)
        if fcu_url is not None:
            # 只启动 MAVROS，避免重复创建 Gazebo、机体、飞控或地面站链路。
            mavros = ET.SubElement(root, "include", file="$(find mavros)/launch/px4.launch")
            ET.SubElement(mavros, "arg", name="fcu_url", value=fcu_url)
            ET.SubElement(mavros, "arg", name="gcs_url", value="")
    if ground and not fixed:
        node("ground", ground, folder/"devices.json")
    if kind not in ("map", "fleet"):
        node("frames", folder/"coordinates.json")
    if qr:
        node("pad_reader")
    if rviz:
        ET.SubElement(root, "node", pkg="rviz", type="rviz", name="qinglan_rviz",
                      args="-d " + shlex.quote(str(folder/"sensors.rviz")))
    xml(folder/"classic.launch", root)


def generate(args, folder):
    fcu_url = mavros_url(args)
    folder = Path(folder).resolve()
    folder.mkdir(exist_ok=True, parents=True)
    kind = args.kind
    source = (world_file if kind == "rover" else scene_file)(args.world or DEFAULT_SCENE[kind])
    scene = scene_key(source)
    spawn = to_local(scene, args.spawn_map) if args.spawn_map is not None else args.spawn
    mode = args.start or "pad"
    fixed = kind == "dock" and mode == "check"
    display = kind in ("map", "fleet")
    ground = "car" if kind == "dock" else kind if kind in GROUND else None
    flight = kind in ("quad", "plane", "dock") and not (fixed or args.no_px4)
    px4 = args.px4.expanduser().resolve() if flight else None
    distance = 1.0 if args.pad_distance is None else args.pad_distance
    if px4 and not px4.is_dir():
        raise ValueError("缺少 PX4 Classic 目录。指定 --px4 或用 --no-px4 进行地面测试。")
    # 装配器产生的 Harmonic 中间文件只存在于临时目录，避免向用户输出无效的 ROS 2 桥表。
    with tempfile.TemporaryDirectory(prefix="ql_source_") as tmp:
        sdf, _, pose = build_world(kind, tmp, source, args.config, spawn, None, args.overview,
                                   dock_start=mode, pad_distance=distance)
        root = ET.parse(sdf).getroot()
        cfg = None
        if ground and not fixed:
            cfg = json.loads((Path(tmp)/"devices.json").read_text(encoding="utf8"))
    world = classic_world(root, flight)
    if display:
        members = list(SHOWCASE) if kind == "fleet" else []
    else:
        members = [(ground or kind, pose)]
        if kind == "dock":
            members.append(("quad", quad_pose_on_car(pose, mode, distance)))
    frames = []
    for k, _ in members:
        name = cfg["vehicle"]["name"] if k == "rover" and cfg else NAME[k]
        model = world.find("model[@name='" + name + "']")
        if model is None:
            raise ValueError("找不到模型 " + name)
        if display or (fixed and k == "car"):
            # 展示或验码时不创建车控，也不让未启用的车辆传感器留在场景内。
            for link in model.findall("link"):
                for sensor in link.findall("sensor"):
                    link.remove(sensor)
            for plugin in model.findall("plugin"):
                model.remove(plugin)
            continue
        frames.extend(convert_model(model, k, cfg if k == ground else None, fixed=fixed, px4=px4))
    data = write_manifest(folder, scene, members, fixed=fixed or display,
                          broadcast_tf=not args.no_map_tf)
    data["payload_frames"] = frames
    def save(name, content):
        (folder/name).write_text(json.dumps(content, ensure_ascii=False, indent=2, allow_nan=False)+"\n",
                                 encoding="utf8")
    save("coordinates.json", data)
    if cfg:
        save("devices.json", cfg)
    xml(folder/"sim.world", root)
    if not display:
        from .rviz import layout
        save("sensors.rviz", layout(members, cfg, fixed, args.no_map_tf))
    make_launch(folder, kind, ground, fixed, px4, not args.headless, args.qr, args.rviz,
                fcu_url=fcu_url)
    from qinglan_frames import lifecycle
    lifecycle.export(args, "classic", scene, members, folder)
    return data


def launch(args, folder):
    if not args.generate_only:
        if sys.platform != "linux" or os.environ.get("ROS_DISTRO") != "noetic" or not shutil.which("roslaunch"):
            raise RuntimeError("请在 Ubuntu 20.04 加载 /opt/ros/noetic/setup.bash 和独立 catkin 工作区。")
        if not shutil.which("gzserver"):
            raise RuntimeError("未找到 Gazebo Classic 11 的 gzserver")
        if mavros_url(args) is not None:
            check_mavros()
        if args.kind not in ("fleet", "map"):
            found = subprocess.run(["rospack", "find", "qinglan_classic"], capture_output=True)
            if found.returncode:
                raise RuntimeError("请先 bash ros1/build.sh 并 source 对应的 devel/setup.bash")
            paths = [Path(p)/"lib" for p in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep) if p]
            if not any(all((d / ("libqinglan_" + n + ".so")).is_file() for n in ("drive", "ray")) for d in paths):
                raise RuntimeError("未找到编译好的两个 Classic 插件，请检查 catkin 工作区")
        if args.qr:
            try:
                import cv2
                from .pad_reader import detector_for
                detector_for(cv2)
            except (ImportError, AttributeError, ValueError) as exc:
                raise RuntimeError("--qr 需要可用的 cv2.aruco。"+str(exc)) from exc
    data = generate(args, folder)
    print("ROS 1 Noetic · Gazebo Classic 11 ·", args.kind, folder/"sim.world", flush=True)
    for kind, record in data["agents"].items():
        print(kind, "场景起点", record["local"], "map", record["map"], flush=True)
    if args.no_px4:
        print("地面感知测试，未启动 PX4、旋翼或气动插件。", flush=True)
    if args.generate_only:
        print("仅生成文件。使用 roslaunch", folder/"classic.launch")
        return 0
    if getattr(args, "lifecycle", None) is not None:
        from .lifecycle import run_managed
        return run_managed(args, folder, data)
    process = subprocess.Popen(["roslaunch", str(folder/"classic.launch")])
    try:
        return process.wait()
    except KeyboardInterrupt:
        # 同一前台进程组里的 roslaunch 也收到 SIGINT，等它关闭 gzserver 后才能清理临时文件。
        try:
            process.wait(timeout=25)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait()
        return 130

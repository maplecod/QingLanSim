"""ROS 1 的 PX4 SITL 后端，仅处理 Ubuntu 20.04 / Gazebo Classic 11。

由用户本地 PX4 源码树提供对应版本的动力学、控制通道、仿真传感器和
MAVLink 配置。青岚提供可视外形、碰撞、载荷及云台。不下载或改写 PX4。
"""
from copy import deepcopy
import os
from pathlib import Path
from xml.etree import ElementTree as ET


AIRFRAMES = {"quad": "iris", "plane": "plane"}


def _layout(root, kind):
    if kind not in AIRFRAMES:
        raise ValueError("PX4 Classic 仅支持 quad 或 plane")
    if not root:
        raise ValueError("请通过 --px4 指定已构建 Gazebo Classic 的 PX4 源码根目录")
    root = Path(root).expanduser().resolve()
    build = root / "build/px4_sitl_default"
    models = root / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
    name = AIRFRAMES[kind]
    sdf = models / name / (name + ".sdf")
    if not sdf.is_file():
        target = "gazebo-classic" if kind == "quad" else "gazebo-classic_plane"
        raise ValueError(f"找不到 {sdf}。请初始化 PX4 子模块，在源码根目录执行 "
                         f"DONT_RUN=1 make px4_sitl_default {target}")
    return build, models, sdf


def px4_environment(root, kind, env):
    """校验 Classic 构建并为 gzserver 和 PX4 准备相同的插件环境。"""
    build, models, _ = _layout(root, kind)
    binary = build / "bin/px4"
    if not binary.is_file() or not os.access(str(binary), os.X_OK):
        raise ValueError(f"没有可用的 PX4 SITL 程序 {binary}")
    etc = build / "etc"
    airframe = "gazebo-classic_" + AIRFRAMES[kind]
    if (not (etc / "init.d-posix/rcS").is_file()
            or not list((etc / "init.d-posix/airframes").glob("[0-9]*_" + airframe))):
        raise ValueError(f"PX4 构建目录缺少启动脚本或 {airframe} 机型，请检查版本及子模块")
    # 避免误用其他 PX4 工程的同名共享库。
    plugin = next((build / d for d in ("build_gazebo-classic", "build_gazebo")
                   if (build / d / "libgazebo_mavlink_interface.so").is_file()), None)
    if not plugin:
        raise ValueError("缺少 PX4 Gazebo Classic 插件。请构建 gazebo-classic 目标")

    settings = dict(env)
    for key in ("PX4_SYS_AUTOSTART", "PX4_SIMULATOR", "PX4_GZ_STANDALONE",
                "PX4_GZ_MODEL", "PX4_GZ_MODEL_POSE", "PX4_GZ_MODEL_NAME", "PX4_GZ_WORLD"):
        settings.pop(key, None)
    settings["PX4_SIM_MODEL"] = airframe
    for key, path in (("GAZEBO_MODEL_PATH", models), ("GAZEBO_PLUGIN_PATH", plugin),
                      ("LD_LIBRARY_PATH", plugin)):
        entries = [str(path)] + settings.get(key, "").split(os.pathsep)
        settings[key] = os.pathsep.join(dict.fromkeys(filter(None, entries)))
    return binary, settings


def px4_runtime(root, kind, env, folder):
    """在场景目录中准备参数和启动脚本，不向外部 PX4 工程写入文件。"""
    from fleet.flight_limits import sitl_command
    binary, settings = px4_environment(root, kind, env)
    command, work = sitl_command(binary, kind, folder, classic=True)
    return command, work, settings


def _surface(link, joint):
    """名称只用来给实际舵面附加外观，飞控通道和气动插件均沿用 PX4 原值。"""
    token = (link + " " + joint).lower()
    if "elevator" in token:
        return "elevator"
    if "rudder" in token:
        return "rudder"
    for side in ("left", "right"):
        if side in token:
            if "aileron" in token or "elevon" in token:
                return side + "_elevon"
            if "flap" in token:
                return side + "_flap"
    return None


def _copy_parts(target, source):
    for part in source:
        if part.tag in ("visual", "collision", "sensor"):
            target.append(deepcopy(part))


def _mount(target, source):
    """把运动件的几何和安装位置匹配到青岚机身，保留 PX4 物理链和插件引用。"""
    old = target.find("pose")
    if old is not None:
        target.remove(old)
    if source.find("pose") is not None:
        target.insert(0, deepcopy(source.find("pose")))
    _copy_parts(target, source)


def attach_px4(model, kind, px4_root):
    """在已转换 ROS 1 载荷的动态机体上就地装配。异常时保持输入模型不变。"""
    _, _, sdf = _layout(px4_root, kind)
    try:
        air = ET.parse(str(sdf)).find("model")
    except ET.ParseError as exc:
        raise ValueError(f"无法解析已生成的 PX4 模型 {sdf}") from exc
    if air is None or air.find("link[@name='base_link']") is None:
        raise ValueError(f"PX4 模型缺少 base_link，不能安装青岚载荷 {sdf}")
    mav = air.find("plugin[@filename='libgazebo_mavlink_interface.so']")
    if mav is None or not mav.findall("control_channels/channel"):
        raise ValueError(f"PX4 模型缺少 Classic MAVLink 控制通道 {sdf}")
    if mav.findtext("mavlink_tcp_port", "4560").strip() != "4560":
        raise ValueError("此入口使用单机 PX4 实例 0，请重新生成默认 TCP 4560 模型")
    links = {link.get("name"): link for link in air.findall("link")}
    originals = {link.get("name"): link for link in model.findall("link")}
    if "base_link" not in originals:
        raise ValueError("青岚载具缺少 base_link")
    mounts = {"base_link": "base_link"}
    for motor in air.findall("plugin[@filename='libgazebo_motor_model.so']"):
        name = motor.findtext("linkName", "").split("::")[-1].strip()
        if name not in links:
            raise ValueError(f"PX4 模型的动力插件引用了未知刚体 {name}")
        idx = int(motor.findtext("motorNumber", "0"))
        mounts[name] = "rotor_" + str(idx) if kind == "quad" else "rotor_puller"
    if kind == "quad":
        if set(mounts.values()) != {"base_link", "rotor_0", "rotor_1", "rotor_2", "rotor_3"}:
            raise ValueError("PX4 iris 模型应具有 0 至 3 号四个电机")
    else:
        # 部分版本通过联合控制插件直接驱动螺旋桨。
        for joint in air.findall("joint"):
            child = joint.findtext("child", "").strip()
            if child not in links or child in mounts:
                continue
            label = _surface(child, joint.get("name", ""))
            if label and label not in mounts.values():
                mounts[child] = label
            elif ("rotor_puller" not in mounts.values()
                  and any(key in child.lower() for key in ("propeller", "rotor_0", "rotor_puller"))):
                mounts[child] = "rotor_puller"
        if "rotor_puller" not in mounts.values():
            raise ValueError("无法识别标准 plane 的螺旋桨。请使用官方 gazebo-classic_plane")

    # 去掉原外壳，不能同时保留两套轮胎、机翼或桨面碰撞。
    for name, link in links.items():
        for item in list(link):
            if item.tag in ("visual", "collision"):
                link.remove(item)
        if name in mounts:
            _mount(link, originals[mounts[name]])

    joints = {j.get("name") for j in air.findall("joint")}
    for joint in model.findall("joint"):
        child = joint.findtext("child")
        if child in mounts.values():
            continue
        src = originals[child]
        # 空速由 Classic 飞控模拟器提供，原来的外观保留为机翼下的固定件。
        new_name = child if child not in links else "qinglan_" + child
        new_link = deepcopy(src)
        new_link.set("name", new_name)
        new_joint = deepcopy(joint)
        new_joint.find("child").text = new_name
        if joint.get("name") in joints:
            new_joint.set("name", "qinglan_" + joint.get("name"))
        if child not in ("LeftWheel", "RightWheel", "CenterWheel", "gimbal_yaw_link", "gimbal_pitch_link"):
            # 未被 Classic 气动模型绑定的装饰件不能作为无控制的活动舵面。
            new_joint.set("type", "fixed")
            axis = new_joint.find("axis")
            if axis is not None:
                new_joint.remove(axis)
        air.extend((new_link, new_joint))

    # 保留调用方放置的姿态与命名，替换 PX4 件中显式限定的本机名称。
    old_name = air.get("name")
    for elem in air.iter():
        if elem.text and old_name and elem.text.strip().startswith(old_name + "::"):
            elem.text = model.get("name") + "::" + elem.text.strip().split("::", 1)[1]
    for part in list(model):
        if part.tag in ("link", "joint", "include", "frame"):
            model.remove(part)
    for part in air:
        if part.tag in ("link", "joint", "include", "frame", "plugin", "model"):
            model.append(part)

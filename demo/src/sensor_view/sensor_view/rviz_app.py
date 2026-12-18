"""按配置文件生成 RViz2 布局并打开。话题和参考坐标系都来自 view.yaml。"""
from __future__ import annotations

import os
from pathlib import Path
import shutil
import tempfile

from sensor_view.params import selection


_COLORS = (
    "22; 190; 227",
    "255; 162; 52",
    "105; 226; 137",
    "186; 140; 255",
    "255; 214; 102",
)


def _quote(text):
    return '"' + str(text).replace("\\", "\\\\").replace('"', '\\"') + '"'


def _short(topic, used):
    parts = [part for part in str(topic).split("/") if part]
    name = "/".join(parts[-2:]) if parts else str(topic)
    if name not in used:
        used.add(name)
        return name
    index = 2
    while f"{name} {index}" in used:
        index += 1
    name = f"{name} {index}"
    used.add(name)
    return name


def _qos(reliability):
    policy = "Reliable" if reliability == "reliable" else "Best Effort"
    return (
        "      Topic:\n"
        "        Depth: 5\n"
        "        Durability Policy: Volatile\n"
        "        Filter size: 10\n"
        "        History Policy: Keep Last\n"
        f"        Reliability Policy: {policy}\n"
    )


def _scan(name, topic, color, reliability):
    return f"""    - Alpha: 1
      Autocompute Intensity Bounds: true
      Autocompute Value Bounds:
        Max Value: 10
        Min Value: -10
        Value: true
      Axis: Z
      Channel Name: intensity
      Class: rviz_default_plugins/LaserScan
      Color: {color}
      Color Transformer: FlatColor
      Decay Time: 0
      Enabled: true
      Invert Rainbow: false
      Max Color: 255; 255; 255
      Max Intensity: 4096
      Min Color: 0; 0; 0
      Min Intensity: 0
      Name: {_quote(name)}
      Position Transformer: XYZ
      Selectable: true
      Size (Pixels): 3
      Size (m): 0.04
      Style: Spheres
{_qos(reliability)}        Value: {_quote(topic)}
      Use Fixed Frame: true
      Use rainbow: true
      Value: true
"""


def _cloud(name, topic, color, reliability):
    return _scan(name, topic, color, reliability).replace(
        "Class: rviz_default_plugins/LaserScan",
        "Class: rviz_default_plugins/PointCloud2",
        1,
    )


def _image(name, topic, reliability):
    return f"""    - Class: rviz_default_plugins/Image
      Enabled: true
      Max Value: 1
      Median window: 5
      Min Value: 0
      Name: {_quote(name)}
      Normalize Range: true
{_qos(reliability)}        Value: {_quote(topic)}
      Value: true
"""


def rviz_text(values, extra_displays="", extra_tools=""):
    """只写入配置里非空的话题。参考坐标系取 fixed_frame，视角不锁在某一车体上。

    extra_displays 是插在传感器图层后面的 RViz Display 文本。
    extra_tools 是插在默认工具后面的 Tool 文本。缩进与现有条目一致。
    """
    cameras, scans, clouds = selection(
        values.get("image_topic", ""),
        values.get("depth_topic", ""),
        values.get("scan_topics", [""]),
        values.get("cloud_topics", [""]),
        values.get("image_topics"),
        values.get("depth_topics"),
    )
    frame = str(values.get("fixed_frame") or "map").strip() or "map"
    reliability = values.get("reliability", "best_effort")
    used = set()
    blocks = ["""    - Alpha: 0.5
      Cell Size: 1
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Line Style:
        Line Width: 0.03
        Value: Lines
      Name: Grid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 40
      Reference Frame: <Fixed Frame>
      Value: true
    - Class: rviz_default_plugins/TF
      Enabled: true
      Frame Timeout: 15
      Frames:
        All Enabled: true
      Marker Scale: 0.3
      Name: TF
      Show Arrows: true
      Show Axes: true
      Show Names: true
      Update Interval: 0
      Value: true
"""]
    index = 0
    for topic in scans:
        blocks.append(_scan(_short(topic, used), topic, _COLORS[index % len(_COLORS)], reliability))
        index += 1
    for topic in clouds:
        blocks.append(_cloud(_short(topic, used), topic, _COLORS[index % len(_COLORS)], reliability))
        index += 1
    for color, depth in cameras:
        if color:
            blocks.append(_image(_short(color, used), color, reliability))
        if depth:
            blocks.append(_image(_short(depth, used), depth, reliability))
    extra = extra_displays or ""
    if extra and not extra.endswith("\n"):
        extra += "\n"
    tools = extra_tools or ""
    if tools and not tools.endswith("\n"):
        tools += "\n"
    return f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
{''.join(blocks)}{extra}  Enabled: true
  Global Options:
    Background Color: 34; 44; 53
    Fixed Frame: {_quote(frame)}
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/FocusCamera
    - Class: rviz_default_plugins/Measure
    - Class: rviz_default_plugins/Select
{tools}  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 12
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.06
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Focal Point:
        X: 0
        Y: 0
        Z: 0
      Focal Shape Fixed Size: false
      Focal Shape Size: 0.05
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: 0.8
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz_default_plugins)
      Yaw: 0.8
    Saved: ~
"""


def write_rviz(values, directory=None, extra_displays="", extra_tools=""):
    folder = Path(directory) if directory else Path(tempfile.mkdtemp(prefix="sensor_view_"))
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "sensors.rviz"
    path.write_text(rviz_text(values, extra_displays, extra_tools), encoding="utf8")
    return path


def rviz_environment(source=None):
    """去掉 OpenCV 自带的 Qt 插件路径，避免 RViz2 加载到不匹配的 xcb 插件。"""
    env = dict(os.environ if source is None else source)
    for key in ("QT_QPA_PLATFORM_PLUGIN_PATH", "QT_PLUGIN_PATH"):
        raw = env.get(key)
        if not raw:
            continue
        kept = [item for item in raw.split(os.pathsep) if item and "cv2" not in item]
        if kept:
            env[key] = os.pathsep.join(kept)
        else:
            env.pop(key, None)
    return env


def main(args=None):
    del args
    from sensor_view.params import load_defaults
    values = load_defaults()
    if shutil.which("rviz2") is None:
        raise SystemExit("未找到 rviz2。请先安装 ROS 2 的 rviz2，并 source 对应环境。")
    path = write_rviz(values)
    use_sim = "true" if values.get("use_sim_time", True) else "false"
    os.execvpe(
        "rviz2",
        ["rviz2", "-d", str(path), "--ros-args", "-p", f"use_sim_time:={use_sim}"],
        rviz_environment(),
    )

"""生成只显示局部占据栅格的 RViz2 布局。"""
from __future__ import annotations

import os
from pathlib import Path
import tempfile


def _quote(text):
    return '"' + str(text).replace("\\", "\\\\").replace('"', '\\"') + '"'


def map_display(topic):
    """一块可插进其它 RViz 布局的占据栅格图层。

    节点只发布整张栅格。增量话题必须是合法名字，留空时 RViz 会报订阅错误。
    """
    updates = topic.rstrip("/") + "_updates"
    return f"""    - Alpha: 0.8
      Binary representation: false
      Binary threshold: 100
      Class: rviz_default_plugins/Map
      Color Scheme: costmap
      Draw Behind: false
      Enabled: true
      Name: LocalMap
      Topic:
        Depth: 1
        Durability Policy: Transient Local
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {_quote(topic)}
      Update Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {_quote(updates)}
      Use Timestamp: false
      Value: true
"""


def rviz_text(values):
    frame = str(values.get("map_frame") or "map").strip() or "map"
    topic = str(values.get("map_topic") or "/local_map").strip() or "/local_map"
    span = max(float(values.get("width_m") or 20.0), float(values.get("height_m") or 20.0))
    return f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.5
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
      Show Names: false
      Update Interval: 0
      Value: true
{map_display(topic)}  Enabled: true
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
  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: {span:.1f}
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
      Pitch: 1.2
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz_default_plugins)
      Yaw: 0
    Saved: ~
"""


def write_rviz(values, directory=None):
    folder = Path(directory) if directory else Path(tempfile.mkdtemp(prefix="local_map_"))
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "local_map.rviz"
    path.write_text(rviz_text(values), encoding="utf8")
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

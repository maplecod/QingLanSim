"""规划路径和二维目标工具的 RViz 片段。"""
from __future__ import annotations


def _quote(text):
    return '"' + str(text).replace("\\", "\\\\").replace('"', '\\"') + '"'


def path_display(topic, name="Plan", color="25; 255; 0", pose_style="None"):
    return f"""    - Alpha: 1
      Buffer Length: 1
      Class: rviz_default_plugins/Path
      Color: {color}
      Enabled: true
      Head Diameter: 0.2
      Head Length: 0.15
      Length: 0.3
      Line Style: Lines
      Line Width: 0.05
      Name: {name}
      Offset:
        X: 0
        Y: 0
        Z: 0.05
      Pose Color: 255; 85; 255
      Pose Style: {pose_style}
      Radius: 0.03
      Shaft Diameter: 0.05
      Shaft Length: 0.1
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {_quote(topic)}
      Value: true
"""


def goal_tool(topic):
    return f"""    - Class: rviz_default_plugins/SetGoal
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {_quote(topic)}
"""

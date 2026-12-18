from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _start(context):
    from pathlib import Path
    import yaml
    from local_map.rviz import map_display
    from planner.rviz import goal_tool, path_display
    from sensor_view.params import load_defaults
    from sensor_view.rviz_app import rviz_environment, write_rviz

    view = load_defaults()
    view_config = LaunchConfiguration("view_config").perform(context)
    if view_config and Path(view_config).is_file():
        loaded = yaml.safe_load(Path(view_config).read_text(encoding="utf8"))
        view.update(loaded["sensor_view"]["ros__parameters"])
    map_config = LaunchConfiguration("map_config").perform(context)
    map_values = yaml.safe_load(Path(map_config).read_text(encoding="utf8"))["local_map"]["ros__parameters"]
    topic = str(map_values.get("map_topic") or "/local_map").strip() or "/local_map"
    plan_config = LaunchConfiguration("plan_config").perform(context)
    plan_values = yaml.safe_load(Path(plan_config).read_text(encoding="utf8"))["planner"]["ros__parameters"]
    plan_topic = str(plan_values.get("plan_topic") or "/plan").strip() or "/plan"
    trajectory_topic = str(plan_values.get("trajectory_topic") or "/local_trajectory").strip() or "/local_trajectory"
    goal_topic = str(plan_values.get("goal_topic") or "/goal_pose").strip() or "/goal_pose"
    path = write_rviz(
        view,
        extra_displays=(
            map_display(topic)
            + path_display(plan_topic)
            + path_display(trajectory_topic, "Local", "255; 170; 0", "Arrows")
        ),
        extra_tools=goal_tool(goal_topic),
    )
    use_sim = "true" if map_values.get("use_sim_time", True) else "false"
    return [
        Node(
            package="local_map",
            executable="local_map",
            name="local_map",
            parameters=[map_config],
            output="screen",
        ),
        Node(
            package="planner",
            executable="planner",
            name="planner",
            parameters=[plan_config],
            output="screen",
        ),
        ExecuteProcess(
            cmd=["rviz2", "-d", str(path), "--ros-args", "-p", f"use_sim_time:={use_sim}"],
            env=rviz_environment(),
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "view_config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("sensor_view"), "config", "view.yaml"]),
            description="传感器话题。留空的接口不会出现在 RViz2 里。",
        ),
        DeclareLaunchArgument(
            "map_config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("local_map"), "config", "local_map.yaml"]),
            description="局部地图参数。激光话题、窗口大小和膨胀半径都在这个文件里。",
        ),
        DeclareLaunchArgument(
            "plan_config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("planner"), "config", "planner.yaml"]),
            description="目标话题、速度和到达容差。",
        ),
        OpaqueFunction(function=_start),
    ])

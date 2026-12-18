from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _start(context):
    from pathlib import Path
    import yaml
    from local_map.rviz import rviz_environment, write_rviz

    config = LaunchConfiguration("config").perform(context)
    loaded = yaml.safe_load(Path(config).read_text(encoding="utf8"))
    values = loaded["local_map"]["ros__parameters"]
    path = write_rviz(values)
    use_sim = "true" if values.get("use_sim_time", True) else "false"
    return [
        Node(
            package="local_map",
            executable="local_map",
            name="local_map",
            parameters=[config],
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
            "config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("local_map"), "config", "local_map.yaml"]),
            description="局部地图参数。激光话题、窗口大小和膨胀半径都在这个文件里。",
        ),
        OpaqueFunction(function=_start),
    ])

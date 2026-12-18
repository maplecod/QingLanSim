from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _start(context):
    from pathlib import Path
    import yaml
    from sensor_view.params import load_defaults
    from sensor_view.rviz_app import rviz_environment, write_rviz

    values = load_defaults()
    config = LaunchConfiguration("config").perform(context)
    if config and Path(config).is_file():
        loaded = yaml.safe_load(Path(config).read_text(encoding="utf8"))
        values.update(loaded["sensor_view"]["ros__parameters"])
    path = write_rviz(values)
    use_sim = "true" if values.get("use_sim_time", True) else "false"
    return [ExecuteProcess(
        cmd=["rviz2", "-d", str(path), "--ros-args", "-p", f"use_sim_time:={use_sim}"],
        env=rviz_environment(),
        output="screen",
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("sensor_view"), "config", "view.yaml"]),
            description="传感器话题配置。留空的接口不会出现在 RViz2 里。",
        ),
        OpaqueFunction(function=_start),
    ])

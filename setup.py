"""安装差速车 ROS 2 包及其依赖的共享静态地图。"""
from pathlib import Path
from setuptools import setup


pkg = "qinglan_rover"
share = "share/" + pkg
root = Path(__file__).resolve().parent

# setuptools 需要相对于包根目录的路径，保持 SDF 中 meshes/ 的相对层级。
worlds = sorted(f"worlds/{p.name}" for p in (root / "worlds").glob("*.sdf")
                if not p.stem.startswith("demo_"))
meshes = sorted(f"worlds/meshes/{p.name}" for p in (root / "worlds/meshes").glob("*")
                if p.suffix.lower() in {".stl", ".dae"})
data = [
    # 源码中的 ROS 文件统一放在 ros2/，安装时保留 ament 索引和 launch 的约定路径。
    ("share/ament_index/resource_index/packages", ["ros2/resource/" + pkg]),
    (share, ["package.xml"]),
    (share + "/launch", ["ros2/launch/sim.launch.py"]),
    (share + "/ros2/example", ["ros2/example/" + name for name in
                                ("sim.sdf", "bridge.yaml", "devices.json", "sensors.rviz")]),
    (share + "/docs", ["docs/ROVER.md"]),
    (share + "/docs/images", ["docs/images/Rover_View.jpg"]),
    (share + "/docs/previews", ["docs/previews/Rover_3D.html"]),
    (share + "/maps", ["maps/zones.json"]),
    (share + "/config", ["config/rover.toml", "config/multi.toml", "config/rover32.toml",
                         "config/dual16.toml", "config/spawn.toml"]),
    (share + "/models/" + pkg, ["models/" + pkg + "/model.sdf", "models/" + pkg + "/model.config"]),
    (share + "/terrain", ["terrain/sites.json"]),
    (share + "/worlds", worlds),
    (share + "/worlds/meshes", meshes),
]

setup(
    name=pkg,version='1.0.0',packages=[pkg, "qinglan_frames", "qinglan_io"],data_files=data,
    install_requires=['setuptools','numpy'],python_requires='>=3.11',zip_safe=False,
    maintainer='Qinglan Rover',maintainer_email='maintainer@example.invalid',
    description='Sensor configurable Gazebo rover',license='LicenseRef-UserProject',
    entry_points={'console_scripts':[
        'run_rover = qinglan_rover.app:main',
        'watch_rover = qinglan_rover.monitor:main',
        'subscribe = qinglan_rover.subscribe:main']})

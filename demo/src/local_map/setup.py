from setuptools import setup

package = "local_map"

setup(
    name=package,
    version="1.0.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/launch", [
            "launch/local_map.launch.py",
            "launch/demo.launch.py",
        ]),
        ("share/" + package + "/config", ["config/local_map.yaml"]),
    ],
    install_requires=["setuptools", "numpy"],
    python_requires=">=3.8",
    zip_safe=False,
    maintainer="local_map",
    maintainer_email="maintainer@example.invalid",
    description="Rolling local occupancy grid from lidar scans, shown in RViz2.",
    license="LicenseRef-UserProject",
    entry_points={"console_scripts": ["local_map = local_map.node:main"]},
)

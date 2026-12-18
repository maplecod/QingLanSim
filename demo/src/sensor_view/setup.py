from setuptools import setup

package = "sensor_view"

setup(
    name=package,
    version="1.0.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/launch", ["launch/view.launch.py"]),
        ("share/" + package + "/config", ["config/view.yaml"]),
    ],
    install_requires=["setuptools", "numpy"],
    python_requires=">=3.8",
    zip_safe=False,
    maintainer="sensor_view",
    maintainer_email="maintainer@example.invalid",
    description="Display standard ROS 2 camera, lidar and point-cloud topics.",
    license="LicenseRef-UserProject",
    entry_points={"console_scripts": ["sensor_view = sensor_view.rviz_app:main"]},
)

from setuptools import setup

package = "planner"

setup(
    name=package,
    version="1.0.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/config", ["config/planner.yaml"]),
    ],
    install_requires=["setuptools", "numpy"],
    python_requires=">=3.8",
    zip_safe=False,
    maintainer="planner",
    maintainer_email="maintainer@example.invalid",
    description="Local-grid planner that drives a vehicle to a map-frame goal.",
    license="LicenseRef-UserProject",
    entry_points={"console_scripts": ["planner = planner.node:main"]},
)

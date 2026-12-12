from setuptools import find_packages, setup

package_name = "greenhouse_behavior"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/" + package_name + "/launch",
            [
                "launch/battery.launch.py",
                "launch/apple_detector.launch.py",
                "launch/crate_weight.launch.py",
                "launch/harvest.launch.py",
            ],
        ),
        ("share/" + package_name + "/config", ["config/harvest_lanes.yaml"]),
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Mobile Robotics Final Group",
    maintainer_email="TODO@example.com",
    description="Robot nodes: WASD teleop (later: mission state machine, virtual battery, harvest).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "apple_detector = greenhouse_behavior.apple_detector_node:main",
            "battery = greenhouse_behavior.battery_node:main",
            "crate_weight = greenhouse_behavior.crate_weight_node:main",
            "harvest = greenhouse_behavior.harvest_node:main",
            "sensor_covariance = greenhouse_behavior.sensor_covariance_node:main",
            "wasd_teleop = greenhouse_behavior.wasd_teleop_node:main",
        ],
    },
)

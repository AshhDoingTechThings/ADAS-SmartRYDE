from setuptools import find_packages, setup

package_name = "adas_perception_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="ADAS Campus Cruise team",
    maintainer_email="adas-campus-cruise@example.invalid",
    description="YOLO perception bridge (reuses the historic campus YOLOv8n checkpoint) and ultrasonic Range conversion for the simulation.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "yolo_detector = adas_perception_bridge.yolo_detector_node:main",
        "ultrasonic_range_converter = adas_perception_bridge.ultrasonic_range_converter_node:main",
        "obstacle_tracker = adas_perception_bridge.obstacle_tracker_node:main",
    ]},
)

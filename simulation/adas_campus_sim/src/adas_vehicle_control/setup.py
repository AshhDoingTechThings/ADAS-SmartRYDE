from setuptools import find_packages, setup

package_name = "adas_vehicle_control"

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
    description="Ackermann command adapter, simulated steering/throttle/brake interface, wheel odometry and teleop (simulation only, no hardware output).",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "command_adapter = adas_vehicle_control.command_adapter_node:main",
        "vehicle_interface_sim = adas_vehicle_control.vehicle_interface_sim_node:main",
        "wheel_odometry = adas_vehicle_control.wheel_odometry_node:main",
        "keyboard_teleop = adas_vehicle_control.keyboard_teleop_node:main",
    ]},
)

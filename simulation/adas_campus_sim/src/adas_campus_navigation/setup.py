from setuptools import find_packages, setup

package_name = "adas_campus_navigation"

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
    description="Campus geometry tools, RViz campus markers, sensor fault injector and scenario runner for the PROVISIONAL campus simulation.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "scenario_runner = adas_campus_navigation.scenario_runner_node:main",
        "sensor_fault_injector = adas_campus_navigation.sensor_fault_injector_node:main",
        "campus_marker_publisher = adas_campus_navigation.campus_marker_publisher_node:main",
        "route_manager = adas_campus_navigation.route_manager_node:main",
    ]},
)

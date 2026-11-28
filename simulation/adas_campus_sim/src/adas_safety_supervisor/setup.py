from setuptools import find_packages, setup

package_name = "adas_safety_supervisor"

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
    description="Simulation-only safety supervisor state machine (NOT a certified safety system).",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "safety_supervisor = adas_safety_supervisor.supervisor_node:main",
    ]},
)

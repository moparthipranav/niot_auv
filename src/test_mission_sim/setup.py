from glob import glob
import os

from setuptools import find_packages, setup


package_name = "test_mission_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools", "PyYAML", "matplotlib"],
    zip_safe=True,
    maintainer="pranav",
    maintainer_email="venkatasaipranav.m24@iiits.in",
    description="Kinematic simulator and checker for the standalone AUV test mission",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "sim_vehicle_node = test_mission_sim.sim_vehicle_node:main",
            "gazebo_command_adapter = test_mission_sim.gazebo_command_adapter:main",
            "mission_checker = test_mission_sim.mission_checker:main",
            "run_sim_test = test_mission_sim.run_sim_test:main",
        ],
    },
)

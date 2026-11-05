from glob import glob
import os

from setuptools import find_packages, setup


package_name = "test_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pranav",
    maintainer_email="venkatasaipranav.m24@iiits.in",
    description="Standalone open-loop time-based AUV test mission",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_sequencer_node = test_mission.mission_sequencer_node:main",
            "thruster_cmd_monitor = test_mission.thruster_cmd_monitor:main",
        ],
    },
)

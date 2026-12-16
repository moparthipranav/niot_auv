from setuptools import find_packages, setup

package_name = "auv_mission_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["web/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=False,
    maintainer="faculty",
    maintainer_email="faculty@todo.todo",
    description="Browser UI to configure, launch, watch and review AUV missions.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "mission_control = auv_mission_control.server:main",
        ],
    },
)

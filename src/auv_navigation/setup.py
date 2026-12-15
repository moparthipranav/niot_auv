from setuptools import setup

package_name = "auv_navigation"

setup(
    name=package_name,
    version="0.1.0",
    py_modules=["auv_sensors", "odometry_fusion", "jetson_pi_bridge", "serial_json"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="faculty",
    maintainer_email="faculty@todo.todo",
    description="UART bridges and underwater odometry fusion for NIOT AUV.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "auv_sensors = auv_sensors:main",
            "odometry_fusion = odometry_fusion:main",
            "jetson_pi_bridge = jetson_pi_bridge:main",
        ],
    },
)

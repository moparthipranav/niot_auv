from setuptools import setup


setup(
    name="auv_control",
    version="0.1.0",
    py_modules=["control_server"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/auv_control"]),
        ("share/auv_control", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "control_server = control_server:main",
        ],
    },
)

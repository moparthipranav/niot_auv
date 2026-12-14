from setuptools import setup

setup(
    name="auv_actuation",
    version="0.1.0",
    py_modules=["payload_action_server"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/auv_actuation"]),
        ("share/auv_actuation", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [
        "payload_action_server = payload_action_server:main",
    ]},
)

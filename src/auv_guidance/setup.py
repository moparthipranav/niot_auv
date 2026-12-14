from setuptools import setup

setup(
    name="auv_guidance",
    version="0.1.0",
    py_modules=["guidance_servo_server", "terminal_guidance"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/auv_guidance"]),
        ("share/auv_guidance", ["package.xml"]),
        ("share/auv_guidance/config", ["config/guidance_params.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [
        "guidance_servo_server = guidance_servo_server:main",
    ]},
)

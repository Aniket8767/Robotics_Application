from glob import glob

from setuptools import find_packages, setup

PACKAGE = "robotics_app"

setup(
    name=PACKAGE,
    version="1.0.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/config", glob("config/*")),
        (f"share/{PACKAGE}/iodd", glob("iodd/*.xml")),
        (f"share/{PACKAGE}/web", glob("web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="UR5e pick-and-place with simulated vision and an IODD/MQTT gripper bridge",
    license="MIT",
    entry_points={
        "console_scripts": [
            f"vision_publisher_node = {PACKAGE}.vision_publisher_node:main",
            f"gripper_iodd_node = {PACKAGE}.gripper_iodd_node:main",
            f"pick_place_node = {PACKAGE}.pick_place_node:main",
        ],
    },
)

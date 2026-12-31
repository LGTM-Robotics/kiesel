from glob import glob
from setuptools import setup

package_name = "kiesel_base"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + ["config/bt.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/web", glob("web/*")),
        ("lib/" + package_name, glob("scripts/*.sh")),          # ros2 run kiesel_base record.sh
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Kiesel base: drive commands to the microcontroller over a UART text protocol, Xbox controller teleop",
    license="Apache-2.0",
    entry_points={"console_scripts": ["base_node = kiesel_base.base_node:main", "teleop_node = kiesel_base.teleop_node:main", "keyboard_node = kiesel_base.keyboard_node:main", "scan_node = kiesel_base.scan_node:main",
                                      "video_node = kiesel_base.video_node:main", "depth_png_node = kiesel_base.depth_png_node:main",
                                      "nav_guard = kiesel_base.nav_guard:main", "remote_node = kiesel_base.remote_node:main", "locate_node = kiesel_base.locate_node:main", "web_node = kiesel_base.web_node:main", "web_video_node = kiesel_base.web_video_node:main", "save_map = kiesel_base.save_map:main"]},
)

# Builds a map with slam_toolbox while driving. Needs bringup.launch.py running (scan_node, base_node); bringup starts it too with slam:=true.
#   ros2 launch kiesel_base slam.launch.py
# Started on its own like this, it has to be restarted after every restart of bringup: /odom begins at 0 again then, and SLAM would
# go on drawing in the wrong place. With slam:=true both restart together.
# If slam_toolbox dies it is not restarted: it would come back with an empty map without anyone noticing.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("kiesel_base"), "config", "slam.yaml")
    return LaunchDescription([
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", parameters=[config, {"mode": "mapping"}]),
    ])

# RViz with the lidar scan and the robot frames, from any PC in the same network.
#   ros2 launch kiesel_base view.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rviz_cfg = os.path.join(get_package_share_directory("kiesel_base"), "rviz", "kiesel.rviz")
    return LaunchDescription([
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg]),
    ])

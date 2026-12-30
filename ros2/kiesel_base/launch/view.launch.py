# RViz with the lidar scan, the map and the robot frames, from any PC in the same network.
#   ros2 launch kiesel_base view.launch.py [frame:=map]     frame:=map: the map stands still and the robot moves (needs SLAM).
# "2D Pose Estimate" works only with frame:=map.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_cfg = os.path.join(get_package_share_directory("kiesel_base"), "rviz", "kiesel.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("frame", default_value="base_link", description="base_link or map"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg, "-f", LaunchConfiguration("frame")]),
    ])

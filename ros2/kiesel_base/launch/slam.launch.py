# A map for the robot: builds a new one with slam_toolbox, or finds the robot in a saved one (locate_node, no start pose needed).
# Needs bringup.launch.py running (scan_node, base_node); bringup starts it too with slam:=true.
#   ros2 launch kiesel_base slam.launch.py                      new map
#   ros2 launch kiesel_base slam.launch.py map:=$HOME/maps/flat  saved map (flat.yaml + flat.pgm)
# Save the new map:
#   ros2 run kiesel_base save_map ~/maps/flat
# Started on its own like this, it has to be restarted after every restart of bringup: /odom begins at 0 again then, and SLAM would
# go on drawing in the wrong place. With slam:=true both restart together.
# If slam_toolbox dies it is not restarted: it would come back with an empty map without anyone noticing.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("kiesel_base"), "config", "slam.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value="", description="saved map without the file extension; empty = build a new one"),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", parameters=[config, {"mode": "mapping"}],
             condition=LaunchConfigurationEquals("map", "")),
        Node(package="kiesel_base", executable="locate_node", name="locate_node", parameters=[{"map": LaunchConfiguration("map")}],
             condition=LaunchConfigurationNotEquals("map", ""), respawn=True, respawn_delay=3.0),   # just searches again
    ])

# Xbox controller (USB) -> /cmd_vel: joy + teleop_twist_joy. Runs on the robot (via bringup) or on any PC in the same network.
#   ros2 launch kiesel_base teleop.launch.py
# Hold LB and steer with the left stick, add RB for full speed.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("kiesel_base"), "config")
    return LaunchDescription([
        Node(package="joy", executable="joy_node", name="joy_node",
             parameters=[{"deadzone": 0.3, "autorepeat_rate": 20.0}]),   # same as teleop_twist_joy's own launch file
        Node(package="teleop_twist_joy", executable="teleop_node", name="teleop_twist_joy_node",
             parameters=[os.path.join(cfg, "teleop_xbox.yaml")]),
    ])

# Xbox controller (USB) -> /cmd_vel_checked: joy + teleop_node. Runs on the robot (via bringup) or on any PC in the same network.
#   ros2 launch kiesel_base teleop.launch.py
# Hold LB and steer with the left stick, add RB for full speed.
# The controller data stay on the computer the controller is plugged into: the topic is called /joy_<name of the computer>.
import os, re, socket
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("kiesel_base"), "config")
    joy = [("joy", "joy_" + re.sub(r"\W", "_", socket.gethostname()))]
    return LaunchDescription([
        Node(package="joy", executable="joy_node", name="joy_node", remappings=joy,
             parameters=[{"deadzone": 0.3, "autorepeat_rate": 20.0}]),
        Node(package="kiesel_base", executable="teleop_node", name="teleop_node", remappings=joy,
             parameters=[os.path.join(cfg, "teleop_xbox.yaml")]),
    ])

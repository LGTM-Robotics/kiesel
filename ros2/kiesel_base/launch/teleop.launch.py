# Drive Kiesel with an Xbox controller (USB): base node + joy + teleop_twist_joy.
#   ros2 launch kiesel_base teleop.launch.py [port:=/dev/ttyTHS1]
# Hold LB and steer with the left stick, add RB for full speed.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("kiesel_base"), "config")
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyTHS1", description="UART to the microcontroller"),
        Node(package="kiesel_base", executable="base_node", name="kiesel_base",
             parameters=[os.path.join(cfg, "base.yaml"), {"port": LaunchConfiguration("port")}]),
        Node(package="joy", executable="joy_node", name="joy_node",
             parameters=[{"deadzone": 0.3, "autorepeat_rate": 20.0}]),   # same as teleop_twist_joy's own launch file
        Node(package="teleop_twist_joy", executable="teleop_node", name="teleop_twist_joy_node",
             parameters=[os.path.join(cfg, "teleop_xbox.yaml")]),
    ])

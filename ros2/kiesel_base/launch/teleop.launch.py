# Xbox controller (USB) -> drive commands: joy + teleop_node.
#   on the robot (via bringup)            ros2 launch kiesel_base teleop.launch.py
#   on any PC in the same network         ros2 launch kiesel_base teleop.launch.py robot:=<name or address of the robot>
#     (needs remote:=true in bringup on the robot; ROS stays on the PC then)
# Hold LB and steer with the left stick, add RB for full speed.
# The controller data stay on the computer the controller is plugged into: the topic is called /joy_<name of the computer>.
import os, re, socket
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("kiesel_base"), "config")
    joy = [("joy", "joy_" + re.sub(r"\W", "_", socket.gethostname()))]
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="", description="address of the robot; empty = this is the robot"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1", condition=LaunchConfigurationNotEquals("robot", "")),
        Node(package="joy", executable="joy_node", name="joy_node", remappings=joy,
             parameters=[{"deadzone": 0.3, "autorepeat_rate": 20.0}]),
        Node(package="kiesel_base", executable="teleop_node", name="teleop_node", remappings=joy,
             parameters=[os.path.join(cfg, "teleop_xbox.yaml"), {"robot": LaunchConfiguration("robot")}]),
    ])

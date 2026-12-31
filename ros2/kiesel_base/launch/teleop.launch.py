# Xbox controller (USB) and keyboard -> drive commands: joy, keyboard_node and teleop_node.
#   on the robot (via bringup)            ros2 launch kiesel_base teleop.launch.py
#   on any PC in the same network         ros2 launch kiesel_base teleop.launch.py robot:=<name or address of the robot>
#     (needs remote:=true in bringup on the robot; ROS stays on the PC then)
# Hold LB and steer with the left stick, add RB for full speed.
# keyboard:=true opens a small window for driving with the keyboard, with or without a controller. Closing it ends everything here.
# The controller data stay on the computer the controller is plugged into: the topics are called /joy_<name of the computer>
# and /keys_<name of the computer>.
import os, re, socket
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("kiesel_base"), "config")
    here = re.sub(r"\W", "_", socket.gethostname())
    joy, *keys = [(name, name + "_" + here) for name in ("joy", "keys", "keys_ignored")]
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="", description="address of the robot; empty = this is the robot"),
        DeclareLaunchArgument("keyboard", default_value="false", description="window for driving with the keyboard"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1", condition=LaunchConfigurationNotEquals("robot", "")),
        Node(package="joy", executable="joy_node", name="joy_node", remappings=[joy],
             parameters=[{"deadzone": 0.3, "autorepeat_rate": 20.0}]),
        Node(package="kiesel_base", executable="teleop_node", name="teleop_node", remappings=[joy, *keys],
             parameters=[os.path.join(cfg, "teleop_xbox.yaml"), {"robot": LaunchConfiguration("robot")}]),
        Node(package="kiesel_base", executable="keyboard_node", name="keyboard_node", remappings=keys, on_exit=Shutdown(),
             condition=IfCondition(LaunchConfiguration("keyboard"))),
    ])

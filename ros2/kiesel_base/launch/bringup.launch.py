# Everything that runs on the robot: base node, Xbox controller, lidar. Started at boot by systemd (ros2/systemd/kiesel.service).
#   ros2 launch kiesel_base bringup.launch.py [port:=/dev/ttyTHS1] [teleop:=false] [lidar:=false]
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("kiesel_base")
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyTHS1", description="UART to the microcontroller"),
        DeclareLaunchArgument("teleop", default_value="true", description="Xbox controller plugged into the robot"),
        DeclareLaunchArgument("lidar", default_value="true", description="LDROBOT D500 on /dev/ttyUSB0"),
        Node(package="kiesel_base", executable="base_node", name="kiesel_base",
             parameters=[os.path.join(share, "config", "base.yaml"), {"port": LaunchConfiguration("port")}],
             respawn=True, respawn_delay=3.0),   # e.g. UART not ready yet at boot
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "teleop.launch.py")),
                                 condition=IfCondition(LaunchConfiguration("teleop"))),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="lidar",
             parameters=[os.path.join(share, "config", "lidar.yaml")], condition=IfCondition(LaunchConfiguration("lidar")),
             respawn=True, respawn_delay=3.0),
        # Lidar pose until the URDF exists (from the CAD: 12 mm in front of the axle, laser plane 122 mm above the floor,
        # base_link = axle center 33.5 mm above the floor). Yaw still to be checked in RViz.
        Node(package="tf2_ros", executable="static_transform_publisher", name="laser_tf",
             arguments=["--x", "0.012", "--z", "0.0885", "--frame-id", "base_link", "--child-frame-id", "laser"]),
    ])

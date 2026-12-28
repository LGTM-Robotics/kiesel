# robot_state_publisher with the Kiesel URDF: publishes /robot_description and the fixed frames.
#   ros2 launch kiesel_description description.launch.py [wheel_separation:=0.188] [wheel_radius:=0.0335] [laser_z:=0.122] [laser_yaw:=0] [camera:=mipi] [imu_roll:=0]
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory("kiesel_description"), "urdf", "kiesel.urdf.xacro")
    urdf = Command(["xacro ", xacro_file,
                    " wheel_separation:=", LaunchConfiguration("wheel_separation"),
                    " wheel_radius:=", LaunchConfiguration("wheel_radius"),
                    " laser_z:=", LaunchConfiguration("laser_z"),
                    " laser_yaw:=", LaunchConfiguration("laser_yaw"),
                    " camera:=", LaunchConfiguration("camera"),
                    " imu_roll:=", LaunchConfiguration("imu_roll")])
    return LaunchDescription([
        DeclareLaunchArgument("wheel_separation", default_value="0.188", description="m, wheel center to wheel center"),
        DeclareLaunchArgument("wheel_radius", default_value="0.0335", description="m"),
        DeclareLaunchArgument("laser_z", default_value="0.122", description="m, laser plane above the floor"),
        DeclareLaunchArgument("laser_yaw", default_value="0", description="rad, mounting of the lidar (0 = zero direction forward)"),
        DeclareLaunchArgument("camera", default_value="mipi", description="mipi or zed2i"),
        DeclareLaunchArgument("imu_roll", default_value="0", description="rad, mounting of the IMU (0 = chip side up)"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}]),
    ])

# Everything that runs on the robot: robot model, base node, Xbox controller, lidar, ZED 2i (camera:=zed2i). Started at boot by systemd (ros2/systemd/kiesel.service).
#   ros2 launch kiesel_base bringup.launch.py [port:=/dev/ttyTHS1] [teleop:=false] [lidar:=false] [wheel_separation:=0.188]
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory("kiesel_base")
    description = get_package_share_directory("kiesel_description")
    geometry = {"wheel_separation": LaunchConfiguration("wheel_separation"),
                "wheel_radius": LaunchConfiguration("wheel_radius")}
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyTHS1", description="UART to the microcontroller"),
        DeclareLaunchArgument("teleop", default_value="true", description="Xbox controller plugged into the robot"),
        DeclareLaunchArgument("lidar", default_value="true", description="LDROBOT D500 on /dev/ttyUSB0"),
        DeclareLaunchArgument("wheel_separation", default_value="0.188", description="m, wheel center to wheel center"),
        DeclareLaunchArgument("wheel_radius", default_value="0.0335", description="m"),
        DeclareLaunchArgument("laser_z", default_value="0.122", description="m, laser plane above the floor"),
        DeclareLaunchArgument("laser_yaw", default_value="0", description="rad, mounting of the lidar (0 = zero direction forward)"),
        DeclareLaunchArgument("slam", default_value="false", description="build a map while driving, or use a saved one (map:=)"),
        DeclareLaunchArgument("map", default_value="", description="saved map, see slam.launch.py; empty = new map"),
        DeclareLaunchArgument("remote", default_value="false", description="controller on a PC (UDP 8770), everybody in the network can drive"),
        DeclareLaunchArgument("foxglove", default_value="false", description="Foxglove bridge on port 8765, everybody in the network can watch"),
        DeclareLaunchArgument("camera", default_value="mipi", description="mipi or zed2i (robot model)"),
        DeclareLaunchArgument("imu_roll", default_value="0", description="rad, mounting of the IMU (0 = chip side up)"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(description, "launch", "description.launch.py")),
                                 launch_arguments=[*geometry.items(), *{a: LaunchConfiguration(a) for a in ("laser_z", "laser_yaw", "camera", "imu_roll")}.items()]),
        Node(package="kiesel_base", executable="base_node", name="kiesel_base",
             parameters=[os.path.join(share, "config", "base.yaml"), {"port": LaunchConfiguration("port")},
                         {k: ParameterValue(v, value_type=float) for k, v in geometry.items()}],
             respawn=True, respawn_delay=3.0),   # e.g. UART not ready yet at boot
        Node(package="kiesel_base", executable="remote_node", name="remote_node", respawn=True, respawn_delay=3.0,   # controller on a PC
             condition=IfCondition(LaunchConfiguration("remote"))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "teleop.launch.py")),
                                 condition=IfCondition(LaunchConfiguration("teleop"))),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="lidar",
             parameters=[os.path.join(share, "config", "lidar.yaml")], condition=IfCondition(LaunchConfiguration("lidar")),
             respawn=True, respawn_delay=3.0),
        Node(package="kiesel_base", executable="scan_node", name="scan_node", condition=IfCondition(LaunchConfiguration("lidar")),
             respawn=True, respawn_delay=3.0),   # /scan -> /scan_deskewed for SLAM
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "slam.launch.py")),
                                 launch_arguments={"map": LaunchConfiguration("map")}.items(), condition=IfCondition(LaunchConfiguration("slam"))),
        # For Foxglove on any computer: open connection ws://<robot>:8765 and import config/kiesel.json. Off by default: there
        # is no password, everybody in the network sees the camera. Without clientPublish at least nobody can drive the robot from there. (client_topic_whitelist is not enough,
        # version 3.6.3 of the bridge ignores it.)
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge", respawn=True, respawn_delay=3.0,
             parameters=[{"port": 8765, "capabilities": ["connectionGraph", "assets"], "remote_access": False}],
             condition=IfCondition(LaunchConfiguration("foxglove"))),
        # ZED topics under /camera/zed/..., its own frames below zed_camera_link; no odom TF until we decide on the odometry source
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
                                     [FindPackageShare("zed_wrapper"), "launch", "zed_camera.launch.py"])),
                                 launch_arguments={"camera_model": "zed2i", "namespace": "camera", "publish_tf": "false", "publish_map_tf": "false",
                                                   "ros_params_override_path": os.path.join(share, "config", "zed.yaml")}.items(),
                                 condition=LaunchConfigurationEquals("camera", "zed2i")),
        # Compressed images for recordings (scripts/record.sh) and for watching over Wi-Fi; they do nothing while nobody listens
        *[Node(package="kiesel_base", executable="video_node", name="video_" + side, namespace="camera", respawn=True, respawn_delay=3.0,
               remappings=[("image", "zed/%s/color/rect/image" % side), ("video", side + "/video")],
               condition=LaunchConfigurationEquals("camera", "zed2i")) for side in ("left", "right")],
        Node(package="kiesel_base", executable="depth_png_node", name="depth_png", namespace="camera", respawn=True, respawn_delay=3.0,
             remappings=[("image", "zed/depth/depth_registered")], condition=LaunchConfigurationEquals("camera", "zed2i")),
    ])

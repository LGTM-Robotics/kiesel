# Automatic driving with Nav2: takes a goal on /goal_pose (Foxglove: "Publish 2D pose goal"). Needs a saved map with locate_node.
# Bringup starts it with nav:=true (together with slam:=true map:=...), because base_node must accept the commands then.
# If one of the Nav2 programs dies, it is started again, and lifecycle_manager or nav_guard bring all of them up again. The goal is kept,
# but the robot waits for "go".
# Commands: controller_server/behavior_server -> velocity_smoother -> collision_monitor -> nav_guard -> base_node.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("kiesel_base"), "config")
    nav = [("cmd_vel", "cmd_vel_nav")]
    server = lambda package, name, extra={}, **more: Node(package=package, executable=name, name=name, respawn=True, respawn_delay=2.0,
                                                          parameters=[os.path.join(config, "nav2.yaml"), extra], **more)
    return LaunchDescription([
        server("nav2_controller", "controller_server", remappings=nav),
        server("nav2_planner", "planner_server"),
        server("nav2_behaviors", "behavior_server", remappings=nav),
        server("nav2_bt_navigator", "bt_navigator", remappings=[("goal_pose", "nav/goal_pose")],     # nav_guard checks a goal first
               extra={"default_nav_to_pose_bt_xml": os.path.join(config, "bt.xml")}),
        server("nav2_velocity_smoother", "velocity_smoother", remappings=nav),
        server("nav2_collision_monitor", "collision_monitor"),
        server("nav2_lifecycle_manager", "lifecycle_manager"),    # nav_guard tells it when to bring Nav2 up
        Node(package="kiesel_base", executable="nav_guard", name="nav_guard", respawn=True, respawn_delay=1.0),
    ])

#!/usr/bin/env python3
# Xbox controller -> /cmd_vel_checked. Runs where the controller is plugged in: on a PC or on the robot.
# Every command carries the newest /base/beat of the robot back to it. base_node sees by its own clock how old the command is
# at most and brakes when it is too old, e.g. because it got stuck on Wi-Fi for seconds.
# /joy must come from this computer: joy from elsewhere could be old and would get a fresh beat here (teleop.launch.py therefore
# names the topic after the computer).
# Hold LB and steer, add RB for full speed. After both are released the stop is repeated for a moment, in case one gets lost.
import os, socket, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Joy

REPEAT = 0.6                                    # s, repeat the stop for this long
NEWEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)   # nothing is sent again later: old commands are useless


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop_node")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.enable, self.turbo = p("enable_button", 4), p("enable_turbo_button", 5)
        self.axis_v, self.axis_w = p("axis_linear", 1), p("axis_angular", 0)
        self.slow = p("scale_linear", 0.4), p("scale_angular", 1.5)
        self.fast = p("scale_linear_turbo", 0.6), p("scale_angular_turbo", 2.5)
        self.name = "%s/%d" % (socket.gethostname(), os.getpid())   # base_node lets only one sender drive at a time
        self.beat = None                            # newest beat of the robot
        self.held = None                            # when LB or RB was last held
        self.pub = self.create_publisher(TwistStamped, "cmd_vel_checked", NEWEST)
        self.create_subscription(Time, "base/beat", self.on_beat, NEWEST)
        self.create_subscription(Joy, "joy", self.on_joy, 10)

    def on_beat(self, msg):
        self.beat = msg

    def on_joy(self, msg):
        now = time.monotonic()
        button = lambda b: 0 <= b < len(msg.buttons) and msg.buttons[b]      # -1 = no such button
        axis = lambda a: msg.axes[a] if 0 <= a < len(msg.axes) else 0.0
        if button(self.enable) or button(self.turbo):
            self.held = now
            scale = self.fast if button(self.turbo) else self.slow
        elif self.held is not None and now - self.held < REPEAT:
            scale = (0.0, 0.0)
        else:
            return                                  # silence, so that another source can drive
        if self.beat is None:
            self.get_logger().warn("nothing heard from the robot yet, not driving", throttle_duration_sec=2.0)
            return
        out = TwistStamped()
        out.header.stamp, out.header.frame_id = self.beat, self.name   # the robot's time, not ours
        out.twist.linear.x, out.twist.angular.z = scale[0] * axis(self.axis_v), scale[1] * axis(self.axis_w)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Teleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

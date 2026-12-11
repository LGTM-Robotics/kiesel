#!/usr/bin/env python3
# Minimal Kiesel base driver for the first drive tests (no encoders, no odometry).
# Subscribes /cmd_vel and sends "d <left%> <right%>" over UART to the Pico (firmware/micropython/main.py).
# Stop on key release: teleop_twist_keyboard sends nothing when a key is released, only key repeats while it is held.
# Once repeats arrive (gaps < REPEAT_GAP), a gap of TIMEOUT_REPEAT means "released"; before the first repeat (keyboard
# repeat delay, 500 ms by default) TIMEOUT_FIRST applies. Speed 0 brakes actively. The Pico also brakes after 0.3 s without commands.
# Run: ros2 run kiesel_base base_node [--ros-args -p port:=/dev/ttyTHS1]  (or via launch/teleop.launch.py)
import math, os, select, termios, time, tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

REPEAT_GAP = 0.1                                # s, gaps shorter than this = stream (key repeat ~30 ms, joy 50 ms)
TIMEOUT_REPEAT = 0.15                           # s, stop this long after the last message of a stream (> REPEAT_GAP)
TIMEOUT_FIRST = 0.6                             # s, wait for the keyboard repeat to start (default repeat delay 500 ms: a tap moves ~0.6 s)


class SimpleBase(Node):
    def __init__(self):
        super().__init__("kiesel_base")
        self.dev = self.declare_parameter("port", "/dev/ttyTHS1").value
        self.track = self.declare_parameter("wheel_separation", 0.188).value     # m, wheel center to wheel center
        wheel_r = self.declare_parameter("wheel_radius", 0.0335).value          # m
        rpm = self.declare_parameter("motor_rpm", 170.0).value                  # no-load speed at 100 % PWM
        self.max_pct = self.declare_parameter("max_percent", 100).value         # PWM cap
        self.max_wheel = rpm / 60 * 2 * math.pi * wheel_r                       # m/s at 100 % PWM
        self.fd = os.open(self.dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        a = termios.tcgetattr(self.fd)
        a[4] = a[5] = termios.B115200
        a[2] |= termios.CLOCAL | termios.CREAD
        a[2] &= ~termios.CRTSCTS                    # no hardware flow control (RTS/CTS are not wired)
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.cmd = (0, 0)
        self.last = time.monotonic()                # monotonic: a system clock jump must not disable the timeout
        self.repeating = False
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_timer(0.02, self.tick)          # 50 Hz to the Pico
        self.get_logger().info("listening on /cmd_vel, sending to %s (track %.3f m, max %.2f m/s)" % (self.dev, self.track, self.max_wheel))

    def on_cmd(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            v = w = 0.0                             # NaN/inf would otherwise end up as full speed
            self.get_logger().warn("non-finite /cmd_vel, stopping", throttle_duration_sec=1.0)
        vl, vr = v - w * self.track / 2, v + w * self.track / 2
        pct = lambda x: int(max(-self.max_pct, min(self.max_pct, x / self.max_wheel * 100)))
        now = time.monotonic()
        gap = now - self.last
        self.repeating = gap < REPEAT_GAP
        self.get_logger().debug("cmd_vel gap %.3f s" % gap)
        self.cmd = (pct(vl), pct(vr))
        self.last = now

    def send(self, data):
        """Write one line; on UART trouble log and drop it (the Pico brakes by itself after 0.3 s)."""
        end = time.monotonic() + 0.01
        try:
            while data:
                try:
                    data = data[os.write(self.fd, data):]
                except BlockingIOError:
                    if time.monotonic() > end:
                        raise
                    select.select([], [self.fd], [], 0.005)
        except OSError as e:
            self.get_logger().error("UART write failed: %s" % e, throttle_duration_sec=2.0)

    def tick(self):
        timeout = TIMEOUT_REPEAT if self.repeating else TIMEOUT_FIRST
        if time.monotonic() - self.last > timeout:
            self.cmd = (0, 0)                       # no /cmd_vel (key released, node gone) -> brake
        self.send(b"d %d %d\r\n" % self.cmd)
        try:
            os.read(self.fd, 4096)                  # drop the Pico's replies
        except OSError:
            pass

    def close(self):
        self.send(b"s\r\n")
        try:
            os.close(self.fd)
        except OSError:
            pass


def main():
    rclpy.init()
    node = SimpleBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

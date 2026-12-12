#!/usr/bin/env python3
# Minimal Kiesel base driver for the first drive tests (no encoders, no odometry).
# Subscribes /cmd_vel and sends "d <left%> <right%>" over UART to the Pico (firmware/micropython/main.py).
# Stop on key release: teleop_twist_keyboard sends nothing when a key is released, only key repeats while it is held.
# Once repeats arrive (gaps < REPEAT_GAP), a gap of TIMEOUT_REPEAT means "released"; before the first repeat (keyboard
# repeat delay, 500 ms by default) TIMEOUT_FIRST applies. Speed 0 brakes actively. The Pico also brakes after 0.3 s without commands.
# Anti-wheelie: the caster is in front, so any change that pushes the robot forward (speeding up forward, braking
# from reverse) is ramped (max_accel, max_brake); changes that push it backward onto the caster happen at once.
# Run: ros2 run kiesel_base base_node [--ros-args -p port:=/dev/ttyTHS1]  (or via launch/teleop.launch.py)
import math, os, select, termios, time, tty
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist

REPEAT_GAP = 0.1                                # s, gaps shorter than this = stream (key repeat ~30 ms, joy 50 ms)
TIMEOUT_REPEAT = 0.15                           # s, stop this long after the last message of a stream (> REPEAT_GAP)
DT = 0.02                                       # s, 50 Hz to the Pico
PICO_TIMEOUT = 0.3                              # s, the Pico brakes by itself after this long without commands
TIMEOUT_FIRST = 0.6                             # s, wait for the keyboard repeat to start (default repeat delay 500 ms: a tap moves ~0.6 s)


class SimpleBase(Node):
    def __init__(self):
        super().__init__("kiesel_base")
        num = lambda name, default: float(self.declare_parameter(       # numbers: 2 and 2.0 both work
            name, default, ParameterDescriptor(dynamic_typing=True)).value)
        self.dev = self.declare_parameter("port", "/dev/ttyTHS1").value
        self.track = num("wheel_separation", 0.188)                     # m, set by bringup.launch.py
        wheel_r = num("wheel_radius", 0.0335)                           # m, set by bringup.launch.py
        rpm = num("motor_rpm", 170.0)                                   # no-load speed at 100 % PWM
        self.max_pct = num("max_percent", 100.0)                        # PWM cap
        self.max_wheel = rpm / 60 * 2 * math.pi * wheel_r               # m/s at 100 % PWM
        self.max_back = num("max_reverse_percent", 50.0) / 100 * self.max_wheel   # m/s, reverse speed cap
        to_step = lambda a: a / self.max_wheel * 100 * DT if a > 0 else float("inf")   # m/s² -> % per tick
        self.step = to_step(num("max_accel", 2.0))                      # speeding up forward; 0 = no ramp
        self.brake_step = to_step(num("max_brake", 4.0))                # braking from reverse; 0 = no ramp
        self.fd = os.open(self.dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        a = termios.tcgetattr(self.fd)
        a[4] = a[5] = termios.B115200
        a[2] |= termios.CLOCAL | termios.CREAD
        a[2] &= ~termios.CRTSCTS                    # no hardware flow control (RTS/CTS are not wired)
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.cmd = (0, 0)                           # target from /cmd_vel, %
        self.out = [0.0, 0.0]                       # ramped output, %
        self.last_tick = time.monotonic()
        self.last = time.monotonic()                # monotonic: a system clock jump must not disable the timeout
        self.repeating = False
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_timer(DT, self.tick)
        self.get_logger().info("listening on /cmd_vel, sending to %s (track %.3f m, max %.2f m/s)" % (self.dev, self.track, self.max_wheel))

    def on_cmd(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            v = w = 0.0                             # NaN/inf would otherwise end up as full speed
            self.get_logger().warn("non-finite /cmd_vel, stopping", throttle_duration_sec=1.0)
        v = max(v, -self.max_back)                  # reverse slower: shorter (ramped) stop from reverse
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
            return False
        return True

    def tick(self):
        now = time.monotonic()
        if now - self.last_tick > PICO_TIMEOUT:
            self.out = [0.0, 0.0]                   # we stalled, so the Pico has braked: ramp up again from 0
        self.last_tick = now
        timeout = TIMEOUT_REPEAT if self.repeating else TIMEOUT_FIRST
        if now - self.last > timeout:
            self.cmd = (0, 0)                       # no /cmd_vel (key released, node gone) -> brake
        d = [t - o for t, o in zip(self.cmd, self.out)]
        push = (d[0] + d[1]) / 2                    # forward push on the whole robot, % per tick
        limit = self.brake_step if self.out[0] + self.out[1] < 0 else self.step   # going backward: braking
        k = limit / push if push > limit else 1.0   # scale both wheels alike: the curve stays as commanded
        self.out = [o + k * di for o, di in zip(self.out, d)]
        if not self.send(b"d %d %d\r\n" % (round(self.out[0]), round(self.out[1]))):
            self.out = [0.0, 0.0]                   # the Pico may brake on its own now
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

#!/usr/bin/env python3
# Kiesel base driver: talks to the Pico (firmware/micropython/main.py) over UART.
# Subscribes /cmd_vel and sends "d <left%> <right%>"; asks for the encoder counts ("e") and the IMU ("i") at the same 50 Hz.
# Publishes /odom (wheel odometry) with the TF odom -> base_footprint, and /imu/data in the axes of the IMU chip: how the
# module is mounted is the imu_link joint of the robot model.
# Stop on key release: teleop_twist_keyboard sends nothing when a key is released, only key repeats while it is held.
# Once repeats arrive (gaps < REPEAT_GAP), a gap of TIMEOUT_REPEAT means "released"; before the first repeat (keyboard
# repeat delay, 500 ms by default) TIMEOUT_FIRST applies. Speed 0 brakes actively. The Pico also brakes after 0.3 s without commands.
# Anti-wheelie: the caster is in front, so any change that pushes the robot forward (speeding up forward, braking
# from reverse) is ramped (max_accel, max_brake); changes that push it backward onto the caster happen at once.
# Run: ros2 run kiesel_base base_node [--ros-args -p port:=/dev/ttyTHS1]  (or via launch/teleop.launch.py)
import math, os, select, termios, time, tty
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

REPEAT_GAP = 0.1                                # s, gaps shorter than this = stream (key repeat ~30 ms, joy 50 ms)
TIMEOUT_REPEAT = 0.15                           # s, stop this long after the last message of a stream (> REPEAT_GAP)
DT = 0.02                                       # s, 50 Hz to the Pico
PICO_TIMEOUT = 0.3                              # s, the Pico brakes by itself after this long without commands
TIMEOUT_FIRST = 0.6                             # s, wait for the keyboard repeat to start (default repeat delay 500 ms: a tap moves ~0.6 s)

ANSWER_TIMEOUT = 0.06                           # s, ask the Pico again when an answer got lost
ENC_GAP = 0.5                                   # s without encoder counts: start from the new counts, the Pico may have restarted
G = 9.80665                                     # m/s² per g


def diag(*values):
    """Diagonal covariance matrix as the flat list ROS wants."""
    n = len(values)
    return [float(values[i // n]) if i % (n + 1) == 0 else 0.0 for i in range(n * n)]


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
        self.per_count = 2 * math.pi * wheel_r / num("counts_per_rev", 1496.0)   # m per encoder count
        self.x = self.y = self.yaw = 0.0
        self.enc = None                             # last accepted (left, right, time) from the Pico
        self.jump = None                            # implausible counts, used only if the next ones confirm them
        self.waiting = set()                        # answers still to come; one request at a time, so each gets its own stamp
        self.asked, self.asked_at = self.get_clock().now(), 0.0   # time of that request: ROS stamp, monotonic
        self.rx = b""
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.imu_pub = self.create_publisher(Imu, "imu/data", 10)
        self.tf = TransformBroadcaster(self) if self.declare_parameter("publish_odom_tf", True).value else None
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
        # Best effort, newest only: after a Wi-Fi dropout a reliable subscription gets the missed commands delivered late,
        # so the robot would still drive after the stick is released. A reliable publisher still connects.
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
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
        self.repeating = gap < REPEAT_GAP or (self.repeating and gap < TIMEOUT_REPEAT)   # one lost message does not end a stream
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
        self.receive()                              # answers to the requests of the previous tick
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
        if not self.waiting or now - self.asked_at > ANSWER_TIMEOUT:
            self.waiting = {b"enc", b"imu"}
            self.asked, self.asked_at = self.get_clock().now(), time.monotonic()
            self.send(b"e\r\ni\r\n")

    def receive(self):
        try:
            self.rx += os.read(self.fd, 4096)
        except OSError:                             # nothing there
            pass
        *lines, rest = self.rx.split(b"\n")
        self.rx = rest[-256:]
        for line in lines:
            p = line.split()
            if p[-1:] == [b"ready"]:                # boot message: the counts start at 0 again
                self.enc = self.jump = None
                continue
            kind = p[0].rstrip(b":") if p else b""
            if kind not in self.waiting:            # other output, or a late second answer
                continue
            self.waiting.discard(kind)
            try:
                if p[0] == b"enc" and len(p) == 3:
                    self.on_encoders(int(p[1]), int(p[2]))
                elif p[0] == b"imu" and len(p) == 11:
                    self.on_imu([float(v) for v in p[1:]])
                elif p[0] == b"imu:":
                    self.get_logger().warn("the Pico gets no IMU data", throttle_duration_sec=30.0)
            except ValueError:                      # garbled line
                pass

    def plausible(self, a, b):
        """Could the wheels have turned from counts a to counts b in that time?"""
        return max(abs(b[0] - a[0]), abs(b[1] - a[1])) * self.per_count <= 2 * self.max_wheel * (b[2] - a[2] + DT)

    def on_encoders(self, left, right):
        new, last = (left, right, self.asked_at), self.enc
        if last is None or new[2] - last[2] > ENC_GAP:
            self.enc, self.jump = new, None
            return
        if not self.plausible(last, new):           # garbled digits or a restart: keep the old counts until confirmed
            self.get_logger().warn("encoder jump, ignored", throttle_duration_sec=1.0)
            if self.jump and self.plausible(self.jump, new):
                self.enc, self.jump = new, None
            else:
                self.jump = new
            return
        self.enc, self.jump = new, None
        dt = new[2] - last[2]
        dl, dr = (left - last[0]) * self.per_count, (right - last[1]) * self.per_count
        ds, dyaw = (dl + dr) / 2, (dr - dl) / self.track
        self.x += ds * math.cos(self.yaw + dyaw / 2)
        self.y += ds * math.sin(self.yaw + dyaw / 2)
        self.yaw = math.remainder(self.yaw + dyaw, 2 * math.pi)
        o = Odometry()
        o.header.stamp = self.asked.to_msg()
        o.header.frame_id, o.child_frame_id = "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = ds / dt, dyaw / dt
        o.pose.covariance = diag(0.01, 0.01, 1e6, 1e6, 1e6, 0.05)          # rough: z, roll and pitch are not measured
        o.twist.covariance = diag(0.001, 0.001, 1e6, 1e6, 1e6, 0.02)       # vy = 0 holds for a differential drive
        self.odom_pub.publish(o)
        if self.tf:
            t = TransformStamped(header=o.header, child_frame_id=o.child_frame_id)
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation = o.pose.pose.orientation
            self.tf.sendTransform(t)

    def on_imu(self, v):
        m = Imu()
        m.header.stamp, m.header.frame_id = self.asked.to_msg(), "imu_link"
        q, g, a = m.orientation, m.angular_velocity, m.linear_acceleration
        q.w, q.x, q.y, q.z = v[:4]
        g.x, g.y, g.z = [math.radians(d) for d in v[4:7]]
        a.x, a.y, a.z = [d * G for d in v[7:]]
        m.orientation_covariance = diag(3e-4, 3e-4, 0.01)                  # rough; yaw is relative and drifts
        m.angular_velocity_covariance = diag(1e-4, 1e-4, 1e-4)
        m.linear_acceleration_covariance = diag(0.01, 0.01, 0.01)
        self.imu_pub.publish(m)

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

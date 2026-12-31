#!/usr/bin/env python3
# Kiesel base driver: talks to the Pico (firmware/micropython/main.py) over UART.
# Subscribes /cmd_vel_checked and sends "d <left%> <right%>"; asks for the encoder counts ("e") and the IMU ("i") at the same 50 Hz.
# Publishes /odom with the TF odom -> base_footprint: distance from the wheels, heading from the IMU, because wheels slip in
# turns. Without IMU data the wheels give the heading too (warning in the log). /odom/wheel is from the wheels alone, for
# comparison or as input of an EKF. /imu/data is in the axes of the IMU chip: how the
# module is mounted is the imu_link joint of the robot model, taken from /tf_static.
# Old commands are dangerous: Wi-Fi can hold them back for seconds and then deliver them, and the robot drives into a wall. So
# this node sends a beat with its own time (/base/beat, 50 Hz), and whoever drives the robot returns the newest beat with every
# command (/cmd_vel_checked, see teleop_node.py). A command counts only until max_cmd_age after its beat, then the robot brakes.
# Only this node's clock matters, and it brakes whichever direction of the connection hangs.
# Only one drives at a time: every sender puts its name into the command (header.frame_id), the first one keeps the wheel until it
# has been silent for DRIVER_HOLD, all others are ignored meanwhile. Only the web page (name "web:...") has to give way to a controller
# at once, and then counts again after its joystick was released.
# Plain commands (/cmd_vel, with bringup /nav/cmd_vel) say nothing about their age. They are ignored unless accept_cmd_vel is set, for Nav2 on
# the robot itself (nav:=true), and even then the controller goes first.
# On /diagnostics it reports motors, encoders and IMU. Both wheels stand still although they should turn: usually the battery of the motors
# is missing.
# Speed 0 brakes actively. The Pico also brakes after 0.3 s without commands from this node.
# Anti-wheelie: the caster is in front, so any change that pushes the robot forward (speeding up forward, braking
# from reverse) is ramped (max_accel, max_brake); changes that push it backward onto the caster happen at once.
# Run: ros2 run kiesel_base base_node [--ros-args -p port:=/dev/ttyTHS1]  (or via launch/teleop.launch.py)
import json, math, os, select, termios, time, tty
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster
from kiesel_base.health import Health

DT = 0.02                                       # s, 50 Hz to the Pico
PICO_TIMEOUT = 0.3                              # s, the Pico brakes by itself after this long without commands
DRIVER_HOLD = 1.0                               # s without a command before somebody else may drive
ANSWER_TIMEOUT = 0.06                           # s, ask the Pico again when an answer got lost
ENC_GAP = 0.5                                   # s without encoder counts: the Pico may have restarted, use them only if they fit
ENC_LOST = 2.0                                  # s without encoder counts: start from the new counts
MISSING = 0.15                                  # m that the wheels should have rolled by the commands without one encoder count: something is wrong. In
                                                # 25 min of recorded drives the first count nearly always came within 0.08 m
CREEP = 0.08                                    # m/s, slower commands do not count: the wheels stall below about 0.06 m/s
NO_TURN = "wheels do not turn, check motor battery, encoders and obstacles"
PICO_GONE = 1.0                                 # s without encoder counts before /diagnostics says so
SHOWN = 3.0                                     # s that the message stays after the last try
YAW_DOUBT = 0.15                                # rad, a second reading must confirm when IMU and wheels differ by more in one step
IMU_RESTART = 2                                 # answers without data in a row: the sensor starts again; a single one is a read error
STATE = "/dev/shm/kiesel_odom_%s.json"          # pose for a restart of this node alone, in RAM: written at every step
IMU_GAP = 1.0                                   # s without an IMU heading before the log warns
G = 9.80665                                     # m/s² per g


def diag(*values):
    """Diagonal covariance matrix as the flat list ROS wants."""
    n = len(values)
    return [float(values[i // n]) if i % (n + 1) == 0 else 0.0 for i in range(n * n)]


def yaw_on_robot(q, m):
    """Heading of the robot from the IMU quaternion q (chip -> world) and the mounting m (chip -> robot), both (w, x, y, z)."""
    w, x, y, z = q
    a, b, c, d = m[0], -m[1], -m[2], -m[3]      # inverse of the mounting
    w, x, y, z = (w * a - x * b - y * c - z * d, w * b + x * a + y * d - z * c,
                  w * c - x * d + y * a + z * b, w * d + x * c - y * b + z * a)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def moved(pose, ds, turn):
    """Pose (x, y, yaw) after driving ds while turning."""
    x, y, yaw = pose
    return x + ds * math.cos(yaw + turn / 2), y + ds * math.sin(yaw + turn / 2), math.remainder(yaw + turn, 2 * math.pi)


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
        self.max_age = num("max_cmd_age", 0.3)      # s, a command counts this long after the beat it carries
        self.cmd_timeout = num("cmd_timeout", 0.5)  # s, only for plain /cmd_vel: brake this long after the last one
        self.per_count = 2 * math.pi * wheel_r / num("counts_per_rev", 1496.0)   # m per encoder count
        self.x = self.y = self.yaw = 0.0            # fused: distance from the wheels, heading from the IMU
        self.wheel = (0.0, 0.0, 0.0)                # x, y, yaw from the wheels alone
        self.enc = None                             # last accepted (left, right, time) from the Pico
        self.jump = None                            # implausible counts, used only if the next ones confirm them
        self.mount = None                           # orientation of imu_link on the robot (w, x, y, z); None = wheels only
        self.imu_yaw = None                         # heading by the IMU for the current request
        self.imu_at = time.monotonic()              # when the IMU last gave a heading
        self.offset = None                          # odometry heading - IMU heading; None = align again
        self.doubt = None                           # (IMU heading, time) that did not fit the wheels, until the next one confirms it
        self.no_data = 0                            # answers without IMU data in a row
        self.before = None                          # last (left, right, time) before a restart of this node
        self.state = STATE % os.path.basename(self.dev)
        self.resume()
        self.waiting = set()                        # answers still to come; one request at a time, so each gets its own stamp
        self.asked, self.asked_at = self.get_clock().now(), 0.0   # time of that request: ROS stamp, monotonic
        self.rx = b""
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.wheel_pub = self.create_publisher(Odometry, "odom/wheel", 10)
        self.imu_pub = self.create_publisher(Imu, "imu/data", 10)
        self.tf = TransformBroadcaster(self) if self.declare_parameter("publish_odom_tf", True).value else None
        self.fd = os.open(self.dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        a = termios.tcgetattr(self.fd)
        a[4] = a[5] = termios.B115200
        a[2] |= termios.CLOCAL | termios.CREAD
        a[2] &= ~termios.CRTSCTS                    # no hardware flow control (RTS/CTS are not wired)
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.cmd = (0, 0)                           # target, %
        self.out = [0.0, 0.0]                       # ramped output, %
        self.last_tick = time.monotonic()
        self.expires = self.newest = 0.0            # when the target ends, beat of the newest command; monotonic: the system clock may jump
        self.driver, self.driver_until = None, 0.0  # who drives, and until when nobody else may
        self.overruled = set()                      # web pages that had to give way and have not let go yet
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)   # never send or deliver anything again later
        self.beat_pub = self.create_publisher(Time, "base/beat", newest)
        self.missing, self.pushed = 0.0, 0.0        # m that the wheels should have rolled since the last encoder count; time of the last such command
        self.started, self.health = time.monotonic(), Health(self)
        # Room for several commands: with only one, that of an ignored sender could push out the driver's before it is read
        self.create_subscription(TwistStamped, "cmd_vel_checked", self.on_checked, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        if self.declare_parameter("accept_cmd_vel", False).value:
            self.create_subscription(Twist, "cmd_vel", self.on_cmd, newest)
        self.create_subscription(TFMessage, "/tf_static", self.on_static, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(DT, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))   # it must go on when the system clock is set back
        self.get_logger().info("listening on /cmd_vel_checked, sending to %s (track %.3f m, max %.2f m/s)" % (self.dev, self.track, self.max_wheel))

    def resume(self):
        """Go on from the last pose if launch restarted this node alone: a jump back to 0 would ruin the map of a running SLAM."""
        try:
            with open(self.state) as f:
                s = json.load(f)
            if s["launch"] == os.getppid():   # else everything was started anew: begin at 0
                self.x, self.y, self.yaw = map(float, s["pose"])
                self.wheel = tuple(map(float, s["wheel"]))
                self.mount, self.offset = s["mount"] and tuple(s["mount"]), s["offset"]
                self.before, self.imu_at = tuple(s["counts"]), -math.inf   # counts and IMU heading have gone on meanwhile
                self.get_logger().warn("restarted, going on from the last pose")
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def save(self):
        try:
            with open(self.state + ".new", "w") as f:
                json.dump({"launch": os.getppid(), "pose": [self.x, self.y, self.yaw], "wheel": self.wheel,
                           "mount": self.mount, "offset": self.offset, "counts": self.enc}, f)
            os.replace(self.state + ".new", self.state)
        except OSError as e:
            self.get_logger().warn("cannot save the pose: %s" % e, throttle_duration_sec=60.0)

    def on_static(self, msg):
        for t in msg.transforms:                    # imu_link is fixed directly to base_link, which has the axes of base_footprint
            if t.child_frame_id == "imu_link" and t.header.frame_id == "base_link":
                q = t.transform.rotation
                mount = (q.w, q.x, q.y, q.z)
                if mount != self.mount:
                    self.mount, self.offset = mount, None

    def on_checked(self, msg):
        beat = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = time.monotonic()
        age, sender = now - beat, msg.header.frame_id
        if not 0 <= age < self.max_age:             # < 0: from before a reboot
            self.get_logger().warn("command is %.1f s old, ignored" % age, throttle_duration_sec=1.0)
            return
        moving = msg.twist.linear.x or msg.twist.angular.z
        if sender in self.overruled:
            if moving:
                return
            self.overruled.remove(sender)
        if sender != self.driver and now < self.driver_until and self.driver.startswith("web:") and not sender.startswith("web:"):
            self.overruled.add(self.driver)
            self.driver_until = 0.0
        if sender != self.driver and now < self.driver_until:
            self.get_logger().warn("%s is driving, command of %s ignored" % (self.driver, sender), throttle_duration_sec=1.0)
            if sender.startswith("web:") and moving:
                self.overruled.add(sender)          # else it would drive off as soon as the other one lets go
        elif beat >= self.newest:                   # not overtaken by a newer one
            self.newest, self.driver, self.driver_until = beat, sender, now + DRIVER_HOLD
            self.drive(msg.twist, beat + self.max_age)

    def on_cmd(self, msg):
        now = time.monotonic()
        if now > self.driver_until:                 # else somebody has the controller in the hand
            self.drive(msg, now + self.cmd_timeout)

    def drive(self, twist, expires):
        v, w = twist.linear.x, twist.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            v = w = 0.0                             # NaN/inf would otherwise end up as full speed
            self.get_logger().warn("non-finite command, stopping", throttle_duration_sec=1.0)
        v = max(v, -self.max_back)                  # reverse slower: shorter (ramped) stop from reverse
        vl, vr = v - w * self.track / 2, v + w * self.track / 2
        pct = lambda x: int(max(-self.max_pct, min(self.max_pct, x / self.max_wheel * 100)))
        self.cmd, self.expires = (pct(vl), pct(vr)), expires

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
        self.beat_pub.publish(Time(sec=int(now), nanosec=int(now % 1 * 1e9)))
        if now > self.expires:
            self.cmd = (0, 0)                       # no command or only old ones -> brake
        d = [t - o for t, o in zip(self.cmd, self.out)]
        push = (d[0] + d[1]) / 2                    # forward push on the whole robot, % per tick
        limit = self.brake_step if self.out[0] + self.out[1] < 0 else self.step   # going backward: braking
        k = limit / push if push > limit else 1.0   # scale both wheels alike: the curve stays as commanded
        self.out = [o + k * di for o, di in zip(self.out, d)]
        if not self.send(b"d %d %d\r\n" % (round(self.out[0]), round(self.out[1]))):
            self.out = [0.0, 0.0]                   # the Pico may brake on its own now
        self.look_at_wheels(now)
        if not self.waiting or now - self.asked_at > ANSWER_TIMEOUT:
            self.waiting, self.imu_yaw = {b"enc", b"imu"}, None
            self.asked, self.asked_at = self.get_clock().now(), time.monotonic()
            self.send(b"i\r\ne\r\n")                # IMU first: its heading goes into the odometry of the same request

    def look_at_wheels(self, now):
        before, speed = self.missing, max(map(abs, self.out)) / 100 * self.max_wheel
        if speed > CREEP:
            self.missing, self.pushed = before + speed * DT, now
        elif before < MISSING or now - self.pushed > SHOWN:
            self.missing = 0.0
        if not self.enc or now - self.enc[2] > ENC_GAP:
            self.missing = 0.0                      # no counts at all: nobody knows whether they turn
        if before < MISSING <= self.missing:
            self.get_logger().warn(NO_TURN)
        silent = now - max(self.started, self.enc[2] if self.enc else 0) > PICO_GONE
        self.health.tell(motors=NO_TURN if self.missing >= MISSING else "", encoders="no answer from the Pico" if silent else "",
                         IMU="no data" if now - max(self.started, self.imu_at) > IMU_GAP else "")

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
                self.enc = self.jump = self.offset = None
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
                    self.no_data += 1
                    if self.no_data >= IMU_RESTART:
                        self.offset = None          # its heading starts at 0 again
                    self.get_logger().warn("the Pico gets no IMU data", throttle_duration_sec=30.0)
            except ValueError:                      # garbled line
                pass

    def plausible(self, a, b):
        """Could the wheels have turned from counts a to counts b in that time?"""
        return max(abs(b[0] - a[0]), abs(b[1] - a[1])) * self.per_count <= 2 * self.max_wheel * (b[2] - a[2] + DT)

    def step_of(self, a, b):
        """Distance and turn between the counts a and b."""
        dl, dr = (b[0] - a[0]) * self.per_count, (b[1] - a[1]) * self.per_count
        return (dl + dr) / 2, (dr - dl) / self.track

    def from_zero(self, a, b):
        """Do counts b look like a new start from 0 rather than going on from a?"""
        return max(abs(b[0]), abs(b[1])) < max(abs(b[0] - a[0]), abs(b[1] - a[1]))

    def turned(self, wheels):
        """Change of the heading: by the IMU if it answered, else by the wheels."""
        now = self.asked_at
        if self.imu_yaw is None:
            if now - self.imu_at > IMU_GAP:
                self.get_logger().warn("no heading from the IMU, /odom uses the wheels alone", throttle_duration_sec=10.0)
            return wheels                           # one missing answer is corrected by the next one
        if self.offset is not None:
            imu = math.remainder(self.imu_yaw + self.offset - self.yaw, 2 * math.pi)
            differs = lambda a, b: abs(math.remainder(a - b, 2 * math.pi)) > YAW_DOUBT
            first, self.doubt = self.doubt, None
            if differs(imu, wheels):
                if first is None or differs(self.imu_yaw, first[0]):   # maybe a garbled digit: the next one must say the same
                    self.doubt = (self.imu_yaw, now)
                    return wheels
                since = first[1] - self.imu_at      # confirmed: missed answers or slipping wheels, or has the IMU started again?
            else:
                since = math.inf
            if abs(imu) < 4 * self.max_wheel / self.track * since:   # twice the fastest turn
                self.imu_at = now
                return imu
            self.get_logger().warn("IMU heading jumped, aligned again", throttle_duration_sec=1.0)
        self.imu_at = now
        self.offset = self.yaw + wheels - self.imu_yaw
        return wheels

    def on_encoders(self, left, right):
        new, last = (left, right, self.asked_at), self.enc
        gap = new[2] - last[2] if last else math.inf
        if gap > ENC_LOST or (gap > ENC_GAP and (not self.plausible(last, new) or self.from_zero(last, new))):
            self.enc, self.jump = new, None
            b, self.before = self.before, None
            if b and self.plausible(b, new) and not self.from_zero(b, new):   # only this node has restarted: how far did it roll?
                ds, turn = self.step_of(b, new)
                self.wheel = moved(self.wheel, ds, turn)
                self.x, self.y, self.yaw = moved((self.x, self.y, self.yaw), ds, self.turned(turn))
            else:
                self.offset = None                  # the Pico has restarted too, and with it the IMU
            return
        if not self.plausible(last, new):           # garbled digits or a restart: keep the old counts until confirmed
            self.get_logger().warn("encoder jump, ignored", throttle_duration_sec=1.0)
            if self.jump and self.plausible(self.jump, new):
                self.enc = new                      # the Pico has restarted, so the IMU heading starts at 0 again too
                self.jump = self.offset = None
            else:
                self.jump = new
            return
        self.enc, self.jump = new, None
        if new[:2] != last[:2]:
            self.missing = 0.0
        dt = new[2] - last[2]
        ds, turn = self.step_of(last, new)
        self.wheel = moved(self.wheel, ds, turn)
        self.wheel_pub.publish(self.odometry(self.wheel, ds / dt, turn / dt))
        turn = self.turned(turn)
        self.x, self.y, self.yaw = moved((self.x, self.y, self.yaw), ds, turn)
        self.save()
        o = self.odometry((self.x, self.y, self.yaw), ds / dt, turn / dt)
        self.odom_pub.publish(o)
        if self.tf:
            t = TransformStamped(header=o.header, child_frame_id=o.child_frame_id)
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation = o.pose.pose.orientation
            self.tf.sendTransform(t)

    def odometry(self, pose, v, w):
        o = Odometry()
        o.header.stamp = self.asked.to_msg()
        o.header.frame_id, o.child_frame_id = "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = pose[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        o.pose.covariance = diag(0.01, 0.01, 1e6, 1e6, 1e6, 0.05)          # rough: z, roll and pitch are not measured
        o.twist.covariance = diag(0.001, 0.001, 1e6, 1e6, 1e6, 0.02)       # vy = 0 holds for a differential drive
        return o

    def on_imu(self, v):
        if abs(math.hypot(*v[:4]) - 1) > 0.01:      # garbled digits
            return
        self.no_data = 0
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
        if self.mount:
            self.imu_yaw = yaw_on_robot(v[:4], self.mount)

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

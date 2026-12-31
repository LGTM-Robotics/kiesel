#!/usr/bin/env python3
# Xbox controller and keyboard (keyboard_node) -> drive commands. Runs where they are plugged in: on the robot (-> /cmd_vel_checked), or on
# a PC with the parameter robot = its address (-> UDP to remote_node on the robot, no ROS over Wi-Fi).
# Every command carries the newest /base/beat of the robot back to it. base_node sees by its own clock how old the command is
# at most and brakes when it is too old, e.g. because it got stuck on Wi-Fi for seconds.
# /joy and /keys must come from this computer: data from elsewhere could be old and would get a fresh beat here (teleop.launch.py
# therefore names the topics after the computer).
# While the robot drives by itself: LB stops it, button A continues, button B forgets the goal (keyboard: Space, Enter, Esc). Ending this
# program or closing its window stops it too.
# Hold LB and steer, add RB for full speed. After both are released the stop is repeated for a moment, in case one gets lost.
import os, random, signal, socket, threading, time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Joy
from std_msgs.msg import Empty, String
from kiesel_base import remote

REPEAT = 0.6                                    # s, repeat the stop for this long
HELLO = 0.2                                     # s, tell the robot that we are here, and whether the controller is (/joy comes 20 times per second)
INSIST = 6.0                                    # s, repeat a "stop" at most for this long until the robot has got it: nav_guard goes on for 5 s
                                                # without a connection
REBOOT = 30 * 10 ** 9                           # ns, a beat that is so much older comes from a robot that has started again
NEWEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)   # nothing is sent again later: old commands are useless


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop_node")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.enable, self.turbo = p("enable_button", 4), p("enable_turbo_button", 5)
        self.words = {p("go_button", 0): "go", p("cancel_button", 1): "cancel",
                      self.enable: "stop", self.turbo: "stop"}      # LB must stop it even when no beat comes, so not only by driving
        self.pressed, self.word = set(), None       # (device, button) held now; what to tell nav_guard: (word, its number, since when)
        self.session, self.words_said = random.getrandbits(32), 0
        self.lock = threading.Lock()                # for word: listen() clears it in its own thread
        steady = Clock(clock_type=ClockType.STEADY_TIME)          # the timers must go on when the system clock is set back
        self.axis_v, self.axis_w = p("axis_linear", 1), p("axis_angular", 0)
        self.slow = p("scale_linear", 0.4), p("scale_angular", 1.5)
        self.fast = p("scale_linear_turbo", 0.6), p("scale_angular_turbo", 2.5)
        self.name = "%s/%d" % (socket.gethostname(), os.getpid())   # base_node lets only one sender drive at a time
        self.robot = p("robot", "")
        self.beat, self.heard = None, 0.0           # newest beat of the robot, when it came
        self.number = 0
        self.keys_off = False                       # the controller has taken over: keys count again when all are released
        self.joy = -1.0                             # when the controller last sent something
        self.held = None, -1.0                      # device whose LB or RB was last held, when
        if self.robot:
            self.link, self.address, self.start = remote.Link(), None, time.monotonic()
            self.create_timer(HELLO, self.hello, clock=steady)
            self.create_timer(0.1, self.send_word, clock=steady)
            for job in (self.find, self.listen):
                threading.Thread(target=job, daemon=True).start()
        else:
            self.alive_pub = self.create_publisher(Empty, "controller_alive", 1)   # for nav_guard
            self.control_pub = self.create_publisher(String, "nav/control_checked", 10)
            self.create_timer(HELLO, lambda: self.has_joy() and self.alive_pub.publish(Empty()), clock=steady)
            self.pub = self.create_publisher(TwistStamped, "cmd_vel_checked", NEWEST)
            self.create_subscription(Time, "base/beat", self.on_beat, NEWEST)
        self.create_subscription(Joy, "joy", self.on_joy, 10)
        self.create_subscription(Joy, "keys", self.on_keys, 10)
        self.ignored_pub = self.create_publisher(Empty, "keys_ignored", 1)         # for the window of keyboard_node

    def on_beat(self, msg):
        self.beat = msg

    def nanoseconds(self):
        return self.beat.sec * 10 ** 9 + self.beat.nanosec if self.beat else 0

    def say(self, word):
        """Tells nav_guard something. Over the network send_word repeats it until the robot has got it; a newer word replaces it."""
        if self.robot:
            with self.lock:
                self.words_said += 1
                self.word = word, self.words_said, time.monotonic()
            self.send_word()
        else:
            self.control_pub.publish(String(data=word))

    def send_word(self):
        said = self.word
        if said:
            word, number, start = said
            if time.monotonic() - start > (0.25 if word == "go" else INSIST):
                self.word = None
            elif self.address:
                self.link.send(remote.pack_word(self.session, number, self.nanoseconds(), word), *self.address)

    def has_joy(self):
        return time.monotonic() - self.joy < 0.5

    def silent(self):
        """Seconds without a beat from the robot"""
        return time.monotonic() - (self.heard or self.start)

    def hello(self):
        if self.address:
            self.link.send(remote.pack_command(0, int(self.has_joy()), 0.0, 0.0, self.name), *self.address)
        if self.silent() > 1:
            self.get_logger().warn("nothing heard from the robot for %.0f s" % self.silent(), throttle_duration_sec=2.0)

    def find(self):
        """Looks the address up, and again when the robot is silent: it may have a new one. In its own thread, a lookup can take seconds."""
        host, _, port = self.robot.partition(":")
        while True:
            if not self.address or self.silent() > 5:
                try:
                    address = socket.gethostbyname(host), int(port or remote.PORT)
                    if address != self.address:
                        self.address = address
                        self.get_logger().info("robot %s is at %s" % (host, address[0]))
                except OSError:                     # keep the old address, it may work again
                    if not self.address:
                        self.get_logger().warn("no robot named %s in the network" % host, throttle_duration_sec=5.0)
            time.sleep(1)

    def listen(self):
        while True:
            for got, (_, address, _) in self.link.receive():
                if not got or not self.address or address[0] != self.address[0]:
                    continue
                if got[0] == "got":
                    with self.lock:
                        if self.word and got[1] == (self.session, self.word[1]):
                            self.word = None
                elif got[0] == "beat":
                    t, now, old = got[1], time.monotonic(), self.nanoseconds()
                    if t >= old or now - self.heard > 1 and old - t > REBOOT:       # else it comes from a stuck lane
                        self.beat, self.heard = Time(sec=t // 10 ** 9, nanosec=t % 10 ** 9), now

    def on_joy(self, msg):
        button = lambda b: bool(0 <= b < len(msg.buttons) and msg.buttons[b])      # -1 = no such button
        axis = lambda a: msg.axes[a] if 0 <= a < len(msg.axes) else 0.0
        self.steer("joy", {b: word for b, word in self.words.items() if button(b)}, button(self.enable) or button(self.turbo),
                   button(self.turbo), axis(self.axis_v), axis(self.axis_w))

    def on_keys(self, msg):
        hold, fast = msg.buttons[2:4]
        words = {b: word for b, word in enumerate(("go", "cancel", "stop")) if msg.buttons[b]}
        self.steer("keys", words, hold, fast, *msg.axes)

    def steer(self, device, words, hold, fast, forward, left):
        """words = button -> word, of the buttons held now"""
        now = self.joy = time.monotonic()
        for b, word in words.items():
            if (device, b) not in self.pressed:
                self.say(word)
        self.pressed = {p for p in self.pressed if p[0] != device} | {(device, b) for b in words}
        holder, held = self.held
        other = now - held < REPEAT and holder != device
        if device == "joy" and other and not hold:
            return                                  # LB takes over from the keyboard at once, a controller lying around does not
        if device == "keys":
            self.keys_off = other or self.keys_off and hold                        # a key still held must not drive on after the controller
            if self.keys_off:
                self.ignored_pub.publish(Empty())
                return
        if hold:
            self.held = device, now
            scale = self.fast if fast else self.slow
        elif now - held < REPEAT:
            scale = (0.0, 0.0)
        else:
            return                                  # silence, so that another source can drive
        if self.beat is None:
            self.get_logger().warn("nothing heard from the robot yet, not driving", throttle_duration_sec=2.0)
            return
        v, w = scale[0] * forward, scale[1] * left
        if self.robot:
            if not self.address:
                return
            self.number += 1
            self.link.send(remote.pack_command(self.nanoseconds(), self.number, v, w, self.name), *self.address)
            return
        out = TwistStamped()
        out.header.stamp, out.header.frame_id = self.beat, self.name   # the robot's time, not ours
        out.twist.linear.x, out.twist.angular.z = v, w
        self.pub.publish(out)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # Ctrl+C must leave time for the last "stop"
    node = Teleop()
    for s in signal.SIGTERM, signal.SIGHUP:                        # SIGHUP: the window was closed
        if signal.getsignal(s) != signal.SIG_IGN:                  # with nohup it goes on
            signal.signal(s, signal.default_int_handler)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        for s in signal.SIGINT, signal.SIGTERM, signal.SIGHUP:     # a second Ctrl+C must not cut this short
            signal.signal(s, signal.SIG_IGN)
        node.say("stop")
        while node.word:                                           # until the robot has got it
            time.sleep(0.05)
            node.send_word()


if __name__ == "__main__":
    main()

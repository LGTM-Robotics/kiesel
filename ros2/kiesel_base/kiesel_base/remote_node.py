#!/usr/bin/env python3
# Runs on the robot and lets a controller on another computer drive it, without ROS over Wi-Fi (see remote.py):
# UDP commands -> /cmd_vel_checked, /base/beat -> UDP to everybody who has sent something in the last 2 s.
# base_node decides whether a command counts: age, one driver at a time. There is no password: everybody in the network can drive.
import threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Empty, String
from kiesel_base import remote

FORGET = 2.0                                    # s
OLD_GO = 0.5                                    # s, a "go" that took longer does not count; "stop" always does
MAX_PEERS = 16                                  # two per computer, each one gets 50 packets per second
MAX_SESSIONS = 100                              # programs whose last word is remembered


class RemoteNode(Node):
    def __init__(self):
        super().__init__("remote_node")
        self.peers = {}                             # (lane, address) of a PC -> time of its last packet, our address
        self.last = {}                              # sender -> number and time of its last command, every command comes twice
        self.words = {}                             # session -> number of its last word
        self.beat = 0                               # newest one, 0 = none yet
        self.link = remote.Link(self.declare_parameter("port", remote.PORT).value)
        self.pub = self.create_publisher(TwistStamped, "cmd_vel_checked", QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.alive_pub = self.create_publisher(Empty, "controller_alive", 1)   # for nav_guard
        self.control_pub = self.create_publisher(String, "nav/control_checked", 10)
        self.create_subscription(Time, "base/beat", self.on_beat, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        threading.Thread(target=self.listen, daemon=True).start()

    def on_beat(self, msg):
        self.beat = msg.sec * 10 ** 9 + msg.nanosec
        now, data = time.monotonic(), remote.pack_beat(self.beat)
        for (lane, address), (seen, here) in list(self.peers.items()):
            if now - seen < FORGET:
                self.link.answer(data, (lane, address, here))
            else:
                self.peers.pop((lane, address), None)
                if not any(a[0] == address[0] for _, a in list(self.peers)):
                    self.get_logger().info("%s is gone" % address[0])

    def listen(self):
        while rclpy.ok():
            try:
                for got, origin in self.link.receive():
                    if got and got[0] == "word":
                        self.on_word(origin, *got[1])
                    elif got and got[0] == "command":
                        self.on_command(origin, *got[1])
            except Exception as e:                  # whatever somebody sends: go on listening
                if not rclpy.ok():
                    return
                self.get_logger().error("packet ignored: %r" % e, throttle_duration_sec=5.0)
                time.sleep(0.01)

    def on_word(self, origin, session, number, beat, word):
        self.link.answer(remote.pack_got(session, number), origin)       # also for a copy: the first answer may have got lost
        if number <= self.words.get(session, 0):    # a copy, or overtaken by a newer word
            return
        self.words.pop(session, None)
        self.words[session] = number
        if len(self.words) > MAX_SESSIONS:
            self.words.pop(next(iter(self.words)))
        if word != "go" or self.beat and 0 <= self.beat - beat < OLD_GO * 1e9:       # < 0: from before a reboot
            self.control_pub.publish(String(data=word))

    def on_command(self, origin, beat, number, v, w, sender):
        (lane, address, here), now = origin, time.monotonic()
        if (lane, address) not in self.peers:
            if len(self.peers) >= MAX_PEERS:
                self.get_logger().warn("too many controllers, %s ignored" % address[0], throttle_duration_sec=5.0)
                return
            if not any(a[0] == address[0] for _, a in list(self.peers)):
                self.get_logger().info("%s is there" % address[0])
        self.peers[lane, address] = now, here
        if number:                                  # 0 = the program runs, but it has no controller
            self.alive_pub.publish(Empty())
        self.last = {s: x for s, x in self.last.items() if now - x[1] < FORGET}
        if beat == 0 or number <= self.last.get(sender, (0, 0))[0]:   # a hello, the second copy or an overtaken one
            return
        self.last[sender] = number, now
        m = TwistStamped()
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(beat, 10 ** 9)
        m.header.frame_id, m.twist.linear.x, m.twist.angular.z = sender, v, w
        self.pub.publish(m)


def main():
    rclpy.init()
    node = RemoteNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

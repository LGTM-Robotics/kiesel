#!/usr/bin/env python3
# Prepares the lidar scan for SLAM: /scan -> /scan_deskewed.
# - Motion undistortion: one turn of the lidar takes 0.1 s, meanwhile the robot moves on. Every point is moved to where the
#   robot is at the time stamp of the scan, with /odom (heading from the IMU, distance from the wheels).
# - The robot itself (a cable beside the lidar): points inside its outline become NaN = unknown. Otherwise Nav2 would see an obstacle
#   inside the robot and never drive. Unknown and not "free": nobody knows what is behind the cable.
# - Frozen driver: a scan with exactly the same ranges as the last one is dropped, real ones always differ a little.
# - Fixed number of points: the D500 driver sends 500-506 per turn, slam_toolbox drops scans whose size differs from the first.
# Timing of the D500 with ldlidar_stl_ros2 (checked on a recorded drive): the stamp is the END of the turn, and the beam at
# angle a was measured a/2pi of a turn before it (the head turns clockwise, the driver sorts counterclockwise).
# The driver stamps a scan when it has arrived, about 10 ms late compared with the odometry (8 to 11 ms in four drives). That is
# 1.4 degrees in a fast turn, so it is subtracted (parameter stamp_delay), also from the stamp of /scan_deskewed.
import math, time
from collections import deque
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from kiesel_base.health import Health

TURN = 2 * math.pi
OWN = 0.115                                     # m from the lidar, the robot reaches that far in every direction (232 mm wide)
ODOM_GAP = 0.2                                  # s without /odom: do not interpolate across it, base_node may have restarted
NO_SCAN = 1.0                                   # s without a new scan before /diagnostics says so
MAX_WAIT = 0.3                                  # s, publish without undistortion when /odom does not reach the scan by then


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def deskew(angles, ranges, times, stamp, odom, mount):
    """Points measured at the given times -> (angles, ranges) as seen from the laser at the stamp.
    odom: rows (t, x, y, yaw), sorted; mount: (x, y, yaw) of the laser on the robot."""
    yaw = np.unwrap(odom[:, 3])
    pose = lambda t: [np.interp(t, odom[:, 0], c) for c in (odom[:, 1], odom[:, 2], yaw)]
    mx, my, ma = mount
    x, y = mx + ranges * np.cos(angles + ma), my + ranges * np.sin(angles + ma)            # robot frame, when measured
    px, py, pa = pose(times)
    qx, qy, qa = pose(stamp)
    dx, dy = px + x * np.cos(pa) - y * np.sin(pa) - qx, py + x * np.sin(pa) + y * np.cos(pa) - qy
    x, y = dx * np.cos(qa) + dy * np.sin(qa) - mx, dy * np.cos(qa) - dx * np.sin(qa) - my  # robot frame at the stamp, from the laser
    return np.arctan2(y, x) - ma, np.hypot(x, y)


class ScanNode(Node):
    def __init__(self):
        super().__init__("scan_node")
        self.bins = self.declare_parameter("points", 500).value
        self.late = self.declare_parameter("stamp_delay", 0.010).value   # s, between the end of the turn and its stamp
        self.odom = deque(maxlen=100)               # (t, x, y, yaw), 2 s at 50 Hz
        self.scans = deque(maxlen=10)               # waiting for the odometry
        self.mounts = {}                            # frame -> (x, y, yaw) on the robot
        self.last = None                            # ranges of the last scan
        self.last_at, self.health = time.monotonic(), Health(self)
        self.create_timer(0.25, lambda: self.health.tell(lidar="no new scans" if time.monotonic() - self.last_at > NO_SCAN else ""),
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.pub = self.create_publisher(LaserScan, "scan_deskewed", 10)
        self.create_subscription(TFMessage, "/tf_static", self.on_static, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, "odom", self.on_odom, 50)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)

    def on_static(self, msg):
        for t in msg.transforms:                    # the laser is fixed directly to base_link, which has the axes of base_footprint
            if t.header.frame_id == "base_link":
                self.mounts[t.child_frame_id] = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))

    def on_odom(self, msg):
        t, p = seconds(msg.header.stamp), msg.pose.pose
        if self.odom and not 0 < t - self.odom[-1][0] < ODOM_GAP:   # gap, or the clock was set back
            self.odom.clear()
        self.odom.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        self.process()

    def on_scan(self, msg):
        ranges = msg.ranges.tobytes()
        if ranges == self.last:
            self.get_logger().warn("the lidar repeats itself, scan dropped", throttle_duration_sec=5.0)
            return
        self.last, self.last_at = ranges, time.monotonic()
        self.scans.append(msg)
        self.process()

    def process(self):
        now = seconds(self.get_clock().now().to_msg())
        while self.scans:
            s = self.scans[0]
            t = seconds(s.header.stamp) - self.late
            ready = s.header.frame_id in self.mounts and self.odom and self.odom[-1][0] >= t
            if not ready and 0 <= now - t < MAX_WAIT:
                return                              # the odometry for the end of the turn is still on its way
            self.scans.popleft()
            self.publish(s, t, ready and self.odom[0][0] <= t - s.scan_time)

    def publish(self, s, t, moving):
        r = np.array(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max)
        i = np.nan_to_num(np.array(s.intensities, dtype=float)) if len(s.intensities) == len(r) else np.zeros(len(r))
        own = np.round((a[ok & (r < OWN)] % TURN) / (TURN / self.bins)).astype(int) % self.bins   # it moves along, so before undistorting
        ok &= r >= OWN
        a, r, i = a[ok], r[ok], i[ok]
        if moving:
            turn = s.scan_time if 0.05 < s.scan_time < 0.2 else 0.1
            part = np.where(a >= TURN, 1.0, a % TURN / TURN)   # the last point is at 360 degrees: start of the turn, not its end
            a, r = deskew(a, r, t - part * turn, t, np.array(self.odom), self.mounts[s.header.frame_id])
        else:
            self.get_logger().warn("no odometry for this scan, not undistorted", throttle_duration_sec=5.0)
        stamp = Time.from_msg(s.header.stamp) - Duration(seconds=self.late)
        out = LaserScan(header=Header(stamp=stamp.to_msg(), frame_id=s.header.frame_id))
        out.angle_increment = TURN / self.bins
        out.angle_max = out.angle_increment * (self.bins - 1)
        out.scan_time, out.range_min, out.range_max = s.scan_time, s.range_min, s.range_max   # time_increment 0: all points at the stamp
        ranges, intensities = np.full(self.bins, np.inf), np.zeros(self.bins)
        far = np.argsort(-r)                        # nearest last: it stays when several points fall into one bin
        bins = np.round((a[far] % TURN) / out.angle_increment).astype(int) % self.bins
        ranges[bins], intensities[bins] = r[far], i[far]
        ranges[own] = np.nan
        out.ranges, out.intensities = ranges.tolist(), intensities.tolist()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# Knows where the robot is in a saved map: finds it at the start and after somebody has put it down elsewhere, then follows it.
#   ros2 run kiesel_base locate_node --ros-args -p map:=$HOME/maps/flat      (flat.yaml + flat.pgm; or slam.launch.py map:=...)
# Publishes /map, the TF map -> odom and /localized (Bool, latched: can the pose be trusted?). True is repeated with every usable
# scan, so silence means that the lidar or this node hangs.
# - Searching: every scan is compared with the whole map (locate.py). A place that is far better than all others counts at once,
#   a likely one only after the robot has moved and a second scan says the same. In 474 scans of other drives it was never wrong
#   this way. If the robot is where the map knows nothing, it keeps searching.
# - Following: the odometry says where the robot should be now, the scan corrects that by a few cm, 10 times per second.
# - When the scans no longer fit or stay away for a while, the pose does not count any more and it searches again. When they fit
#   only so-so, it also looks whether another place fits much better, twice in a row.
#   That is also how it notices that somebody has carried it away. Watching the IMU for that only saved 1 to 2 s in a recorded drive.
# "2D Pose Estimate" in RViz or Foxglove (with the fixed frame map) helps where several places look the same: half a meter off is fine.
# Comparing with the whole map takes about half a second, so it runs in its own thread, and following goes on meanwhile.
import math, os
from array import array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster
from kiesel_base.locate import FINE, HINT, Locator, apart, between, compose, load_map, thin

PERIOD = 0.5                                    # s between two searches
FITS = 0.5                                      # score that a found pose needs at least
LOST = 0.4, 10                                  # below this score for so many scans in a row (1 s): lost
CLEAR = 0.2, 0.25                               # lead over any other place, beams through walls: enough on its own
LIKELY = 0.1, 0.3                               # the same, but needs a second one like it from somewhere else
ELSEWHERE = 0.3, 0.35                           # m, rad: the robot has moved at least one of them
TAPPED = 0.05, 0.25                              # the same where somebody says that the robot is, without a direction (113 tries: 1 wrong, and not clear)
SAME = 0.3, 0.2                                 # m, rad: two poses mean the same place
GAIN = 0.01                                     # correct the pose only if the score gets this much better: no jitter, no creeping
STILL = 0.03, 0.02, 0.02                        # the same while the robot stands: has not moved so far (m, rad) since the last correction
RANGE = 0.12, 8.0                               # m, closer is the robot itself, further has gaps
MIN_POINTS = 60
DOUBT = 0.7, 3.0                                # below this score: compare with the whole map again, every so many seconds
ODOM_GAP = 0.1                                  # s without /odom: the pose at a scan in between is unknown
GAP = 1.0                                       # s without a usable scan: lost, the robot may be somewhere else by now
FINER = 2                                       # /map gets so many cells per cell of the file: with 5 cm cells Nav2 misses the middle of narrow doors
AHEAD = 0.2                                     # s, map -> odom is valid this long after the scan
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def flat(p, q):
    """Position and quaternion -> (x, y, yaw)"""
    return np.array([p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))])


class LocateNode(Node):
    def __init__(self):
        super().__init__("locate_node")
        grid, res, x0, y0 = load_map(os.path.expanduser(self.declare_parameter("map", "").value))
        self.map = Locator(grid, res, x0, y0)
        self.mounts = {}                            # frame -> pose of the sensor on the robot
        self.odom = deque(maxlen=150)               # (time, pose), 3 s
        self.shift = np.zeros(3)                    # map -> odom
        self.known = False                          # is it right?
        self.misses = 0                             # scans in a row that did not fit
        self.searched = -math.inf                   # time of the last search
        self.worker, self.job = ThreadPoolExecutor(1), None     # job: (result, odometry at the scan, epoch, pose and score then)
        self.epoch = 0                              # goes up when a running search is about a robot that was elsewhere
        self.rival = None                           # place that fitted better in the last comparison
        self.hint = None                            # pose set by hand, waits for the next scan
        self.waiting = None                         # scan whose odometry is still on its way
        self.used = -math.inf                       # time of the last usable scan
        self.score = 0.0                            # how well it fitted
        self.guesses = deque(maxlen=6)              # (pose, odometry there) of the last likely results
        self.tf = TransformBroadcaster(self)
        self.known_pub = self.create_publisher(Bool, "localized", LATCHED)
        self.known_pub.publish(Bool(data=False))
        self.path_pub = self.create_publisher(Path, "driven_path", LATCHED)   # only for looking at it
        self.pose_pub = self.create_publisher(PoseStamped, "robot_pose", 1)          # the same
        self.path = Path()
        self.path.header.frame_id = "map"
        self.map_pub = self.create_publisher(OccupancyGrid, "map", LATCHED)
        m = OccupancyGrid()
        m.header.frame_id, m.info.resolution, m.info.height, m.info.width = "map", res / FINER, *(n * FINER for n in grid.shape)
        m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w = x0, y0, 1.0
        m.data = array("b", grid.repeat(FINER, 0).repeat(FINER, 1).tobytes())
        self.map_pub.publish(m)
        self.create_subscription(TFMessage, "tf_static", self.on_static, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, "odom", self.on_odom, 50)
        self.create_subscription(LaserScan, "scan_deskewed", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "initialpose", self.on_pose, 1)
        self.get_logger().info("map with %d places to search" % len(self.map.places))

    def on_static(self, msg):
        for t in msg.transforms:                    # fixed directly to base_link, which has the axes of base_footprint
            if t.header.frame_id == "base_link":
                self.mounts[t.child_frame_id] = flat(t.transform.translation, t.transform.rotation)

    def on_odom(self, msg):
        t = seconds(msg.header.stamp)
        if self.odom and not 0 < t - self.odom[-1][0] < 1:   # a gap or the clock was set back
            self.odom.clear()
            self.forget()
            self.hint = self.waiting = None
            self.searched = -math.inf
        self.odom.append((t, flat(msg.pose.pose.position, msg.pose.pose.orientation)))
        if self.waiting and t >= seconds(self.waiting.header.stamp):
            msg, self.waiting = self.waiting, None
            self.process(msg)

    def forget(self):
        """Whatever was found out so far may be about another place."""
        self.epoch += 1
        self.guesses.clear()
        self.rival = None

    def on_pose(self, msg):
        if msg.header.frame_id != "map":
            self.get_logger().warn("pose in frame %s ignored: open RViz with frame:=map" % msg.header.frame_id)
        elif self.odom:
            around = msg.pose.covariance[35] > 9    # rad^2: whoever sent it does not know the direction (web page)
            self.hint = flat(msg.pose.pose.position, msg.pose.pose.orientation), self.odom[-1][1], around

    def place(self, pose, odom):
        """The robot is at pose while the odometry says odom."""
        self.shift, self.placed = compose(pose, between(odom, np.zeros(3))), odom

    def set_known(self, known, why):
        self.misses = 0
        self.forget()
        if known != self.known:
            self.known = known
            self.known_pub.publish(Bool(data=known))
            self.get_logger().info(("found: " if known else "lost: ") + why)
            if known:
                self.path.poses.clear()             # a new place, not connected with the old path

    def points(self, msg):
        r = np.array(msg.ranges)
        ok = np.isfinite(r) & (r > RANGE[0]) & (r < RANGE[1])
        mx, my, ma = self.mounts[msg.header.frame_id]
        a = msg.angle_min + np.arange(len(r))[ok] * msg.angle_increment + ma
        return np.c_[mx + r[ok] * np.cos(a), my + r[ok] * np.sin(a)]

    def odom_at(self, t):
        """Odometry between the two messages around t, None if they are too far apart"""
        for k in range(len(self.odom) - 1, 0, -1):
            (t0, a), (t1, b) = self.odom[k - 1], self.odom[k]
            if t0 <= t <= t1:
                if t1 - t0 > ODOM_GAP:
                    return None
                d = b - a
                d[2] = math.remainder(d[2], 2 * math.pi)
                return a + d * (t - t0) / (t1 - t0)

    def on_scan(self, msg):
        if self.odom and self.odom[-1][0] < seconds(msg.header.stamp):
            self.waiting = msg
        else:
            self.process(msg)

    def process(self, msg):
        if msg.header.frame_id not in self.mounts:
            return
        t, points = seconds(msg.header.stamp), self.points(msg)
        odom = self.odom_at(t)
        if odom is None or len(points) < MIN_POINTS:
            return                                  # blind: neither a pose nor a sign of life
        if abs(t - self.used) > GAP:
            self.forget()
            self.set_known(False, "no usable scan for a while")
        self.used = t
        self.finish()
        if self.hint:
            self.set_by_hand(points, odom)
        if self.known:
            self.follow(thin(points, 150), odom)
            if self.score >= DOUBT[0]:
                self.rival = None
            elif self.known and t - self.searched > DOUBT[1]:
                self.start(t, points, odom)
            if self.known:
                self.known_pub.publish(Bool(data=True))
                self.draw(compose(self.shift, odom), msg.header.stamp)
        elif t - self.searched >= PERIOD:
            self.start(t, points, odom)
        self.send(msg.header.stamp)

    def follow(self, points, odom):
        fits, patience = LOST
        pose = compose(self.shift, odom)
        better, score = self.map.refine(points, pose, FINE)
        self.score = score
        gain = GAIN if apart(odom, self.placed, *STILL[1:]) else STILL[0]
        if score > self.map.rate(points, pose[None])[0] + gain and score > fits:
            self.place(better, odom)
        self.misses = self.misses + 1 if score < fits else 0
        if self.misses >= patience:
            self.set_known(False, "the scans do not fit any more (%.2f)" % score)

    def draw(self, pose, stamp):
        """Shows the pose and adds it to the driven path every 5 cm."""
        s = PoseStamped()
        s.header.frame_id, s.header.stamp = "map", stamp
        s.pose.position.x, s.pose.position.y = float(pose[0]), float(pose[1])
        s.pose.orientation.z, s.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.pose_pub.publish(s)
        p = self.path.poses
        if p and math.hypot(p[-1].pose.position.x - pose[0], p[-1].pose.position.y - pose[1]) < 0.05:
            return
        p.append(s)
        del p[:-2000]                               # the last 100 m
        self.path_pub.publish(self.path)

    def start(self, t, points, odom):
        """Compares the scan with the whole map in the background, one at a time."""
        if not self.job:
            self.searched = t
            self.job = self.worker.submit(self.map.search, points), odom, self.epoch, compose(self.shift, odom), self.score

    def finish(self):
        if self.job and self.job[0].done():
            job, odom, epoch, pose, score = self.job
            self.job = None
            if epoch == self.epoch:                 # else the robot was lost, found or carried meanwhile
                self.compare(job.result(), odom, pose, score) if self.known else self.found(job.result(), odom)

    def set_by_hand(self, points, odom):
        (pose, there, around), self.hint = self.hint, None
        pose, few = compose(pose, between(there, odom)), thin(points, 200)
        if around:
            pose, score, second, through = self.map.around(few, *pose[:2])
            clear = score - second > TAPPED[0] and through < TAPPED[1]
        else:
            (pose, score), clear = self.map.refine(few, pose, HINT), True
        if score < LOST[0] or not clear:
            self.get_logger().warn("no clear place near the pose set by hand (%.2f), ignored" % score)
            return
        if self.known and apart(pose, compose(self.shift, odom), *SAME):
            self.set_known(False, "set by hand to another place")
        self.place(pose, odom)
        self.set_known(True, "set by hand, x %.2f y %.2f (%.2f)" % (*pose[:2], score))

    def compare(self, fix, odom, pose, score):
        """Another place has to fit much better than ours, clearly enough for the search to accept it at once, and that twice in a row."""
        clear = fix.score >= FITS and fix.score - fix.second > CLEAR[0] and fix.through < CLEAR[1]
        better = clear and fix.score > score + CLEAR[0] and apart(fix.pose, pose, *SAME)
        again = better and self.rival and not apart(compose(self.rival[0], between(self.rival[1], odom)), fix.pose, *SAME)
        self.rival = (fix.pose, odom) if better else None
        if again:
            self.set_known(False, "another place fits much better (%.2f, here %.2f)" % (fix.score, score))

    def found(self, fix, odom):
        lead = fix.score - fix.second
        if fix.score < FITS or lead < LIKELY[0] or fix.through > LIKELY[1]:
            self.get_logger().info("searching, not clear yet, driving or turning helps (best %.2f, next %.2f, through walls %.2f)"
                                   % fix[1:], throttle_duration_sec=5.0)
            return
        agrees = any(apart(o, odom, *ELSEWHERE) and not apart(compose(p, between(o, odom)), fix.pose, *SAME) for p, o in self.guesses)
        self.guesses.append((fix.pose, odom))
        if agrees or (lead > CLEAR[0] and fix.through < CLEAR[1]):
            self.place(fix.pose, odom)
            self.set_known(True, "x %.2f y %.2f yaw %.0f deg (best %.2f, next %.2f, through walls %.2f)"
                           % (*fix.pose[:2], math.degrees(fix.pose[2]), *fix[1:]))

    def send(self, stamp):
        t = TransformStamped()
        t.header.stamp = (Time.from_msg(stamp) + Duration(seconds=AHEAD)).to_msg()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y = float(self.shift[0]), float(self.shift[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.shift[2] / 2), math.cos(self.shift[2] / 2)
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = LocateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

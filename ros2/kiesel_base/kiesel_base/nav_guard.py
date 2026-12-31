#!/usr/bin/env python3
# Stands before and behind Nav2:  goal: /goal_pose -> this node -> /nav/goal_pose -> bt_navigator
#                                 commands: collision_monitor -> /cmd_vel_nav_safe -> this node -> /nav/cmd_vel -> base_node
# It passes the commands on only while nothing speaks against it. After every stop it waits for the user: "go" (button A, Continue in
# Foxglove) drives on to the goal, a new goal works too, "cancel" (button B) forgets it. It never continues by itself.
# - The user stops it: LB, "stop" (Foxglove, end of teleop), or there is no connection to the user any more.
# - It is stuck on something the lidar cannot see, like the edge of a carpet or a cable.
# - No scans (/localized is repeated with every usable one: silence means blind), no /odom, or Nav2 is not running. Gaps of the sensors
#   below 1 s only make it wait.
# - It is lifted or does not know where it is: only then the goal is forgotten.
# The collision monitor alone is not enough: without /odom or without echoes in the scan it sees no obstacle and lets everything pass.
# A gentle lift without tilting is not noticed.
# Connection to the user: the controller (/controller_alive from teleop_node or remote_node) or a Foxglove window that gets data. Short
# gaps do not matter. Switch that off with need_user:=false.
# /nav/control_checked comes from teleop_node and remote_node, which drop an old "go". /nav/control and /goal_pose come from Foxglove over
# TCP, which delivers a click after a Wi-Fi gap, however old it is. So for a while after a gap a window may only stop the robot.
# /nav/state says in words what is going on, /nav/goal shows the goal. Without one it is empty, and so is /plan.
# Without this node Nav2 cannot move the robot at all, so a crash here stops it.
import math, re, subprocess, threading, time
from collections import deque
import numpy as np
import rclpy
from scipy.ndimage import distance_transform_edt
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseArray, PoseStamped, Twist, TwistStamped
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

HAND = 1.0                                      # s after the last command of the controller
BLIND = 0.5                                     # s without a usable scan (10 per second)
ALIVE = 5.0                                     # s without a connection to the user: bridges short gaps in the Wi-Fi
ROOM = 0.165                                    # m from the axle to the next wall that the robot needs to turn on the spot
MOVE_GOAL = 0.3                                 # m that a goal may be moved for that
NEAR = 0.3                                      # m, a path that ends closer to the goal leads there (the planner may miss it by 0.2)
STUCK = 8.0                                     # s of driving without getting away from the spot (5 cm or 12 degrees); Nav2 itself tries to
SPOT = 0.05, 0.2                                # get free after 5 s
SLIP = 0.25                                     # m that the wheels report within 2 s, at least twice as much as the robot has moved on the map
NO_ODOM = 0.3                                   # s without /odom (50 per second)
TILT = math.cos(math.radians(12))               # more means lifted; carpet edges stay below 9 degrees (35 min of recorded drives)
LEVEL = 0.005                                   # how fast the normal direction adapts, per reading: about 10 s
PERIOD = 0.05                                   # s between two looks at the sensors
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
GAP = 1.0                                       # s that scans or /odom may be missing before the drive is given up; it stands meanwhile
WAIT = 2.5                                      # s that a "go" waits, e.g. for the end of HAND
NAV2 = 3.5                                      # s without a "yes" of lifecycle_manager, asked every second
FIRST_START, NEXT_START = 8.0, 30.0             # s until Nav2 is brought up, and until the next try. Right after its own start
                                                # lifecycle_manager sometimes missed the answer of a server and then waited for it forever
STALE = 1500                                    # ms without a confirmation from Foxglove
BLINKS = "no usable lidar scans", "no odometry"
FORGET = "lifted", "position unknown"
NOTES = {"stuck": " (stuck, please free me)", "no connection to the user": " (connection was lost)", "navigation is starting": " (navigation was starting)",
         BLINKS[0]: " (lidar was gone)", BLINKS[1]: " (wheel data was gone)"}
WORKING = GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING     # a new goal that comes while it cancels gets lost
ACTIONS = "navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "backup", "drive_on_heading"


def newest(msg):
    """Status of the newest goal in the list"""
    return max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec)).status if msg.status_list else None


class Latest:
    """The newest message of a fast topic, fetched when it is needed. A callback for each of them (150 per second) took 40 % of a core
    of the Jetson, most of it for waking up. So these subscriptions belong to a node that nobody spins."""

    def __init__(self, node, kind, topic):
        self.sub = node.create_subscription(kind, topic, lambda m: None, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def take(self):
        with self.sub.handle:
            got = self.sub.handle.take_message(self.sub.msg_type, False)
        return got[0] if got else None


class NavGuard(Node):
    def __init__(self):
        super().__init__("nav_guard")
        self.localized = False
        self.fresh = self.paused = True             # after a restart nobody knows what Nav2 is doing: block until it has answered a cancel
        self.need_user = self.declare_parameter("need_user", True).value
        self.goal = None                            # the goal to continue with
        self.active = self.failed = self.no_way = False           # Nav2 is working on a goal, has given up, finds no way; paused = waits for the user
        self.go = None                              # when "go" came, as long as it waits
        self.pose = self.room = None                # where the robot is on the map; free places on it, see on_map
        self.path_end = None                        # where the newest path of Nav2 leads
        self.shown, self.shown_at, self.sent = None, 0.0, 0.0
        self.nav2 = self.asked = -math.inf          # when all of Nav2 was active, when it was asked
        self.questions = deque(maxlen=5)
        self.gaps, self.distrust, self.wait = {}, {}, 0.0         # Foxglove window -> start and ms of its gap; -> no trust until; the last of these
        self.lock = threading.Lock()                # for these three
        self.checked = time.monotonic()
        self.foxglove = self.declare_parameter("foxglove_port", 8765).value
        self.hand = self.scan = self.odom = self.alive = self.lifted = self.stuck = -math.inf   # when they last came or happened
        self.place, self.trail = None, deque(maxlen=21)   # odometry now; the last 2 s: (odometry, place on the map)
        self.moving, self.spot = -math.inf, None    # when a command that moves was passed on; (x, y, yaw, time) of the last progress
        self.note = ""                              # why it is paused, for /nav/state
        self.level = None                           # direction of "up" in the axes of the IMU, as usual
        self.reason = None                          # why the commands are blocked at the moment
        self.cancelled, self.since = -math.inf, 0.0
        self.nav2_state = self.create_client(Trigger, "lifecycle_manager/is_active")
        self.nav2_manage = self.create_client(ManageLifecycleNodes, "lifecycle_manager/manage_nodes")
        self.bring_up, self.tried = time.monotonic() + FIRST_START, False
        self.clear = self.create_client(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap")
        self.cancel = [self.create_client(CancelGoal, a + "/_action/cancel_goal") for a in ACTIONS]
        self.pub = self.create_publisher(Twist, "nav/cmd_vel", 1)
        self.state_pub = self.create_publisher(String, "nav/state", LATCHED)
        self.shown_goal_pub = self.create_publisher(PoseArray, "nav/goal", LATCHED)
        self.plan_pub = self.create_publisher(Path, "plan", 1)
        self.goal_pub = self.create_publisher(PoseStamped, "nav/goal_pose", 1)
        self.create_subscription(OccupancyGrid, "map", self.on_map, LATCHED)
        self.create_subscription(Path, "plan", self.on_path, 1)
        self.create_subscription(PoseStamped, "goal_pose", lambda m: self.on_goal(m, self.late()), 1)
        self.create_subscription(PoseStamped, "nav/goal_checked", lambda m: self.on_goal(m, False), 1)
        self.create_subscription(String, "nav/control", lambda m: self.on_control(m.data, self.late()), 10)
        self.create_subscription(String, "nav/control_checked", lambda m: self.on_control(m.data, False), 10)
        self.create_subscription(GoalStatusArray, "navigate_to_pose/_action/status", self.on_status, LATCHED)
        self.create_subscription(GoalStatusArray, "compute_path_to_pose/_action/status", self.on_plan, LATCHED)
        self.create_subscription(Bool, "localized", self.on_localized, LATCHED)
        self.create_subscription(PoseStamped, "robot_pose", self.on_pose, 1)
        self.quiet = rclpy.create_node("nav_guard_sensors")
        self.odometry, self.imu = Latest(self.quiet, Odometry, "odom"), Latest(self.quiet, Imu, "imu/data")
        self.motors = ""                            # what is wrong with them, from base_node, also while somebody drives by hand
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_health, 10)
        self.create_subscription(Empty, "controller_alive", self.on_alive, 1)
        self.create_subscription(TwistStamped, "cmd_vel_checked", self.on_hand, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Twist, "cmd_vel_nav_safe", self.on_nav, 1)
        if self.need_user:
            threading.Thread(target=self.watch_foxglove, daemon=True).start()
        self.create_timer(PERIOD, self.look_around, clock=Clock(clock_type=ClockType.STEADY_TIME))   # it must go on when the system clock is set back

    def on_health(self, msg):
        for s in msg.status:
            if s.name == "kiesel: motors":
                self.motors = "" if s.level == DiagnosticStatus.OK else s.message

    def on_localized(self, msg):
        if msg.data and not self.localized and self.clear.service_is_ready():    # meanwhile the scans were drawn in the wrong place
            self.clear.call_async(ClearEntireCostmap.Request())
            self.get_logger().info("position found, obstacles in the global costmap cleared")
        self.localized, self.scan = msg.data, time.monotonic()
        self.check()

    def on_alive(self, msg):
        self.alive = time.monotonic()

    def watch_foxglove(self):
        while True:
            self.look()
            time.sleep(1)

    def look(self):
        """A Foxglove window counts as connected while it confirms the data of the bridge (the kernel keeps a dead connection for minutes).
        -> the windows that have sent something within the last 0.5 s"""
        try:
            out = subprocess.run(["ss", "-HOtin", "state", "established", "sport = :%d" % self.foxglove], capture_output=True, text=True, timeout=1).stdout
        except (OSError, subprocess.SubprocessError):
            return set()
        with self.lock:
            return self.on_windows(out, time.monotonic())

    def on_windows(self, out, now):
        there, senders = set(), set()
        for line in out.splitlines():
            x = line.split()                        # received and not read, sent and not confirmed, our address, address of the window, details
            if len(x) < 5:
                continue
            ms = lambda name: int((re.search(r"\b%s:(\d+)" % name, line) or [0, 0])[1])     # missing = 0, right now
            window, silent = x[3], ms("lastack")
            there.add(window)
            if ms("lastrcv") < 500:
                senders.add(window)
            if silent < STALE:
                self.alive = now
                gap = self.gaps.pop(window, (0, 0))[1]
                if gap >= STALE:                    # TCP tries again after ever longer pauses, at most 120 s: a click can come as late as the gap was long
                    self.distrust[window] = now + min(gap / 1000, 120) + 3
            elif x[1] != "0":                       # a window that just gets no data has no gap. Silent before the data was sent does not count
                first = self.gaps.get(window, (now, 0))[0]
                self.gaps[window] = first, min(silent, (now - first) * 1000 + 1000)
        for window in set(self.gaps) - there:       # closed, its last click may have come right before
            del self.gaps[window]
            self.distrust[window] = now + 10
        self.distrust = {w: t for w, t in self.distrust.items() if t > now}
        self.wait = max([t - now for w, t in self.distrust.items() if w in there], default=0) + now
        return senders

    def late(self):
        """Could a click that comes now be an old one? Depends on the window it came from; when that is not clear, any doubt counts."""
        senders = self.look()
        doubt = set(self.gaps) | set(self.distrust)
        late = bool(doubt & senders if senders else doubt)
        if late:
            self.get_logger().warn("click from Foxglove ignored, it may be old")
        return late

    def started(self):
        self.sent, self.failed, self.no_way, self.note = time.monotonic(), False, False, ""

    def on_goal(self, msg, late):
        p, frame = msg.pose, msg.header.frame_id
        if frame in ("base_link", "base_footprint") and self.pose:       # set in a view that moves with the robot
            x, y, yaw = self.pose
            c, s, turn = math.cos(yaw), math.sin(yaw), yaw + 2 * math.atan2(p.orientation.z, p.orientation.w)
            p.position.x, p.position.y = x + c * p.position.x - s * p.position.y, y + s * p.position.x + c * p.position.y
            p.orientation.z, p.orientation.w = math.sin(turn / 2), math.cos(turn / 2)
        elif frame != "map":
            self.get_logger().warn("goal in frame %s ignored, it must be on the map" % frame)
            return
        msg.header.frame_id = "map"
        self.with_room(p.position)
        self.pause()                                # Nav2 forgets the old goal first: it would go on driving there while it plans anew
        self.goal, self.go = msg, None if late else time.monotonic()
        self.check()

    def on_map(self, msg):
        i, o = msg.info, msg.info.origin.position
        grid = np.array(msg.data, np.int8).reshape(i.height, i.width)
        away = distance_transform_edt(grid < 50) * i.resolution
        y, x = np.nonzero((away >= ROOM) & (grid == 0))
        self.room = np.c_[o.x + (x + 0.5) * i.resolution, o.y + (y + 0.5) * i.resolution], i.resolution

    def with_room(self, p):
        """Moves a goal a little away from the wall if the robot could not turn there. Too far from any free place: leave it to Nav2."""
        if self.room and len(self.room[0]):
            d = np.hypot(*(self.room[0] - (p.x, p.y)).T)
            k = int(np.argmin(d))
            if self.room[1] < d[k] < MOVE_GOAL:
                p.x, p.y = map(float, self.room[0][k])

    def on_path(self, msg):
        if msg.poses:
            p = msg.poses[-1].pose.position
            self.path_end = p.x, p.y

    def off_goal(self, point):
        g = self.goal and self.goal.pose.position
        return not g or not point or math.hypot(point[0] - g.x, point[1] - g.y) > NEAR

    def on_control(self, word, late):
        if word == "go":
            if self.goal and not late and (self.paused or not self.active):
                self.go = time.monotonic()
        elif word in ("stop", "cancel"):
            self.go = None
            if word == "cancel":
                self.goal = None
            self.pause()
        self.check()

    def pause(self):
        self.note = ""
        if not self.paused:
            self.paused, self.reason = True, None   # stop and cancel now, whatever was the reason before

    def on_status(self, msg):
        self.active = any(s.status in WORKING for s in msg.status_list)
        if msg.status_list and not self.active and not self.paused:   # a cancelled goal is sometimes reported as reached
            last = newest(msg)
            if last == GoalStatus.STATUS_SUCCEEDED and not self.off_goal(self.pose):
                self.goal = None                    # arrived
            self.failed = last in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED)

    def on_plan(self, msg):
        last = newest(msg)
        if last in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED):    # else it is still searching
            self.no_way = last == GoalStatus.STATUS_ABORTED

    def look_around(self):
        odom, imu = self.odometry.take(), self.imu.take()
        if odom:
            self.odom, self.place = time.monotonic(), odom.pose.pose.position
        if imu:
            self.on_imu(imu)
        self.check()

    def on_pose(self, msg):                         # where the robot is on the map, from locate_node, 10 times per second
        if self.place:
            p, q, o = msg.pose.position, msg.pose.orientation, self.place
            self.pose = p.x, p.y, 2 * math.atan2(q.z, q.w)
            self.on_place(*self.pose)
            self.trail.append((o.x, o.y, p.x, p.y))
            f, l = self.trail[0], self.trail[-1]
            wheels, real = math.hypot(l[0] - f[0], l[1] - f[1]), math.hypot(l[2] - f[2], l[3] - f[3])
            if len(self.trail) == 21 and wheels > max(SLIP, 2 * real):
                self.stuck = time.monotonic()

    def on_place(self, x, y, yaw):
        now, s = time.monotonic(), self.spot
        if not s or now - self.moving > 0.5 or math.hypot(x - s[0], y - s[1]) > SPOT[0] or abs(math.remainder(yaw - s[2], 2 * math.pi)) > SPOT[1]:
            self.spot = x, y, yaw, now
        elif now - s[3] > STUCK:
            self.stuck, self.spot = now, None

    def on_imu(self, msg):
        q = msg.orientation
        up = 2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)
        old = self.level or up
        if sum(a * b for a, b in zip(up, old)) < TILT * math.hypot(*old):
            self.lifted = time.monotonic()
        self.level = tuple(b + LEVEL * (a - b) for a, b in zip(up, old))

    def on_hand(self, msg):
        self.hand = time.monotonic()
        if msg.twist.linear.x or msg.twist.angular.z:            # after LB is released it repeats 0 for a moment: a "go" may wait for the end
            self.go = None
        self.pause()
        self.check()

    def why_not(self):
        now = time.monotonic()
        if now - self.lifted < HAND:
            return "lifted"
        if not self.localized:
            return "position unknown"
        if now - self.scan > BLIND:
            return "no usable lidar scans"
        if now - self.odom > NO_ODOM:
            return "no odometry"
        if now - self.stuck < HAND:
            return self.motors or "stuck"           # not earlier: blocked wheels look the same, and Nav2 may still get free
        if self.fresh or now - self.nav2 > NAV2:
            return "navigation is starting"
        if now - self.hand < HAND:
            return "somebody drives by hand"
        if self.need_user and now - self.alive > ALIVE:
            return "no connection to the user"
        if self.paused:
            return "paused"

    def check(self):
        """Blocks and stops when there is a new reason, and keeps cancelling while it lasts."""
        now = time.monotonic()
        if now - self.checked > GAP and not self.paused:          # this program hung, nobody knows what happened meanwhile
            self.pause()
            self.note = " (computer was too slow)"
        self.checked, why = now, self.why_not()
        self.ask_nav2(now)
        if self.go and now - self.go > WAIT:
            self.go = None
        # Nav2 would drop the goal while it is still busy with the cancel. After 1 s do not wait for it any longer, it may have crashed.
        elif self.go and self.goal and (not why or why == "paused") and (not self.active or why and why == self.reason and now - self.since > 1):
            self.go, self.paused, self.path_end = None, False, None
            self.goal.header.stamp = self.get_clock().now().to_msg()
            self.started()
            self.goal_pub.publish(self.goal)
            why = self.why_not()
        if why != self.reason:
            if why:
                self.pub.publish(Twist())
            self.get_logger().info("navigation blocked: " + why if why else "navigation possible")
            self.reason, self.since, self.cancelled = why, now, -math.inf
        if why and not (why in BLINKS and now - min(self.scan, self.odom) < GAP):
            if why != "paused":
                self.paused, self.note = True, " (%s)" % why if why == self.motors else NOTES.get(why, "")
            if why in FORGET:
                self.goal = self.go = None
            # "paused" lasts long: cancel only at first, otherwise it would catch the next goal too. Commands stay blocked anyway.
            if now - self.cancelled > 0.2 and (why != "paused" or now - self.since < 1):
                self.cancelled = now
                for c in self.cancel:               # an empty request means all goals
                    if c.service_is_ready():
                        f = c.call_async(CancelGoal.Request())
                        if c is self.cancel[0] and self.fresh:
                            f.add_done_callback(self.on_cancelled)
        self.show(why, now)

    def show(self, why, now):
        wait = self.wait - now
        if why and why != "paused":
            state = "blocked: " + why
        elif why and self.goal:
            state = "paused%s, A or Continue to go on" % (" (Wi-Fi gap: reload Foxglove or wait %d s to use it)" % math.ceil(wait) if wait > 0 else self.note)
        elif self.active and not why:
            state = "no way to the goal, something blocks it, still trying" if self.no_way else "driving"
        elif self.goal and not why:
            state = "goal received"
            if self.failed or now - self.sent > 3:
                state = ("no way to the goal, something blocks it" if self.no_way else "goal not reached") + ", A or Continue to try again"
        else:
            state = "ready for a goal"
        if state != self.shown or now - self.shown_at > 1:       # again and again: one message can get lost on the way to Foxglove
            self.shown, self.shown_at = state, now
            self.state_pub.publish(String(data=state))
            goal, path = PoseArray(), Path()
            goal.header.frame_id = path.header.frame_id = "map"
            if self.goal:
                goal.header.frame_id = self.goal.header.frame_id
                goal.poses = [self.goal.pose] * 2                # twice: Foxglove colors a list from start to end and divides by its length - 1
            else:
                self.plan_pub.publish(path)                      # Foxglove would show the last path forever
            self.shown_goal_pub.publish(goal)

    def ask_nav2(self, now):
        """Is all of Nav2 running? Brings it up if not, also again after something went wrong."""
        if now - self.asked < 1:
            return
        if now - self.nav2 < NAV2:
            self.bring_up = now + NEXT_START        # first of all lifecycle_manager tries it itself when a program has died
        elif now > self.bring_up and self.nav2_manage.service_is_ready():
            self.get_logger().info("bringing Nav2 up")
            self.bring_up = now + NEXT_START
            command = ManageLifecycleNodes.Request.RESET if self.tried else ManageLifecycleNodes.Request.STARTUP
            self.tried = True
            answer = self.nav2_manage.call_async(ManageLifecycleNodes.Request(command=command))
            if command == ManageLifecycleNodes.Request.RESET:
                answer.add_done_callback(lambda f: self.nav2_manage.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)))
        self.asked = now
        if len(self.questions) == self.questions.maxlen:
            self.nav2_state.remove_pending_request(self.questions[0])     # does nothing when it was answered
        if self.nav2_state.service_is_ready():
            self.questions.append(self.nav2_state.call_async(Trigger.Request()))
            self.questions[-1].add_done_callback(self.on_nav2)

    def on_nav2(self, future):
        if future.result() and future.result().success:
            self.nav2 = time.monotonic()
        else:
            self.nav2, self.active = -math.inf, False

    def on_cancelled(self, future):
        self.fresh = False

    def on_nav(self, msg):
        self.check()
        if not self.reason:
            if msg.linear.x > 0 and (self.no_way or self.off_goal(self.path_end)):
                msg = Twist()                       # Nav2 goes on along the old path while it finds no new one. Backing up and turning stay
                                                    # possible, that is how it gets free
            if abs(msg.linear.x) > 0.02 or abs(msg.angular.z) > 0.1:
                self.moving = time.monotonic()
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = NavGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

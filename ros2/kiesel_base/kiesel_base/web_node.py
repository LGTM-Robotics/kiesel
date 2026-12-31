#!/usr/bin/env python3
# Web page for a phone or any browser: map, goals, driving by hand, live picture (web_video_node.py). Open http://<robot>:8080
# The page (web/index.html) knows nothing about ROS, it only talks JSON over a WebSocket with this node:
#   robot -> page, 20 per second:  {"t": time, "state": text, "known": bool, "pose": [x, y, yaw], "goal": [x, y, yaw] or null}
#            when it changes:      {"map": {"id", "x", "y", "w", "h"}} (m; the image is /map.png), {"path": [[x, y], ...]}, {"note": text},
#            {"health": [[part, 0 = OK, 1 = warning, 2 = error or 3 = silent, text], ...]}, {"got": number of the "stop" or "cancel"}
#            if the page wants it, with "around": {"scans": [{"at": [x, y], "from", "step" (rad), "r": [cm, ...], "reach": cm, "color"}, ...]}. What the sensors saw, as seen from
#                                   the pose; r: 0 = nothing, -1 = no idea
#   page -> robot, for every "t":  {"t": the same time, "around": true if it wants that}
#            when a button is hit: {"t": newest time, "do": "stop", "go", "cancel" or "goal", "goal": [x, y, yaw]}
#                                  or "do": "here" with "goal": the robot is there, in whatever direction
#                                  "stop" and "cancel" are repeated until the robot has got them. "page" (random) and "n" (1, 2, ...) tell repeats and
#                                  late copies from a dead connection apart from a new one
#            while driving by hand, for every "t": {"t": the same time, "do": "drive", "v": m/s, "w": rad/s}
# Wi-Fi can hold data back for seconds. The page returns the robot's own time, so an old "goal" or "go" is seen and does not count.
# "stop" and "cancel" always do. A "drive" goes on to base_node with its time, which ignores it after 0.3 s. As long as fresh answers come, somebody is connected (/controller_alive); without them nav_guard stops.
# There is no password: everybody in the network can drive. What another web site sends through the browser of
# somebody in the network is refused.
import asyncio, bisect, io, ipaddress, json, math, os, socket, threading, time, traceback
from collections import deque
from urllib.parse import urlsplit
import numpy as np
import rclpy
from aiohttp import WSMsgType, web
from diagnostic_msgs.msg import DiagnosticArray
from PIL import Image
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String
from tf2_msgs.msg import TFMessage
from kiesel_base.locate import between, compose

PERIOD = 0.05                                   # s between two messages to the page
BEHIND = 1.0                                    # s, a page that is so far behind with its answers gets nothing new: no queue of old data
OLD = 1.0                                       # s, an older "goal" or "go" does not count
NAMES = {"zed": "Camera", "lifecycle_manager": "Navigation"}     # who reports on /diagnostics -> what the page calls it, if not as it does itself
SILENT = 5.0                                    # s, a part that reports nothing for so long
NO_STATE = 5.0                                  # s without /nav/state (nav_guard repeats it every second): navigation is not running
ALIVE = 1.5                                     # s, an answer that is not older shows that somebody is there
MAX_SPEED, MAX_TURN = 0.3, 1.2                  # m/s, rad/s: slower than with the controller, a thumb on glass is not precise
WATCH = 3.0                                     # s after the last wish of a page for "around" until nobody listens to the sensors any more
LATE = 0.3                                      # s, like max_cmd_age of base_node: an older "drive" must not pause a drive to a goal either
SENSORS = {                                     # what the map view shows: LaserScan topic -> (m that it shows at most, color of its dots).
    "scan_deskewed": (4.0, "#eef1f4"),          # One more sensor is one more line, the page needs no change
}
WAIT = 0.15                                     # s: the map view shows the robot as it was so long ago. Until then wheels and lidar have reported
LAG = 0.25                                      # s: a slower sensor may be so much behind. It is drawn where it was on the map when it looked
BEAMS = 180                                     # directions of a sensor that a page gets at most
HOME = "", ".local", ".lan", ".home.arpa", ".fritz.box"     # what routers add to the host name of the robot
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
COLORS = {"free": (236, 239, 242, 255), "wall": (44, 52, 62, 255), "unknown": (0, 0, 0, 0)}


def flat(pose, digits=3):
    p, q = pose.position, pose.orientation
    return [round(p.x, digits), round(p.y, digits), round(2 * math.atan2(q.z, q.w), digits)]


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def short(pose):
    """numpy -> what a page gets"""
    return [round(float(pose[0]), 3), round(float(pose[1]), 3), round(math.remainder(float(pose[2]), 2 * math.pi), 4)]


def at(odom, t):
    """Pose from the wheels at the time t (s). odom: [(time, pose), ...]"""
    i = min(max(bisect.bisect(odom, t, key=lambda o: o[0]), 1), len(odom) - 1)
    (t0, a), (t1, b) = odom[i - 1], odom[i]
    step = b - a
    step[2] = math.remainder(step[2], 2 * math.pi)
    return a + step * min(max((t - t0) / max(t1 - t0, 1e-6), 0.0), 1.0)


def no_scans():
    return {topic: deque(maxlen=10) for topic in SENSORS}


class WebNode(Node):
    def __init__(self):
        super().__init__("web_node")
        self.port = self.declare_parameter("port", 8080).value
        self.map, self.image, self.path = None, b"", []
        self.pose = self.goal = None
        self.parts, self.health = {}, []            # name -> (level, text, when) from /diagnostics; the same for the page
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_health, 10)
        self.create_timer(0.5, self.sort_health, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.state, self.state_at, self.known = "", -math.inf, False
        self.viewers = {}                           # open pages that want "around" -> when they last said so
        self.words = {}                             # page -> number of its newest "stop" or "cancel"
        self.create_subscription(OccupancyGrid, "map", self.on_map, LATCHED)
        self.create_subscription(PoseStamped, "robot_pose", self.on_pose, 1)
        self.create_subscription(Bool, "localized", lambda m: setattr(self, "known", m.data), LATCHED)
        self.create_subscription(String, "nav/state", self.on_state, LATCHED)
        self.create_subscription(PoseArray, "nav/goal", lambda m: setattr(self, "goal", flat(m.poses[0]) if m.poses else None), LATCHED)
        self.create_subscription(Path, "plan", self.on_path, 1)
        self.scans, self.wanted, self.sensors = no_scans(), -math.inf, []
        self.mounts = {}                            # frame -> (x, y, yaw) on the robot
        self.odom, self.shift = deque(maxlen=150), None     # (time, pose) from the wheels, the newest last; map -> odom
        self.create_subscription(TFMessage, "/tf_static", self.on_static, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.2, self.listen, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.alive_pub = self.create_publisher(Empty, "controller_alive", 1)            # these three: for nav_guard
        self.control_pub = self.create_publisher(String, "nav/control_checked", 10)
        self.drive_pub = self.create_publisher(TwistStamped, "cmd_vel_checked", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.goal_pub = self.create_publisher(PoseStamped, "nav/goal_checked", 1)
        self.here_pub = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)                     # for locate_node

    def on_map(self, msg):
        i, o = msg.info, msg.info.origin.position
        grid = np.array(msg.data, np.int8).reshape(i.height, i.width)
        y, x = np.nonzero((grid >= 0).any(1))[0], np.nonzero((grid >= 0).any(0))[0]     # rows and columns with something known
        if not len(x):
            return
        grid = grid[y[0]:y[-1] + 1, x[0]:x[-1] + 1][::-1]                               # first row of an image = top
        rgba = np.zeros((*grid.shape, 4), np.uint8)
        rgba[grid < 0], rgba[(grid >= 0) & (grid < 50)], rgba[grid >= 50] = COLORS["unknown"], COLORS["free"], COLORS["wall"]
        png = io.BytesIO()
        Image.fromarray(rgba).save(png, "PNG")
        self.image = png.getvalue()
        self.map = {"id": time.monotonic_ns(), "x": o.x + x[0] * i.resolution, "y": o.y + y[0] * i.resolution,
                    "w": (x[-1] + 1 - x[0]) * i.resolution, "h": (y[-1] + 1 - y[0]) * i.resolution}

    def on_health(self, msg):
        for s in msg.status:
            who, _, part = s.name.rpartition(": ")
            self.parts[NAMES.get(who, part)] = s.level[0], s.message, time.monotonic()
        self.sort_health()

    def sort_health(self):
        now = time.monotonic()
        health = [[name[:1].upper() + name[1:], *((3, "no report") if now - at > SILENT else (level, text))]
                  for name, (level, text, at) in sorted(self.parts.items(), key=lambda p: p[0].lower())]
        if health != self.health:
            self.health = health                    # a new list only after a change: that is how the pages notice it

    def on_static(self, msg):
        for t in msg.transforms:                    # base_link is above base_footprint, with the same axes
            if t.header.frame_id in ("base_link", "base_footprint"):
                self.mounts[t.child_frame_id] = tuple(flat(type("Pose", (), {"position": t.transform.translation, "orientation": t.transform.rotation})))

    def listen(self):
        """To the sensors only while a page shows them."""
        wanted = time.monotonic() - self.wanted < WATCH
        if wanted and not self.sensors:
            fast = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.sensors = [*(self.create_subscription(LaserScan, t, lambda m, t=t: self.on_scan(t, m), fast) for t in SENSORS),
                            self.create_subscription(Odometry, "odom", lambda m: self.odom.append((seconds(m.header.stamp), np.array(flat(m.pose.pose, 5)))), fast)]
        elif not wanted and self.sensors:
            for s in self.sensors:
                self.destroy_subscription(s)
            self.sensors, self.scans, self.shift = [], no_scans(), None
            self.odom = deque(maxlen=150)

    def on_scan(self, topic, msg):
        mount = self.mounts.get(msg.header.frame_id)
        if not mount:
            return
        r = np.array(msg.ranges, np.float32)
        cm = np.where(np.isnan(r), -1, np.where(np.isfinite(r) & (r < 10), r * 100, 0)).astype(int)
        start, step = msg.angle_min + mount[2], msg.angle_increment
        if len(r) > BEAMS:                          # fewer: the nearest of every group
            group = np.arange(len(r)) * BEAMS // len(r)
            near = np.full(BEAMS, 10 ** 6)
            np.minimum.at(near, group[cm > 0], cm[cm > 0])
            blind = np.zeros(BEAMS, bool)
            blind[group[cm < 0]] = True
            cm, start, step = np.where(near < 10 ** 6, near, np.where(blind, -1, 0)), start + step * len(r) / BEAMS / 2, step * len(r) / BEAMS
        self.scans[topic].append((seconds(msg.header.stamp), (mount[0], mount[1], start), {"step": round(step, 5), "r": cm.tolist()}))

    def on_pose(self, msg):
        self.pose = flat(msg.pose)
        if self.odom:
            self.shift = compose(np.array(flat(msg.pose, 5)), between(at(list(self.odom), seconds(msg.header.stamp)), np.zeros(3)))

    def on_state(self, msg):
        self.state, self.state_at = msg.data, time.monotonic()

    def navigation(self):
        return time.monotonic() - self.state_at < NO_STATE

    def on_path(self, msg):
        step = max(1, len(msg.poses) // 200)
        self.path = [flat(p.pose)[:2] for p in msg.poses[::step] + msg.poses[-1:]]

    def look(self):
        """Pose WAIT ago, and what the sensors have seen around it. None waits for another one: a sensor that is silent is left out."""
        odom, shift = list(self.odom), self.shift   # the other thread goes on adding
        if not odom:
            return self.pose, None
        then, around = self.get_clock().now().nanoseconds * 1e-9 - WAIT, {"scans": []}
        here = at(odom, then)
        for topic, (reach, color) in SENSORS.items():
            t, mount, scan = min(list(self.scans[topic]), key=lambda s: abs(s[0] - then), default=(-math.inf, None, None))
            if abs(t - then) < LAG:
                x, y, a = between(here, compose(at(odom, t), np.array(mount)))
                around["scans"].append({"at": [round(x, 3), round(y, 3)], "from": round(a, 4), **scan, "reach": reach * 100, "color": color})
        return short(compose(shift, here)) if shift is not None else self.pose, around if any(around.values()) else None

    def status(self, look):
        pose, around = self.look() if look else (self.pose, None)
        status = {"t": int(time.monotonic() * 1000) / 1000, "state": self.state if self.navigation() else "no navigation", "known": self.known, "pose": pose, "goal": self.goal}
        return {**status, "around": around} if around else status

    def do(self, msg, sender):
        """A message of the page. -> text for the user, if it did not work"""
        age = time.monotonic() - float(msg["t"])
        if 0 <= age < ALIVE:
            self.alive_pub.publish(Empty())
            if msg.get("around"):
                self.wanted = time.monotonic()
                self.viewers[sender] = self.wanted
        what = msg.get("do")
        if what in ("stop", "cancel"):
            page, n = str(msg.get("page")), int(msg.get("n", 0))
            if not n or n > self.words.get(page, 0):
                self.words.pop(page, None)
                self.words[page] = n
                if len(self.words) > 100:
                    del self.words[next(iter(self.words))]      # the page that has been quiet for longest
                self.control_pub.publish(String(data=what))
        elif what == "drive" and 0 <= age < LATE:
            v, w = float(msg["v"]), float(msg["w"])
            if math.isfinite(v) and math.isfinite(w):
                m = TwistStamped()
                m.header.stamp.sec, m.header.stamp.nanosec = divmod(round(float(msg["t"]) * 1e9), 10 ** 9)
                m.header.frame_id = sender          # base_node lets only one drive at a time, and the controller always goes first
                m.twist.linear.x, m.twist.angular.z = max(-MAX_SPEED, min(MAX_SPEED, v)), max(-MAX_TURN, min(MAX_TURN, w))
                self.drive_pub.publish(m)
        elif what in ("go", "goal", "here"):
            if not 0 <= age < OLD:                  # < 0: from before a restart of the robot
                return "The Wi-Fi was too slow, please try again."
            if what in ("go", "goal") and not self.navigation():
                return "Navigation is not running."
            if what == "go":
                self.control_pub.publish(String(data=what))
                return
            x, y, yaw = map(float, msg["goal"])
            m = self.map
            if not m or not all(map(math.isfinite, (x, y, yaw))) or not (0 <= x - m["x"] <= m["w"] and 0 <= y - m["y"] <= m["h"]):
                return "This goal is not on the map."
            goal = PoseStamped()
            goal.header.frame_id, goal.header.stamp = "map", self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y = x, y
            goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            if what == "here" and self.known:
                return "Kiesel has found itself meanwhile."
            if what == "here":
                here = PoseWithCovarianceStamped(header=goal.header)
                here.pose.pose, here.pose.covariance[0], here.pose.covariance[7], here.pose.covariance[35] = goal.pose, 0.25, 0.25, 10.0     # any direction
                self.here_pub.publish(here)
                return "Looking there. If it still asks, move or turn Kiesel a little and tap again."
            self.goal_pub.publish(goal)


def ours(host):
    """Is this an address or a name of this robot?"""
    try:
        return bool(ipaddress.ip_address(host))
    except ValueError:
        return host in ["localhost", *(socket.gethostname().lower().split(".")[0] + end for end in HOME)]


@web.middleware
async def only_ours(request, handler):
    """Another web site can let its own name lead to the robot. The browser then takes the robot for that site, but still says which name it asked for."""
    try:
        good = ours((urlsplit("//" + request.host).hostname or "").rstrip("."))
    except ValueError:
        good = False
    if not good:
        raise web.HTTPForbidden(text="Please open this page with the address or the host name of the robot.")
    return await handler(request)


async def talk(node, request):
    """One open page."""
    origin = request.headers.get("Origin")
    if origin and urlsplit(origin).netloc != request.host:      # another web site in the same browser
        raise web.HTTPForbidden()
    ws = web.WebSocketResponse(heartbeat=5, max_msg_size=4096)
    await ws.prepare(request)
    sender = "web:%s:%d" % request.transport.get_extra_info("peername")[:2]
    told = answered = time.monotonic()              # time in the newest message to the page, and in its newest answer

    async def tell():
        nonlocal told
        sent = {"map": None, "path": None, "health": None}
        while not ws.closed:
            if told - answered < BEHIND:
                for name in sent:
                    value = getattr(node, name)
                    if value is not sent[name] and value is not None:
                        await ws.send_json({name: value})
                        sent[name] = value
                status = node.status(time.monotonic() - node.viewers.get(sender, -math.inf) < ALIVE)
                told = status["t"]
                await ws.send_json(status)
            await asyncio.sleep(PERIOD)

    task = asyncio.create_task(tell())
    node.get_logger().info("%s is there" % request.remote)
    try:
        async for m in ws:
            if m.type != WSMsgType.TEXT:
                continue
            try:
                msg = json.loads(m.data)
                answered = max(answered, min(float(msg["t"]), time.monotonic()))
                note = node.do(msg, sender)
            except (ValueError, KeyError, TypeError) as e:       # whatever somebody sends: go on
                node.get_logger().warn("message ignored: %r" % e, throttle_duration_sec=5.0)
                continue
            if note:
                await ws.send_json({"note": note})
            if msg.get("do") in ("stop", "cancel"):
                await ws.send_json({"got": msg.get("n")})
    except ConnectionError:
        pass
    finally:
        task.cancel()
        node.viewers.pop(sender, None)
        node.get_logger().info("%s is gone" % request.remote)
    return ws


def spin(node):
    """The ROS part, in a thread. An error there ends the whole program, so that it is started again."""
    try:
        rclpy.spin(node)
    except Exception:
        if rclpy.ok():
            traceback.print_exc()
            os._exit(1)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)      # aiohttp ends the program on Ctrl+C
    node = WebNode()
    ros = threading.Thread(target=spin, args=(node,), daemon=True)
    ros.start()
    folder = os.path.join(get_package_share_directory("kiesel_base"), "web")
    page = os.path.join(folder, "index.html")
    fresh = {"Cache-Control": "no-cache"}

    async def index(request):
        return web.FileResponse(page, headers=fresh)

    async def image(request):
        return web.Response(body=node.image, content_type="image/png", headers=fresh)

    async def icon(request):
        return web.FileResponse(os.path.join(folder, request.path[1:]), headers=fresh)

    async def socket(request):
        return await talk(node, request)

    app = web.Application(middlewares=[only_ours])
    app.add_routes([web.get("/", index), web.get("/map.png", image), web.get("/icon.svg", icon), web.get("/icon.png", icon), web.get("/ws", socket)])
    node.get_logger().info("web page on port %d" % node.port)
    web.run_app(app, port=node.port, print=None, access_log=None, shutdown_timeout=1)
    rclpy.shutdown()
    ros.join(1)


if __name__ == "__main__":
    main()

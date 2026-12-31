# Finds the robot in a known map from a single lidar scan, without a start pose. Plain numpy, no ROS (used by locate_node.py).
# The scan is compared with the whole map: at a pose that fits, its points lie on walls. The distance of every map cell to the
# next wall is computed once, so rating a pose only means looking up 60 to 300 numbers.
# search(): all free places in 5 degree steps with a tolerant rating, then the best ones are refined; the winner counts only
# if it is clearly better than every other place (see locate_node.py).
# Poses are arrays (x, y, yaw), scans arrays of points (x, y) in the robot frame.
import math
from collections import namedtuple
import numpy as np
from scipy.ndimage import distance_transform_edt

SHARP, WIDE = 0.08, 0.2                         # m, tolerance of the final rating and of the first search
CLEARANCE = 0.12                                # m, the robot cannot be closer to a wall than this
STEP, TURN = 0.15, math.radians(5)              # grid of the first search

# score 0..1: share of the scan on walls; second: best score of any other place; through: share of the beams that would have
# to pass through a wall of the map, a sign of a place that only looks similar
COARSE = ((0.15, 0.05, 0.12, 0.04), (0.04, 0.02, 0.03, 0.01), (0.015, 0.0075, 0.01, 0.005))   # refine(): from the search grid
HINT = ((0.5, 0.1, 0.52, 0.087),) + COARSE                                                     # refine(): from a click on the map
FINE = ((0.06, 0.03, 0.06, 0.02), (0.015, 0.0075, 0.01, 0.005))                                 # refine(): from scan to scan

Fix = namedtuple("Fix", "pose score second through")


def compose(a, b):
    """Pose b, given relative to pose a, in the frame of a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def between(a, b):
    """Pose b as seen from pose a."""
    dx, dy, c, s = b[0] - a[0], b[1] - a[1], math.cos(a[2]), math.sin(a[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]])


def apart(a, b, dist, angle):
    """Are the poses further apart than dist (m) or angle (rad)?"""
    return math.hypot(a[0] - b[0], a[1] - b[1]) > dist or abs(math.remainder(a[2] - b[2], 2 * math.pi)) > angle


class Locator:
    def __init__(self, grid, resolution, x0, y0):
        """grid: rows of cells like nav_msgs/OccupancyGrid (-1 unknown, 0 free ... 100 wall); x0, y0: its corner in the map"""
        self.res, self.x0, self.y0, (self.h, self.w) = resolution, x0, y0, grid.shape
        dist = distance_transform_edt(grid < 50) * resolution
        rate = lambda sigma: np.pad(np.exp(-(dist / sigma) ** 2 / 2).astype(np.float32), 1)   # border of zeros: outside the map
        self.sharp, self.wide = rate(SHARP), rate(WIDE)
        self.wall = np.pad(grid >= 50, 1)
        n = max(1, round(STEP / resolution))
        i, j = np.nonzero((grid == 0) & (dist > CLEARANCE))
        keep = (i % n == 0) & (j % n == 0)
        self.places = np.c_[x0 + (j[keep] + 0.5) * resolution, y0 + (i[keep] + 0.5) * resolution]
        block = (self.places // 0.5).astype(int) @ (1, 100000)   # sorted into squares of 0.5 m
        order = np.argsort(block, kind="stable")
        self.places, block = self.places[order], block[order]
        self.blocks = np.r_[0, np.nonzero(np.diff(block))[0] + 1, len(block)]

    def look(self, field, x, y):
        i = np.clip(((y - self.y0) / self.res).astype(np.int32) + 1, 0, self.h + 1)
        j = np.clip(((x - self.x0) / self.res).astype(np.int32) + 1, 0, self.w + 1)
        return field[i, j]

    def rate(self, points, poses, field=None):
        """Mean rating of the scan at each of the poses (n x 3)."""
        c, s = np.cos(poses[:, 2:]), np.sin(poses[:, 2:])
        return self.look(self.sharp if field is None else field, poses[:, :1] + c * points[:, 0] - s * points[:, 1],
                         poses[:, 1:2] + s * points[:, 0] + c * points[:, 1]).mean(1)

    def refine(self, points, pose, steps=COARSE):
        """Best pose near the given one -> (pose, score). steps: (reach, grid) in m, (reach, grid) in rad."""
        for k, (r, dr, a, da) in enumerate(steps):
            u, v = np.arange(-r, r + 1e-9, dr), np.arange(-a, a + 1e-9, da)
            near = np.array(np.meshgrid(u, u, v, indexing="ij")).reshape(3, -1).T + pose
            rating = self.rate(points, near, self.wide if k < len(steps) - 2 else None)   # tolerant until it is close
            pose = near[np.argmax(rating)]
        return pose, float(self.rate(points, pose[None])[0])

    def around(self, points, x, y, reach=1.0, candidates=8):
        """Best pose within reach (m) of a place on the map, in any direction -> Fix"""
        u, yaw = np.arange(-reach, reach + 1e-9, 0.1), np.arange(0, 2 * math.pi, 0.087)
        poses = np.array(np.meshgrid(x + u, y + u, yaw, indexing="ij")).reshape(3, -1).T
        tries = []
        for pose in poses[np.argsort(-self.rate(thin(points, 60), poses, self.wide))[:3000]]:
            if all(apart(pose, t, 0.3, 0.4) for t in tries):
                tries.append(pose)
                if len(tries) == candidates:
                    break
        found = sorted((self.refine(points, t) for t in tries), key=lambda r: -r[1])
        pose, score = found[0]
        return Fix(pose, score, next((s for p, s in found if apart(p, pose, 0.25, 0.3)), 0.0), self.through(points, pose))

    def through(self, points, pose):
        """Share of the beams that cross a wall on their way (the last 0.3 m before the point do not count)."""
        few = thin(points, 100)
        length = np.hypot(few[:, 0], few[:, 1])
        k = np.arange(0.2, 8.0, 0.04)
        x, y = few[:, :1] / length[:, None] * k, few[:, 1:] / length[:, None] * k
        c, s = math.cos(pose[2]), math.sin(pose[2])
        hit = self.look(self.wall, pose[0] + c * x - s * y, pose[1] + s * x + c * y) & (k < length[:, None] - 0.3)
        return float(hit.any(1).mean())

    def search(self, points, candidates=30, per_place=3):
        """The best pose on the whole map -> Fix"""
        few, found = thin(points, 60), []
        for yaw in np.arange(0, 2 * math.pi, TURN):
            c, s = math.cos(yaw), math.sin(yaw)
            x, y = c * few[:, 0] - s * few[:, 1], s * few[:, 0] + c * few[:, 1]
            rating = self.look(self.wide, self.places[:, :1] + x, self.places[:, 1:] + y).mean(1)
            for b in np.argsort(-np.maximum.reduceat(rating, self.blocks[:-1]))[:6]:     # the best ones from different corners of the
                k = self.blocks[b] + np.argmax(rating[self.blocks[b]:self.blocks[b + 1]])    # map, or neighbors of one hide a rival
                found.append((rating[k], *self.places[k], yaw))
        found.sort(reverse=True)
        places, centers = [], np.empty((0, 3))      # the same for neighboring headings
        for f in found:
            d = centers - f[1:]
            same = np.nonzero((np.hypot(d[:, 0], d[:, 1]) <= 0.5) & (np.abs((d[:, 2] + math.pi) % (2 * math.pi) - math.pi) <= 0.4))[0]
            if not len(same):
                places.append([f[1:]])
                centers = np.vstack((centers, f[1:]))
            elif len(places[same[0]]) < per_place:
                places[same[0]].append(f[1:])
        tries = [f for p in places[:5] for f in p] + [p[0] for p in places[5:]]
        points = thin(points, 200)
        best = [self.refine(points, np.array(f)) for f in tries[:candidates]]
        pose, score = max(best, key=lambda b: b[1])
        return Fix(pose, score, max([s for p, s in best if apart(p, pose, 0.5, 0.4)], default=0.0), self.through(points, pose))


def load_map(path):
    """Reads path.yaml + path.pgm as written by save_map or nav2's map_saver -> (grid, resolution, x0, y0)"""
    meta = dict(line.split(":", 1) for line in open(path + ".yaml") if ":" in line)
    with open(path + ".pgm", "rb") as f:
        head = []
        while len(head) < 4:                        # "P5", width, height, 255; map_saver adds a comment
            line = f.readline()
            if not line:
                raise ValueError("%s.pgm is empty or cut off" % path)
            head += line.split(b"#")[0].split()
        image = np.frombuffer(f.read(), np.uint8).reshape(int(head[2]), int(head[1]))[::-1]
    x0, y0 = [float(v) for v in meta["origin"].strip(" []\n").split(",")[:2]]
    return np.where(image < 90, 100, np.where(image > 250, 0, -1)).astype(np.int8), float(meta["resolution"]), x0, y0


def thin(points, n):
    return points if len(points) <= n else points[np.linspace(0, len(points) - 1, n).astype(int)]

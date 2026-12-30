#!/usr/bin/env python3
# Saves the current map while SLAM is running:  ros2 run kiesel_base save_map ~/maps/flat   -> flat.yaml + flat.pgm (also for Nav2)
import os, sys, time
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import OccupancyGrid


def write(path, data):
    """All or nothing, also when the robot is switched off right afterwards"""
    with open(path + ".tmp", "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(path + ".tmp", path)


def main():
    if len(sys.argv) < 2:
        sys.exit("usage: ros2 run kiesel_base save_map <path without extension>")
    path = os.path.abspath(os.path.expanduser(sys.argv[1]))
    if os.path.exists(path + ".pgm"):
        sys.exit("%s.pgm exists already, nothing saved" % path)
    rclpy.init()
    node, got = rclpy.create_node("save_map"), []
    # Not latched on purpose: slam_toolbox renews the map (every 5 s) only while somebody listens, the latched one can be old.
    node.create_subscription(OccupancyGrid, "map", got.append, QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
    end = time.monotonic() + 30
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not got:
        sys.exit("no new map on /map: is SLAM running (slam:=true, without map:=)?")
    m, i = got[-1], got[-1].info
    grid = np.array(m.data, dtype=np.int16).reshape(i.height, i.width)
    image = np.where(grid < 0, 205, np.where(grid >= 50, 0, 254)).astype(np.uint8)[::-1]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    text = ("image: %s.pgm\nmode: trinary\nresolution: %.4f\norigin: [%.4f, %.4f, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
            % (os.path.basename(path), i.resolution, i.origin.position.x, i.origin.position.y))
    write(path + ".pgm", b"P5\n%d %d\n255\n" % (i.width, i.height) + image.tobytes())
    write(path + ".yaml", text.encode())
    print("saved %s.pgm and .yaml: %.1f x %.1f m, %.0f m² known" % (path, i.width * i.resolution, i.height * i.resolution, (grid >= 0).sum() * i.resolution ** 2))


if __name__ == "__main__":
    main()

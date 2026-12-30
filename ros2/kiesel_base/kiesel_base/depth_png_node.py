#!/usr/bin/env python3
# Compresses the depth image without loss for recordings: depth (32FC1 in m or 16UC1 in mm) -> PNG with 16 bits in mm, in the format of
# image_transport's compressedDepth, so every ROS tool can read it (base topic without /compressedDepth).
# About 0.4 MB per image, and PNG takes 50 ms on the CPU, hence only 10 per second. Works only while somebody listens.
import io
import numpy as np
from PIL import Image as Picture
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


class DepthPngNode(Node):
    def __init__(self):
        super().__init__("depth_png_node")
        self.period = 1 / self.declare_parameter("rate", 10.0).value   # s between two images
        self.pub = self.create_publisher(CompressedImage, "depth/compressedDepth", 10)
        self.sub, self.next = None, 0.0
        self.create_timer(0.5, self.check)

    def check(self):
        wanted = self.pub.get_subscription_count() > 0
        if wanted and not self.sub:
            self.sub = self.create_subscription(Image, "image", self.on_image, 1)
        elif not wanted and self.sub:
            self.destroy_subscription(self.sub)
            self.sub = None

    def on_image(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.next - 1 < t < self.next - 0.01:    # not yet (further back: the clock was set)
            return
        self.next = (self.next if abs(t - self.next) < self.period else t) + self.period
        if msg.encoding == "32FC1":
            depth = np.nan_to_num(np.frombuffer(msg.data, np.float32) * 1000, nan=0.0, posinf=0.0, neginf=0.0)
            depth = depth.clip(0, 65535).round().astype(np.uint16)   # 0 = no depth
        else:
            depth = np.frombuffer(msg.data, np.uint16)
        png = io.BytesIO()
        Picture.fromarray(depth.reshape(msg.height, msg.width)).save(png, "PNG", compress_level=1)
        self.pub.publish(CompressedImage(header=msg.header, format="16UC1; compressedDepth png", data=bytes(12) + png.getvalue()))


def main():
    rclpy.init()
    node = DepthPngNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

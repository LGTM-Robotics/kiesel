#!/usr/bin/env python3
# Compresses camera images to AV1 with the video chip of the Jetson, for recordings and for watching over Wi-Fi:
# image (sensor_msgs/Image) -> video (foxglove_msgs/CompressedVideo, plays in Foxglove).
# AV1 is an open format without patent fees, newer than H.265, and every current browser plays it. codec:=h264 or h265 for other
# programs; Foxglove on Linux shows H.265 only with a suitable graphics card.
# 1280x720 at 30 fps needs about 0.7 MB/s instead of 110. Works only while somebody listens to the video, e.g. record.sh.
import time
import gi
gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import Gst, GstApp
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from foxglove_msgs.msg import CompressedVideo

WAITING = 10                                    # images in the video chip at once; more are skipped, each takes 3.7 MB
STUCK = 2.0                                     # s without any video although images are waiting: start again
FORMATS = {"bgra8": "BGRx", "rgba8": "RGBx"}        # ROS encoding -> name in GStreamer
# codec -> encoder, parser and format of the output: one message per image, everything to start decoding at every full image (1 per s)
CODECS = {
    "av1": "nvv4l2av1enc bitrate=%d {} ! av1parse ! video/x-av1,stream-format=obu-stream,alignment=tu",
    "h264": "nvv4l2h264enc bitrate=%d {} insert-sps-pps=true ! h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au",
    "h265": "nvv4l2h265enc bitrate=%d {} insert-sps-pps=true ! h265parse config-interval=-1 ! video/x-h265,stream-format=byte-stream,alignment=au",
}
PIPELINE = ("appsrc name=source is-live=true format=time caps=video/x-raw,format=%s,width=%d,height=%d,framerate=30/1 ! nvvidconv"
            " ! video/x-raw(memory:NVMM),format=NV12 ! {} ! appsink name=sink emit-signals=true sync=false")


class VideoNode(Node):
    def __init__(self):
        super().__init__("video_node")
        self.codec = self.declare_parameter("codec", "av1").value
        self.bitrate = self.declare_parameter("bitrate", 5000000).value   # bit/s
        self.encoder = CODECS[self.codec].format("iframeinterval=30 idrinterval=30 maxperf-enable=true")
        self.pub = self.create_publisher(CompressedVideo, "video", 30)
        self.sub = self.pipeline = None
        self.headers = {}                           # time in the pipeline -> header of the image
        self.start_info = b""
        self.create_timer(0.5, self.check)

    def check(self):
        wanted = self.pub.get_subscription_count() > 0
        if wanted and not self.sub:
            self.sub = self.create_subscription(Image, "image", self.on_image, 5)
        elif not wanted and self.sub:
            self.destroy_subscription(self.sub)
            self.sub = None
            self.stop()
        error = self.pipeline and self.pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
        if error:
            self.get_logger().error("video chip: %s, starting again" % error.parse_error()[0].message)
            self.stop()
        elif self.pipeline and self.headers and time.monotonic() - self.alive > STUCK:
            self.get_logger().error("the video chip does not answer, starting again")
            self.stop()

    def stop(self):
        if self.pipeline:
            self.pipeline.set_state(Gst.State.NULL)
            self.pipeline = None

    def start(self, msg):
        self.pipeline = Gst.parse_launch(PIPELINE.format(self.encoder) % (FORMATS[msg.encoding], msg.width, msg.height, self.bitrate))
        self.source = self.pipeline.get_by_name("source")
        self.pipeline.get_by_name("sink").connect("new-sample", self.on_video)
        self.headers, self.first, self.alive = {}, None, time.monotonic()
        self.pipeline.set_state(Gst.State.PLAYING)

    def on_image(self, msg):
        if msg.encoding not in FORMATS:
            self.get_logger().error("cannot handle %s images" % msg.encoding, throttle_duration_sec=10.0)
            return
        t = msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec
        if self.pipeline and t <= self.last:        # the clock was set back: begin a new video, or the chip gets confused
            self.stop()
        if not self.pipeline:
            self.start(msg)
        if len(self.headers) >= WAITING:
            return
        self.first, self.last = self.first or t, t
        buffer = Gst.Buffer.new_wrapped(msg.data.tobytes())
        buffer.pts = t - self.first
        self.headers[buffer.pts] = msg.header
        self.source.emit("push-buffer", buffer)

    def with_start_info(self, data):
        """The chip writes the sequence header of AV1 only once. Repeat it at every full image: somebody who joins later can start there."""
        if data[2] == 0x0A:                         # bytes 0-1: begin of an image; then sequence header: type, length, content
            self.start_info = data[2:4 + data[3]]
            return data
        k = 3                                       # type of the frame, then its length in 7 bit groups, then the frame itself
        while data[k] & 0x80:
            k += 1
        full = data[k + 1] & 0xE0 == 0              # first bits: show_existing_frame = 0, frame_type = 0 (key frame)
        return data[:2] + self.start_info + data[2:] if full else data

    def on_video(self, sink):                       # called by a thread of GStreamer
        buffer = sink.emit("pull-sample").get_buffer()
        header, self.alive = self.headers.pop(buffer.pts, None), time.monotonic()
        data = buffer.extract_dup(0, buffer.get_size())
        if self.codec == "av1":
            data = self.with_start_info(data)
        if header:
            self.pub.publish(CompressedVideo(timestamp=header.stamp, frame_id=header.frame_id, format=self.codec, data=data))
        return Gst.FlowReturn.OK


def main():
    Gst.init(None)
    rclpy.init()
    node = VideoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.stop()


if __name__ == "__main__":
    main()

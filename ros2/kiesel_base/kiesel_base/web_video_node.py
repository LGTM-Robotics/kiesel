#!/usr/bin/env python3
# Live picture for the web page (web_node.py), a program of its own: if it crashes, "Pause" still works.
# image (sensor_msgs/Image) -> JPEG pictures over a WebSocket on port 8081. The page answers every picture it has shown with a message, and
# only then gets the next one. So with slow Wi-Fi there are fewer pictures, but never old ones. Works only while somebody watches.
import asyncio, os, threading, time
from urllib.parse import urlsplit
import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst
import rclpy
from aiohttp import web
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from kiesel_base.web_node import only_ours, spin

RATE = 15                                       # pictures per second at most
AHEAD = 2                                       # pictures on their way to the page at once
STUCK = 3.0                                     # s without a picture although images go in: start again
FORMATS = {"bgra8": "BGRx", "rgba8": "RGBx", "bgr8": "BGR", "rgb8": "RGB"}      # ROS encoding -> name in GStreamer
CHIP = "nvvidconv ! video/x-raw(memory:NVMM),format=I420,width=%d,height=%d ! nvjpegenc quality=%d"      # video chip of the Jetson
CPU = "videoconvert ! videoscale ! video/x-raw,format=I420,width=%d,height=%d ! jpegenc quality=%d"      # any other computer


class WebVideoNode(Node):
    def __init__(self):
        super().__init__("web_video_node")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.port, self.width, self.quality = p("port", 8081), p("width", 640), p("quality", 65)
        self.viewers = set()                        # one asyncio.Event per open page
        self.loop = self.sub = self.pipeline = self.picture = None
        self.last, self.waiting = 0.0, None         # time of the last image that went in, and of the first one since the last picture
        self.create_timer(0.3, self.check, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def check(self):
        if self.viewers and not self.sub:
            self.sub = self.create_subscription(Image, "image", self.on_image, 2)      # with 1 some get lost, they are big
        elif not self.viewers and self.sub:
            self.destroy_subscription(self.sub)
            self.sub = self.picture = None
            self.stop()
        waiting = self.waiting                      # on_picture changes it at any time
        error = self.pipeline and self.pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
        if error:
            self.get_logger().error("%s, starting again" % error.parse_error()[0].message)
            self.stop()
        elif waiting and time.monotonic() - waiting > STUCK:
            self.get_logger().error("no pictures come out, starting again")
            os._exit(1)                             # the whole program: stop() would wait for the part that hangs. The launch file starts it again

    def stop(self):
        if self.pipeline:
            self.pipeline.set_state(Gst.State.NULL)
            self.pipeline = None
        self.waiting = None

    def start(self, msg):
        size = self.width, round(self.width * msg.height / msg.width / 2) * 2, self.quality
        self.pipeline = Gst.parse_launch(
            "appsrc name=source is-live=true format=time do-timestamp=true max-buffers=2 leaky-type=downstream caps=video/x-raw,format=%s,width=%d,height=%d,framerate=%d/1 ! "
            % (FORMATS[msg.encoding], msg.width, msg.height, RATE) + (CHIP if Gst.ElementFactory.find("nvjpegenc") else CPU) % size
            + " ! appsink name=sink emit-signals=true sync=false max-buffers=1 drop=true")
        self.source = self.pipeline.get_by_name("source")
        self.pipeline.get_by_name("sink").connect("new-sample", self.on_picture)
        self.pipeline.set_state(Gst.State.PLAYING)

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last < 0.9 / RATE:
            return
        if msg.encoding not in FORMATS:
            self.get_logger().error("cannot handle %s images" % msg.encoding, throttle_duration_sec=10.0)
            return
        self.last = now
        if not self.pipeline:
            self.start(msg)
        self.waiting = self.waiting or now
        self.source.emit("push-buffer", Gst.Buffer.new_wrapped(msg.data.tobytes()))

    def on_picture(self, sink):                     # called by a thread of GStreamer
        self.waiting = None
        buffer = sink.emit("pull-sample").get_buffer()
        self.picture = buffer.extract_dup(0, buffer.get_size())
        self.loop.call_soon_threadsafe(lambda: [v.set() for v in self.viewers])
        return Gst.FlowReturn.OK


async def show(node, request):
    """One open page."""
    origin = request.headers.get("Origin")
    if origin and urlsplit(origin).hostname != urlsplit("//" + request.host).hostname:       # another web site in the same browser
        raise web.HTTPForbidden()
    ws = web.WebSocketResponse(heartbeat=5, max_msg_size=64)
    await ws.prepare(request)
    fresh, room = asyncio.Event(), asyncio.Semaphore(AHEAD)

    async def send():
        while not ws.closed:
            await room.acquire()
            fresh.clear()                           # a picture made from now on, not one from before the wait
            await fresh.wait()
            await ws.send_bytes(node.picture)

    node.viewers.add(fresh)
    task = asyncio.create_task(send())
    try:
        async for _ in ws:
            room.release()
    except ConnectionError:
        pass
    finally:
        task.cancel()
        node.viewers.discard(fresh)
    return ws


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)      # aiohttp ends the program on Ctrl+C
    node = WebVideoNode()
    Gst.init(None)                                  # after the node: the other way round rclpy crashed on a PC with GStreamer 1.20

    ros = threading.Thread(target=spin, args=(node,), daemon=True)

    async def begin(app):
        node.loop = asyncio.get_running_loop()
        ros.start()

    async def socket(request):
        return await show(node, request)

    app = web.Application(middlewares=[only_ours])
    app.on_startup.append(begin)
    app.add_routes([web.get("/ws", socket)])
    web.run_app(app, port=node.port, print=None, access_log=None, shutdown_timeout=1)
    rclpy.shutdown()
    ros.join(1)
    node.stop()


if __name__ == "__main__":
    main()

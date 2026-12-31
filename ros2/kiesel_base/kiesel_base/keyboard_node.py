#!/usr/bin/env python3
# Keyboard -> teleop_node, through a small window (a terminal does not tell when a key is released). Start: teleop.launch.py keyboard:=true
# The robot drives only while a key is held and the window has the focus. The buttons in the window work with the mouse too.
# /keys, 20 times per second and at every change: axes = forward, left (-1..1), buttons = go on, forget the goal, hold (like LB), fast (like RB)
import os, signal, sys, time, tkinter
import rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy
from std_msgs.msg import Empty

PERIOD = 50                                     # ms
RELEASE = 30                                    # ms, a held key sends "released, pressed" again and again, only a longer release is real
KEYS = {"w": "forward", "up": "forward", "s": "back", "down": "back", "a": "left", "left": "left", "d": "right", "right": "right",
        "space": "stop", "return": "go", "kp_enter": "go", "escape": "cancel", "shift_l": "fast", "shift_r": "fast"}
DRIVE = {"forward", "back", "left", "right"}
HELP = "W A S D or arrow keys: drive while held\nShift: faster"
BUTTONS = ("stop", "Pause  (Space)"), ("go", "Continue  (Enter)"), ("cancel", "Cancel goal  (Esc)")


class Keyboard:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(Joy, "keys", 10)
        node.create_subscription(Empty, "keys_ignored", self.on_ignored, 1)       # from teleop_node while the controller drives
        self.focus, self.ignored = False, -1.0  # when keys_ignored last came
        self.down, self.released = {}, {}       # key or mouse button -> what it means; -> timer that lets it go
        self.root = root = tkinter.Tk()
        root.title("Kiesel")
        root.resizable(False, False)
        tkinter.Label(root, text=HELP, justify="left").pack(padx=16, pady=(12, 6), anchor="w")
        for action, text in BUTTONS:
            b = tkinter.Button(root, text=text, width=28, takefocus=False)      # else Space and Enter would press the button too
            b.bind("<ButtonPress-1>", lambda e, a=action: self.press("mouse", a))
            b.bind("<ButtonRelease-1>", lambda e: self.release("mouse"))
            b.pack(padx=16, pady=3)
        self.state = tkinter.Label(root, width=32)
        self.state.pack(padx=16, pady=(6, 12))
        root.bind("<KeyPress>", self.on_press)
        root.bind("<KeyRelease>", lambda e: self.release(e.keycode))
        root.bind("<FocusIn>", lambda e: setattr(self, "focus", True))
        root.bind("<FocusOut>", lambda e: self.lose())
        self.ended = False
        for s in signal.SIGINT, signal.SIGTERM:     # only note it: an exception inside tkinter would get lost
            signal.signal(s, lambda *_: setattr(self, "ended", True))
        self.tick()

    def on_ignored(self, msg):
        self.ignored = time.monotonic()

    def show(self):
        if time.monotonic() - self.ignored < 0.3:
            text, color = "controller has taken over", "#c8c8c8"
        elif self.focus:
            text, color = "ready: drive with the keys", "#9fd89f"
        else:
            text, color = "click here to use the keys", "#f0c070"
        self.state.config(text=text, bg=color, fg="black")

    def on_press(self, event):
        action = KEYS.get(event.keysym.lower())     # lower: with Shift "w" is "W"
        if action and not event.state & 0x4c:       # not with Ctrl, Alt or Super
            self.press(event.keycode, action)       # keycode: the same when Shift changes in between

    def press(self, key, action):
        if key in self.released:
            self.root.after_cancel(self.released.pop(key))
        if self.down.get(key) != action:
            self.down[key] = action
            self.send()

    def release(self, key):
        if key in self.down and key not in self.released:
            self.released[key] = self.root.after(RELEASE, self.let_go, key)

    def let_go(self, key):
        self.released.pop(key, None)
        self.down.pop(key, None)
        self.send()

    def lose(self):
        """Another window has the focus: we would not hear a release any more."""
        for timer in self.released.values():
            self.root.after_cancel(timer)
        self.released.clear()
        self.down.clear()
        self.focus = False
        self.send()

    def send(self):
        on = set(self.down.values())
        msg = Joy()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        stop = "stop" in on                         # wins over the driving keys
        msg.axes = [0.0, 0.0] if stop else [float(("forward" in on) - ("back" in on)), float(("left" in on) - ("right" in on))]
        msg.buttons = [int(x) for x in ("go" in on, "cancel" in on, stop or bool(on & DRIVE), "fast" in on and bool(on & DRIVE))]
        self.pub.publish(msg)

    def tick(self):
        if self.ended:                              # Ctrl+C
            self.root.destroy()
            return
        self.send()
        rclpy.spin_once(self.node, timeout_sec=0)
        self.show()
        self.root.after(PERIOD, self.tick)


def main():
    if not os.environ.get("DISPLAY", "").startswith((":", "unix:")):      # e.g. ssh -X: in a Wi-Fi gap a key would stay "held"
        sys.exit("The keyboard window needs a screen on this computer. Start it on the PC with robot:=<address of the robot>.")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    Keyboard(rclpy.create_node("keyboard_node")).root.mainloop()


if __name__ == "__main__":
    main()

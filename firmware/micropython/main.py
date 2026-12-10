# Kiesel first test (MicroPython on the Pico 2): TB6612FNG motors + UART to the computer.
# Wiring: see the test wiring diagram (no encoders). Commands come from the USB console or UART0 (GP16 TX / GP17 RX, 115200).
#
# Commands (one per line):
#   l <-100..100>   left motor speed in percent (negative = backwards)
#   r <-100..100>   right motor speed
#   b <-100..100>   both motors
#   d <l> <r>       drive both motors in percent (for ROS: stops after DRIVE_MS without a new command)
#   s               stop
#   test            left fwd, left back, right fwd, right back (2 s each, 40 %); "s" aborts it
#   ping            answers "pong"
#   ?               status: number of d commands, the last one, standby pin (moves nothing)
# Safety: every speed command runs for at most RUN_MS (d: DRIVE_MS), then the motors brake by themselves.
# If the program crashes or is stopped (Ctrl+C) the motors brake; if it hangs, the hardware watchdog resets the Pico after WDT_MS.
# Lift the robot (wheels in the air) before the first test.

from machine import Pin, PWM, UART, WDT
import sys, select, time

PWM_HZ = 20_000
RUN_MS = 3000
DRIVE_MS = 300
TEST_SPEED = 40
WDT_MS = 2000      # after Ctrl+C the watchdog keeps running: uart_console.py uploads to a temp file, so a reset mid-upload is harmless

stby = Pin(10, Pin.OUT, value=0)
led = Pin("LED", Pin.OUT)

class Motor:
    def __init__(self, name, pwm, in1, in2):
        self.name = name
        self.pwm = PWM(Pin(pwm), freq=PWM_HZ, duty_u16=0)
        self.in1 = Pin(in1, Pin.OUT, value=0)
        self.in2 = Pin(in2, Pin.OUT, value=0)

    def set(self, pct):
        pct = max(-100, min(100, int(pct)))
        if pct == 0:                      # short brake: both inputs high, PWM high -> motor terminals shorted
            self.in1.value(1); self.in2.value(1); self.pwm.duty_u16(65535)
            return
        self.in1.value(1 if pct > 0 else 0)
        self.in2.value(1 if pct < 0 else 0)
        self.pwm.duty_u16(abs(pct) * 65535 // 100)

left = Motor("left", 13, 11, 12)    # PWMA, AIN1, AIN2
right = Motor("right", 7, 9, 8)     # PWMB, BIN1, BIN2

uart = UART(0, baudrate=115200, tx=Pin(16), rx=Pin(17))
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)

stop_at = None
n_drive, last_drive = 0, ""

def say(msg):
    print(msg)
    uart.write(msg + "\r\n")

def stop():
    global stop_at
    stby.value(1)                         # stay out of standby so the brake works
    left.set(0); right.set(0)
    stop_at = None

def drive(l=None, r=None, ms=RUN_MS):
    global stop_at
    stby.value(1)
    if l is not None: left.set(l)
    if r is not None: right.set(r)
    stop_at = time.ticks_add(time.ticks_ms(), ms)

def stop_requested():
    """Read whatever arrived on UART and USB; True if one of the lines is "s". Everything else is dropped."""
    got = b""
    n = uart.any()
    if n:
        got += uart.read(n)
    while poll.poll(0):
        got += sys.stdin.read(1).encode()
    return b"s" in got.replace(b"\r", b"\n").split(b"\n")

def wait(ms):
    """Sleep ms while feeding the watchdog; False if an "s" arrived."""
    end = time.ticks_add(time.ticks_ms(), ms)
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        wdt.feed()
        if stop_requested():
            return False
        time.sleep_ms(50)
    return True

def run_test():
    stop()
    ok = True
    for m, sign, label in ((left, 1, "left forward"), (left, -1, "left backward"),
                           (right, 1, "right forward"), (right, -1, "right backward")):
        say("test: " + label)
        m.set(sign * TEST_SPEED)
        ok = wait(2000)
        m.set(0)
        if not ok or not wait(500):
            ok = False
            break
    stop()
    say("test: done" if ok else "test: aborted")

def handle(line):
    global n_drive, last_drive
    p = line.strip().split()
    if not p:
        return
    c = p[0].lower()
    try:
        if c == "ping":
            say("pong")
        elif c == "?":
            say("status: d commands {}, last '{}', stby {}".format(n_drive, last_drive, stby.value()))
        elif c == "d" and len(p) == 3:
            n_drive += 1; last_drive = line.strip()
            drive(l=int(p[1]), r=int(p[2]), ms=DRIVE_MS)
        elif c == "s":
            stop(); say("stopped")
        elif c == "test":
            run_test()
        elif c in ("l", "r", "b") and len(p) == 2:
            v = int(p[1])
            drive(l=v if c in ("l", "b") else None, r=v if c in ("r", "b") else None)
            say("{} {} % for {} s".format(c, v, RUN_MS // 1000))
        else:
            say("unknown: " + line.strip() + "  (l/r/b <-100..100>, s, test, ping)")
    except ValueError:
        say("bad number: " + line.strip())

stop()
say("kiesel test ready")
usb_buf, uart_buf = "", b""
last_beat = time.ticks_ms()
wdt = WDT(timeout=WDT_MS)   # started last: a syntax error above leaves the Pico in the REPL
try:
    while True:
        wdt.feed()
        now = time.ticks_ms()
        if stop_at is not None and time.ticks_diff(now, stop_at) >= 0:
            stop(); say("auto stop")
        if time.ticks_diff(now, last_beat) >= 2000:
            last_beat = now
            led.toggle()
            uart.write("hello from pico, uptime {} s\r\n".format(now // 1000))
        while poll.poll(0):
            ch = sys.stdin.read(1)
            if ch in "\r\n":
                handle(usb_buf); usb_buf = ""
            else:
                usb_buf += ch
        n = uart.any()
        if n:
            uart_buf += uart.read(n)
            while b"\n" in uart_buf or b"\r" in uart_buf:
                i = min(x for x in (uart_buf.find(b"\n"), uart_buf.find(b"\r")) if x >= 0)
                line, uart_buf = uart_buf[:i], uart_buf[i + 1:]
                try:
                    handle(line.decode())
                except UnicodeError:
                    pass
        time.sleep_ms(5)
finally:
    stop()                    # crash or Ctrl+C: brake

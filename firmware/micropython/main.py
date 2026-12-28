# Kiesel first test (MicroPython on the Pico 2): TB6612FNG motors + UART to the computer.
# Wiring: see hardware/perfboard (encoders on GP14/15 and GP0/1). Commands come from the USB console or UART0 (GP16 TX / GP17 RX, 115200).
#
# Commands (one per line):
#   l <-100..100>   left motor speed in percent (negative = backwards)
#   r <-100..100>   right motor speed
#   b <-100..100>   both motors
#   d <l> <r>       drive both motors in percent (for ROS: stops after DRIVE_MS without a new command)
#   s               stop
#   test            left fwd, left back, right fwd, right back (2 s each, 40 %); "s" aborts it
#   e               encoder counts: "enc <left> <right>" (x4 quadrature, + = wheel forward)
#   i               IMU: "imu <qw> <qx> <qy> <qz> <gx> <gy> <gz> <ax> <ay> <az>", deg/s and g, in the axes of the chip
#   ping            answers "pong"
#   ?               status: number of d commands, the last one, standby pin (moves nothing)
# Safety: every speed command runs for at most RUN_MS (d: DRIVE_MS), then the motors brake by themselves.
# If the program crashes or is stopped (Ctrl+C) the motors brake; if it hangs, the hardware watchdog resets the Pico after WDT_MS.
# Lift the robot (wheels in the air) before the first test.

from machine import Pin, PWM, UART, WDT, SoftI2C
import math, rp2, sys, select, time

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

left = Motor("left", 13, 11, 12)    # PWM, IN1, IN2 (perfboard)
right = Motor("right", 8, 7, 9)     # PWM, IN1, IN2 (perfboard)

# Quadrature encoders in PIO (from pico-examples quadrature_encoder.pio). The computed jump (mov pc, isr) needs the program at
# address 0: padded to 32 instructions it fills the PIO block, so MicroPython must load it there. Both encoders share the program.
@rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_LEFT, out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def quadrature():
    jmp("update")       # 00 -> 00
    jmp("decrement")    # 00 -> 01
    jmp("increment")    # 00 -> 10
    jmp("update")       # 00 -> 11
    jmp("increment")    # 01 -> 00
    jmp("update")       # 01 -> 01
    jmp("update")       # 01 -> 10
    jmp("decrement")    # 01 -> 11
    jmp("decrement")    # 10 -> 00
    jmp("update")       # 10 -> 01
    jmp("update")       # 10 -> 10
    jmp("increment")    # 10 -> 11
    jmp("update")       # 11 -> 00
    jmp("increment")    # 11 -> 01
    label("decrement")
    jmp(y_dec, "update")  # 11 -> 10 (pure decrement: the target is the next instruction)
    wrap_target()
    label("update")
    mov(isr, y)         # 11 -> 11
    push(noblock)       # the count is pushed all the time; reading drains the FIFO
    out(isr, 2)         # previous pin state
    in_(pins, 2)        # new pin state -> 4-bit jump index
    mov(osr, isr)
    mov(pc, isr)
    label("increment")
    mov(y, invert(y))
    jmp(y_dec, "increment_cont")
    label("increment_cont")
    mov(y, invert(y))
    wrap()
    nop(); nop(); nop(); nop(); nop(); nop(); nop(); nop()

class Encoder:
    def __init__(self, sm_id, pin_a, sign):
        Pin(pin_a, Pin.IN, Pin.PULL_UP); Pin(pin_a + 1, Pin.IN, Pin.PULL_UP)   # A and B adjacent; pull-ups (no pull-downs: RP2350 E9)
        self.sm = rp2.StateMachine(sm_id, quadrature, in_base=Pin(pin_a))
        self.sm.active(1)
        self.sign = sign
        time.sleep_ms(1)
        self.zero = self.raw()

    def raw(self):
        v = 0
        for _ in range(self.sm.rx_fifo() + 1):   # drain the FIFO, then one fresh value
            v = self.sm.get()
        return v - (1 << 32) if v & 0x80000000 else v

    def count(self):
        return self.sign * (self.raw() - self.zero)

enc_l = Encoder(0, 14, 1)    # GP14/GP15 (sign checked on the robot: + = wheel forward)
enc_r = Encoder(1, 0, -1)    # GP0/GP1

class Imu:
    """ST LSM6DSV16X module in the IMU socket: SCL on GP2, SDA on GP3 (swapped for the hardware I2C, hence SoftI2C), CS on GP5.
    GP6 is wired to INT1, an output of the sensor: never drive it. The chip fuses gyro and accel itself (SFLP game rotation
    vector, no magnetometer: yaw is relative and drifts slowly). All values are in the axes of the chip (REP 145); how the module
    is mounted is described by imu_link in the robot model. A missing IMU only disables the "i" command; retried every 2 s.
    A restart sets yaw back to 0, so single I2C errors are tolerated."""
    ADDR = 0x6A
    MAX_ERRORS = 5                                        # I2C errors in a row before the sensor is set up again
    STALE_MS = 500                                        # no new quaternion for this long: the sensor has reset itself

    def __init__(self):
        Pin(5, Pin.IN, Pin.PULL_UP)                       # CS high: I2C mode
        self.i2c = SoftI2C(scl=Pin(2), sda=Pin(3), freq=400_000)
        self.ok, self.q, self.tried = False, None, time.ticks_ms()
        self.start()

    def w(self, reg, val):
        self.i2c.writeto_mem(self.ADDR, reg, bytes([val]))

    def r(self, reg, n):
        return self.i2c.readfrom_mem(self.ADDR, reg, n)

    def start(self):
        self.tried = time.ticks_ms()
        self.ok, self.q, self.errors = False, None, 0
        try:
            self.w(0x01, 0x00)                            # main register page (in case a restart hit the embedded page)
            if self.r(0x0F, 1)[0] != 0x70:                # WHO_AM_I
                return
            self.w(0x12, 0x01); time.sleep_ms(10)         # CTRL3: software reset
            self.w(0x12, 0x44)                            # CTRL3: block data update, address auto-increment
            self.w(0x15, 0x03)                            # CTRL6: gyro +-1000 deg/s
            self.w(0x17, 0x01)                            # CTRL8: accel +-4 g
            self.w(0x01, 0x80)                            # embedded functions page
            self.w(0x04, 0x02)                            # EMB_FUNC_EN_A: SFLP game rotation vector
            self.w(0x44, 0x02)                            # EMB_FUNC_FIFO_EN_A: write it to the FIFO
            self.w(0x5E, 0x5B)                            # SFLP_ODR: 120 Hz
            self.w(0x01, 0x00)
            self.w(0x0A, 0x06)                            # FIFO_CTRL4: continuous mode, newest data wins
            self.w(0x10, 0x06); self.w(0x11, 0x06)        # CTRL1/CTRL2: accel and gyro at 120 Hz
            self.ok, self.seen = True, time.ticks_ms()
        except OSError:
            pass

    def failed(self):
        self.errors += 1
        if self.errors >= self.MAX_ERRORS:
            self.ok = False

    @staticmethod
    def half(lo, hi):
        """IEEE 754 half precision -> float"""
        e, m = (hi >> 2) & 31, ((hi & 3) << 8) | lo
        v = m * 2.0 ** -24 if e == 0 else (1024 + m) * 2.0 ** (e - 25)
        return -v if hi & 0x80 else v

    def poll(self):
        """Call at least every 50 ms: empties the FIFO and keeps the newest quaternion (chip -> world)."""
        if not self.ok:
            if time.ticks_diff(time.ticks_ms(), self.tried) > 2000:
                self.start()
            return
        try:
            st = self.r(0x1B, 2)                          # FIFO_STATUS1/2: number of unread words
            for _ in range(min(st[0] | (st[1] & 1) << 8, 8)):
                d = self.r(0x78, 7)
                if d[0] >> 3 == 0x13:                     # tag: game rotation vector
                    x, y, z = self.half(d[1], d[2]), self.half(d[3], d[4]), self.half(d[5], d[6])
                    self.q = (math.sqrt(max(0.0, 1 - x * x - y * y - z * z)), x, y, z)
                    self.seen = time.ticks_ms()
            self.errors = 0
        except OSError:
            self.failed()
        if time.ticks_diff(time.ticks_ms(), self.seen) > self.STALE_MS:
            self.ok = False

    def read(self):
        if not self.ok or self.q is None:
            return "imu: no data"
        try:
            d = self.r(0x22, 12)                          # gyro xyz, accel xyz
        except OSError:
            self.failed()
            return "imu: no data"
        v = [((d[k] | d[k + 1] << 8) ^ 0x8000) - 0x8000 for k in range(0, 12, 2)]
        return "imu {:.4f} {:.4f} {:.4f} {:.4f} {:.2f} {:.2f} {:.2f} {:.4f} {:.4f} {:.4f}".format(
            *(list(self.q) + [a * 0.035 for a in v[:3]] + [a * 0.000122 for a in v[3:]]))

imu = Imu()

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
        imu.poll()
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
        elif c == "i":
            say(imu.read())
        elif c == "e":
            say("enc {} {}".format(enc_l.count(), enc_r.count()))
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
            say("unknown: " + line.strip() + "  (l/r/b <-100..100>, d <l> <r>, s, test, e, i, ping)")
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
        imu.poll()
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

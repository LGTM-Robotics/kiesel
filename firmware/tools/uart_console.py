#!/usr/bin/env python3
# Minimal serial console without dependencies (no pyserial): shows what the Pico sends and sends typed lines.
# On the computer: python3 uart_console.py [/dev/ttyTHS1] [115200]     (quit with Ctrl+C)
# Also used to upload main.py to MicroPython over USB: python3 uart_console.py --put main.py /dev/ttyACM0
import os, sys, termios, tty, select, time

BAUD = {9600: termios.B9600, 115200: termios.B115200, 230400: termios.B230400, 460800: termios.B460800, 921600: termios.B921600}

def open_port(dev, baud):
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    a[4] = a[5] = BAUD[baud]
    a[2] |= termios.CLOCAL | termios.CREAD
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd

def write_all(fd, data):
    """os.write on a non-blocking port may send only part of the data: loop until all is out."""
    while data:
        try:
            data = data[os.write(fd, data):]
        except BlockingIOError:
            select.select([], [fd], [], 1.0)

def read_until(fd, token, timeout=5.0):
    buf, end = b"", time.time() + timeout
    while time.time() < end:
        if select.select([fd], [], [], 0.05)[0]:
            buf += os.read(fd, 4096)
            if token in buf:
                return buf
    raise TimeoutError("no answer from the board: " + repr(buf[-200:]))

def put(path, dev):
    """Write a file to the MicroPython board via the raw REPL.
    The file goes to <name>.tmp first and is renamed at the end: if the board resets mid-upload
    (e.g. the watchdog), the old file stays intact."""
    fd = open_port(dev, 115200)
    write_all(fd, b"\r\x03\x03")                 # stop the running program
    time.sleep(0.3)
    write_all(fd, b"\x01")                       # raw REPL
    read_until(fd, b"raw REPL")
    data = open(path, "rb").read()
    name = os.path.basename(path)
    code = "import os\nf=open(%r,'wb')\n" % (name + ".tmp")
    for i in range(0, len(data), 256):
        code += "f.write(%r)\n" % data[i:i + 256]
    code += "f.close()\nos.rename(%r, %r)\nprint('saved', %r, %d)\n" % (name + ".tmp", name, name, len(data))
    write_all(fd, code.encode() + b"\x04")
    reply = read_until(fd, b"\x04>", 10).decode(errors="replace")
    if "saved" not in reply:
        raise RuntimeError("upload failed, the old file is still on the board: " + reply[-300:])
    print(reply.replace("\x04", "").strip("OK>").strip())
    write_all(fd, b"\x02")                       # back to the normal REPL
    time.sleep(0.2)
    write_all(fd, b"\x04")                       # soft reset: starts main.py
    os.close(fd)

def console(dev, baud):
    fd = open_port(dev, baud)
    print("connected to %s at %d baud – type a command and press Enter, Ctrl+C quits" % (dev, baud))
    try:
        while True:
            r = select.select([fd, sys.stdin], [], [])[0]
            if fd in r:
                sys.stdout.write(os.read(fd, 4096).decode(errors="replace"))
                sys.stdout.flush()
            if sys.stdin in r:
                line = sys.stdin.readline()
                if not line:
                    break
                write_all(fd, line.rstrip("\n").encode() + b"\r\n")
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)

if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--put":
        put(a[1], a[2] if len(a) > 2 else "/dev/ttyACM0")
    else:
        console(a[0] if a else "/dev/ttyTHS1", int(a[1]) if len(a) > 1 else 115200)

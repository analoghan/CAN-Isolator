#!/usr/bin/env python3
"""Cycle the Gateway7 status LED through test colours (firmware 2.11.5+).

Usage: python3 led_test.py [port] [seconds per colour]
       python3 led_test.py /dev/cu.usbmodem1101 1.5

Uses the board's "led <0xRRGGBB>" command; each colour lasts 10 s on the
board, so the LED goes back to its normal status colour on its own if this
script is stopped. Close the config tool first: it holds the serial port.
Needs only the Python standard library (macOS / Linux).
"""
import glob, os, select, sys, termios, time

COLOURS = [
    ("red",                 0xFF0000),
    ("green",               0x00FF00),
    ("blue",                0x0000FF),
    ("yellow (R+G)",        0xFFFF00),
    ("cyan (G+B)",          0x00FFFF),
    ("magenta (R+B)",       0xFF00FF),
    ("white (full)",        0xFFFFFF),
    ("white (status level)", 0x303030),
    ("status: red",         0x200000),
    ("status: green",       0x002000),
    ("status: blue",        0x000020),
    ("status: magenta",     0x400040),
    ("dimmest white",       0x010101),
    ("off",                 0x000000),
]


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0; a[1] = 0; a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def command(fd, line, wait=0.5):
    """Send one line and return the board's reply lines."""
    try:
        while os.read(fd, 4096):
            pass
    except BlockingIOError:
        pass
    os.write(fd, (line + "\n").encode())
    buf, end = b"", time.time() + wait
    while time.time() < end:
        if select.select([fd], [], [], 0.05)[0]:
            try:
                buf += os.read(fd, 4096)
            except BlockingIOError:
                pass
            if b'"re":"' in buf and buf.endswith(b"\n"):
                break
    return buf.decode(errors="replace").strip()


def main():
    ports = sys.argv[1:2] or sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("No board found: give the serial port, e.g. /dev/cu.usbmodem1101")
    step = float(sys.argv[2]) if len(sys.argv) > 2 else 1.5
    try:
        fd = open_port(ports[0])
    except OSError as e:
        sys.exit(f"Can't open {ports[0]}: {e.strerror}. Is the board plugged in, "
                 "and is the port free (config tool, serial monitor closed)?")
    time.sleep(0.3)
    # A board that was just plugged in or reset needs a moment before it answers.
    end = time.time() + 5
    while '"t":"ok"' not in command(fd, "ping"):
        if time.time() > end:
            sys.exit("No reply from the board. Is it still starting, in download mode, "
                     "or is another program (config tool, serial monitor) using the port?")
        time.sleep(0.3)
    print(f"Port {ports[0]}, {step} s per colour. Watch the LED.\n")
    try:
        for name, rgb in COLOURS:
            reply = command(fd, f"led 0x{rgb:06X}")
            if '"t":"ok"' not in reply:
                why = reply or "no reply"
                if "unknown command" in reply:
                    why = "this firmware has no LED test (needs 2.11.5+)"
                sys.exit(f"Board refused the LED test: {why}")
            print(f"  {name:22s} 0x{rgb:06X}")
            time.sleep(step)
    finally:
        command(fd, "led auto")
        os.close(fd)
    print("\nBack to the normal status colour.")


if __name__ == "__main__":
    main()

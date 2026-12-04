#!/usr/bin/env python3
"""led_strip: drive the AIBLOX LED strip (USB 303a:a1b2, custom firmware) over its USB serial port.

Protocol (one text line per command):   <start> <stop> <r> <g> <b>\\n
    start inclusive, stop exclusive (LED indexes from 0), r g b 0..255.
    e.g. "0 10 255 0 0" = LEDs 0..9 red.

    python3 led_strip.py set 0 10 255 0 0       LEDs 0..9 red
    python3 led_strip.py set 0 10 red           same, colour by name / #rrggbb / r,g,b
    python3 led_strip.py fill blue              the whole strip (count from led_strip.json)
    python3 led_strip.py off                    the whole strip black
    python3 led_strip.py chase [--color white]  one LED runs along the strip (find the count / order)
    python3 led_strip.py raw "0 5 0 0 255"      send one line as is, print what comes back

Port: /dev/led_strip (udev alias, 92-led-strip.rules), else --port. The port stays open (opening it
toggles DTR, so it is opened once, not per command). Standard library only (no pyserial).
"""
import argparse
import json
import os
import select
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "led_strip.json")

COLORS = {"red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255), "white": (255, 255, 255),
          "yellow": (255, 255, 0), "cyan": (0, 255, 255), "magenta": (255, 0, 255),
          "orange": (255, 128, 0), "purple": (128, 0, 255), "pink": (255, 64, 128),
          "off": (0, 0, 0), "black": (0, 0, 0)}


def parse_color(s: str):
    s = s.strip().lower()
    if s in COLORS:
        return COLORS[s]
    if s.startswith("#") and len(s) == 7:
        return tuple(int(s[i:i + 2], 16) for i in (1, 3, 5))
    parts = s.split(",")
    if len(parts) == 3 and all(p.strip().isdigit() and int(p) <= 255 for p in parts):
        return tuple(int(p) for p in parts)
    raise ValueError(f"bad colour {s!r}: use a name ({', '.join(COLORS)}), #rrggbb or r,g,b")


def load_config(path=CONFIG):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


class LedStrip:
    """The strip on one USB serial port. set(start, stop, r, g, b): stop exclusive."""

    def __init__(self, port="/dev/led_strip", count=None):
        self.port, self.count = port, count
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            t = termios.tcgetattr(self.fd)
            t[0] = 0                                             # iflag: raw
            t[1] = 0                                             # oflag: raw (no \n -> \r\n)
            t[2] = (t[2] & ~(termios.CSIZE | termios.PARENB | termios.HUPCL)) \
                | termios.CS8 | termios.CLOCAL | termios.CREAD   # no DTR drop on close
            t[3] = 0                                             # lflag: raw, no echo
            t[4] = t[5] = termios.B115200                        # ignored by USB CDC
            termios.tcsetattr(self.fd, termios.TCSANOW, t)
        except termios.error:
            pass                                                 # not a tty (tests): plain file
        self.sent = 0

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _clip_range(self, start, stop):
        start, stop = int(start), int(stop)
        if start < 0:
            start = 0
        if self.count is not None:
            stop = min(stop, int(self.count))
        return start, stop

    def write_line(self, line: str):
        data = (line.strip() + "\n").encode()
        end = time.time() + 1.0
        while data:
            if time.time() > end:
                raise TimeoutError(f"{self.port}: write timed out (strip not reading?)")
            select.select([], [self.fd], [], 0.1)
            try:
                data = data[os.write(self.fd, data):]
            except BlockingIOError:
                pass
        self.sent += 1

    def read_reply(self, wait=0.05) -> str:
        """Whatever the firmware sent back (it may send nothing)."""
        out = b""
        end = time.time() + wait
        while (left := end - time.time()) > 0:
            if not select.select([self.fd], [], [], left)[0]:
                break
            try:
                b = os.read(self.fd, 4096)
            except BlockingIOError:
                break
            if not b:
                break
            out += b
        return out.decode(errors="replace")

    def set(self, start, stop, r, g, b):
        start, stop = self._clip_range(start, stop)
        if stop <= start:
            return
        r, g, b = (max(0, min(255, int(v))) for v in (r, g, b))
        self.write_line(f"{start} {stop} {r} {g} {b}")

    def fill(self, r, g, b):
        if self.count is None:
            raise ValueError("LED count unknown: set \"count\" in led_strip.json")
        self.set(0, self.count, r, g, b)

    def off(self):
        self.fill(0, 0, 0)


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=cfg.get("port", "/dev/led_strip"))
    ap.add_argument("--count", type=int, default=cfg.get("count"), help="number of LEDs (led_strip.json)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("set")
    p.add_argument("start", type=int)
    p.add_argument("stop", type=int)
    p.add_argument("color", nargs="+", help="r g b, or a colour name / #rrggbb / r,g,b")
    p = sub.add_parser("fill")
    p.add_argument("color")
    sub.add_parser("off")
    p = sub.add_parser("chase")
    p.add_argument("--color", default="white")
    p.add_argument("--delay", type=float, default=0.05)
    p = sub.add_parser("raw")
    p.add_argument("line")
    a = ap.parse_args()

    try:
        if a.cmd == "set":
            rgb = tuple(int(v) for v in a.color) if len(a.color) == 3 else parse_color(a.color[0])
        elif a.cmd in ("fill", "chase"):
            rgb = parse_color(a.color)
    except ValueError as e:
        raise SystemExit(str(e))
    with LedStrip(a.port, a.count) as s:
        if a.cmd == "set":
            s.set(a.start, a.stop, *rgb)
        elif a.cmd == "fill":
            s.fill(*rgb)
        elif a.cmd == "off":
            s.off()
        elif a.cmd == "raw":
            s.write_line(a.line)
        elif a.cmd == "chase":
            n = a.count or 300
            try:
                for i in range(n):
                    s.set(0, n, 0, 0, 0)
                    s.set(i, i + 1, *rgb)
                    print(f"\rLED {i}", end="", flush=True)
                    time.sleep(a.delay)
            except KeyboardInterrupt:
                pass
            finally:
                print()
                s.set(0, n, 0, 0, 0)
        reply = s.read_reply(0.2)
        if reply.strip():
            print(reply.rstrip())


if __name__ == "__main__":
    sys.exit(main())

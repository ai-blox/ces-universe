"""screen: the Waveshare ESP32-S3-LCD-3.16 (../esp32-s3-lcd) as the installation's control screen.

The board's "control" page (firmware ../esp32-s3-lcd/firmware) has:
  - a top band with two network interfaces, always shown, refreshed every second: name + UP/DOWN
    (carrier) and the IPv4 address ("--" without one). An interface is a name (eth0) or
    mac:xx:xx:.. (default: eth0 and the static laptop port, MAC 00:07:32:cf:5e:b6 = 10.42.0.100,
    ../tools/network), so the right port is shown whatever the kernel names it,
  - a title, a text, an optional progress bar and a button hint, set with Screen.show().
The BOOT button of the board (GPIO0) answers questions: a short press and a long press (held
1.5 s) come back as {"evt":"button","press":"short"|"long"} lines -> Screen.wait_press().

Port: /dev/control_screen (udev rule ../esp32-s3-lcd/host/93-control-screen.rules, any ttyACM number).
The link (../esp32-s3-lcd/host/service/lcd_link.py) opens the USB serial port without resetting
the board and reconnects after an unplug. Without data for 5 s the board falls back to its boot
animation, so this thread sends something every second. Standard library only.
"""
import fcntl
import os
import queue
import socket
import struct
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "esp32-s3-lcd", "host", "service"))
from lcd_link import LcdLink   # noqa: E402

SIOCGIFADDR = 0x8915
TICK_S = 0.05
IPS_EVERY_S = 1.0
RESEND_EVERY_S = 5.0      # title / text / hint again (covers a board reset)
RECONNECT_S = 2.0


def resolve(spec):
    """Interface name for `spec`: a name (eth0) or mac:xx:xx:.. (the interface with that MAC,
    whatever the kernel calls it). None if no interface has that MAC."""
    if not spec.startswith("mac:"):
        return spec
    mac = spec[4:].lower()
    for name in os.listdir("/sys/class/net"):
        try:
            with open(f"/sys/class/net/{name}/address") as f:
                if f.read().strip().lower() == mac:
                    return name
        except OSError:
            continue
    return None


def link_up(name):
    """Cable in and link up (carrier); False for a missing or admin-down interface."""
    try:
        with open(f"/sys/class/net/{name}/carrier") as f:
            return f.read().strip() == "1"
    except OSError:
        return False


def iface_entry(spec):
    """[label, ip] for the screen's top band: label = 'eth1  UP' / 'eth1  DOWN'."""
    name = resolve(spec)
    if name is None:
        return [f"{spec[4:]}  NOT FOUND", ""]
    return [f"{name}  {'UP' if link_up(name) else 'DOWN'}", iface_ip(name)]


def iface_ip(name):
    """IPv4 address of interface `name`, or "" (no such interface / no address)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        req = struct.pack("256s", name[:15].encode())
        return socket.inet_ntoa(fcntl.ioctl(s.fileno(), SIOCGIFADDR, req)[20:24])
    except OSError:
        return ""
    finally:
        s.close()


PORT = "/dev/control_screen"   # udev link (../esp32-s3-lcd/host/93-control-screen.rules)


class Screen(threading.Thread):
    def __init__(self, ifaces=("eth0", "eth1"), port=None):
        super().__init__(daemon=True, name="screen")
        self.ifaces = list(ifaces)[:2]
        if port is None and not os.path.exists(PORT):
            print(f"screen: {PORT} missing (udev rule 93-control-screen.rules not installed?): "
                  "taking the first Espressif serial port", flush=True)
        self.link = LcdLink(port or (PORT if os.path.exists(PORT) else None))
        self.lock = threading.Lock()
        self.msg = {"title": "Control", "text": "", "hint": ""}
        self.dirty = True
        self.presses = queue.Queue()

    # --- what the screen shows ---
    def show(self, title, text="", hint="", bar=None, bar_text=""):
        """Set the control page (sent within TICK_S, and again every RESEND_EVERY_S).
        bar: progress 0..1 (a bar under two lines of text, bar_text on its right), None = no bar."""
        m = {"title": str(title)[:80], "text": str(text)[:400], "hint": str(hint)[:80]}
        if bar is not None:
            m["bar"] = round(min(1.0, max(0.0, float(bar))), 3)
            m["bar_text"] = str(bar_text)[:20]
        with self.lock:
            if m != self.msg:
                self.msg, self.dirty = m, True

    @property
    def connected(self):
        return self.link.connected

    # --- the BOOT button ---
    def clear_presses(self):
        while True:
            try:
                self.presses.get_nowait()
            except queue.Empty:
                return

    def wait_press(self, timeout=None):
        """'short', 'long', or None after `timeout` s (None = wait forever)."""
        try:
            return self.presses.get(timeout=timeout)
        except queue.Empty:
            return None

    # --- the thread ---
    def run(self):
        next_ips = next_resend = next_connect = 0.0
        while True:
            now = time.monotonic()
            if not self.link.connected and now >= next_connect:
                next_connect = now + RECONNECT_S
                if self.link.open():
                    print(f"screen: connected on {self.link.path or 'auto'}", flush=True)
                    next_ips = next_resend = 0.0
            if self.link.connected:
                if now >= next_ips:
                    self.link.send({"cmd": "ips", "list": [iface_entry(n) for n in self.ifaces]})
                    next_ips = now + IPS_EVERY_S
                with self.lock:
                    send = self.dirty or now >= next_resend
                    msg, self.dirty = dict(self.msg), False
                if send:
                    self.link.send({"cmd": "msg", **msg})
                    next_resend = now + RESEND_EVERY_S
                for ev in self.link.events():
                    if ev.get("evt") == "button" and ev.get("press") in ("short", "long"):
                        self.presses.put(ev["press"])
                if not self.link.connected:
                    print("screen: disconnected", flush=True)
            time.sleep(TICK_S)

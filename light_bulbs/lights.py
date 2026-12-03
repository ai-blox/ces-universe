#!/usr/bin/env python3
"""lights: list the DMX RGB lights and set their colour.

    python3 lights.py list                      lights in lights.json + RDM discovery on the line
    python3 lights.py set red                   all lights in lights.json red
    python3 lights.py set "#ff8000" bulb1 bulb2 by name (lights.json)
    python3 lights.py set 0,0,255 @1 @4         by DMX start address (@N, uses --channels)
    python3 lights.py off [bulb1 ...]           black (all lights if none given)
    python3 lights.py find [--from 1] [--to 64] each address in turn lights up white: see which
                                                light sits where (for lights without RDM)

Colours: a name (red green blue white yellow cyan magenta orange purple pink off), #rrggbb, or r,g,b.
--dimmer 0..255 scales the colour (and fills a 'd' channel).

The last value of every channel is kept in .dmx_state.json, so setting one light does not
turn the others off. After the change the frame is sent for --hold s (default 1); many lights
keep the last colour when the signal stops, some go dark: then use --forever (Ctrl+C ends).

lights.json:
    {"port": "/dev/dmx",
     "lights": [{"name": "bulb1", "address": 1, "channels": "rgb"}, ...]}
channels: one letter per DMX channel from the start address: r g b, w (white = min(r,g,b)),
d (master dimmer), x (unused, 0). E.g. "drgbxxx" for a 7-channel light with the dimmer first.
"""
import argparse
import json
import os
import sys
import time

from dmx import RDM, DMXPort

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "lights.json")
STATE = os.path.join(HERE, ".dmx_state.json")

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
    raise SystemExit(f"bad colour {s!r}: use a name ({', '.join(COLORS)}), #rrggbb or r,g,b")


def load_config(path):
    try:
        with open(path) as f:
            return json.load(f)
    except FileNotFoundError:
        return {"port": "/dev/dmx", "lights": []}


def load_state():
    try:
        with open(STATE) as f:
            data = bytes(json.load(f)["channels"])
            return data if len(data) == 512 else bytes(512)
    except (OSError, ValueError, KeyError):
        return bytes(512)


def save_state(data):
    tmp = STATE + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"channels": list(data), "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
    os.replace(tmp, STATE)


def channel_values(layout: str, rgb, dimmer: int):
    k = dimmer / 255.0 if "d" not in layout else 1.0      # no dimmer channel: scale the colour
    r, g, b = (round(c * k) for c in rgb)
    vals = {"r": r, "g": g, "b": b, "w": min(r, g, b), "d": dimmer, "x": 0}
    bad = set(layout) - set(vals)
    if bad:
        raise SystemExit(f"unknown channel letter(s) {''.join(sorted(bad))} in {layout!r} (use r g b w d x)")
    return [vals[c] for c in layout]


def resolve(targets, cfg, default_channels):
    """Names / @addresses -> [(label, address, layout)]. No targets = every light in the config."""
    lights = cfg.get("lights", [])
    if not targets:
        if not lights:
            raise SystemExit("no lights in lights.json: give @ADDRESS (e.g. @1) or add them to the file")
        return [(l["name"], int(l["address"]), l.get("channels", "rgb")) for l in lights]
    out = []
    by_name = {l["name"]: l for l in lights}
    for t in targets:
        if t.startswith("@") and t[1:].isdigit():
            out.append((t, int(t[1:]), default_channels))
        elif t in by_name:
            l = by_name[t]
            out.append((t, int(l["address"]), l.get("channels", "rgb")))
        else:
            raise SystemExit(f"unknown light {t!r} (lights.json has: {', '.join(by_name) or 'none'}; "
                             f"or use @ADDRESS)")
    return out


def send(port, data, a):
    port.data[:] = data
    if a.forever:
        print("sending continuously, Ctrl+C to stop")
        try:
            while True:
                port.hold(1.0)
        except KeyboardInterrupt:
            print()
    else:
        port.hold(a.hold)


def cmd_set(a, cfg, rgb):
    data = bytearray(load_state())
    for label, addr, layout in resolve(a.targets, cfg, a.channels):
        vals = channel_values(layout, rgb, a.dimmer)
        if not 1 <= addr <= 512 - len(vals) + 1:
            raise SystemExit(f"{label}: channels {addr}..{addr + len(vals) - 1} outside 1..512")
        data[addr - 1:addr - 1 + len(vals)] = bytes(vals)
        print(f"{label:>10}  @{addr:<3}  {layout:<8} -> {' '.join(f'{v:3d}' for v in vals)}")
    with DMXPort(a.port) as port:
        save_state(data)
        send(port, data, a)


def cmd_list(a, cfg):
    lights = cfg.get("lights", [])
    print(f"lights.json ({len(lights)}):")
    for l in lights:
        print(f"  {l['name']:>10}  @{l['address']:<3}  {l.get('channels', 'rgb')}")
    print(f"\nRDM discovery on {a.port} ...")
    with DMXPort(a.port) as port:
        rdm = RDM(port, verbose=a.verbose)
        uids = rdm.discover()
        if not uids:
            if rdm.heard_anything:
                print("  no RDM light answered (replies were garbled/incomplete; try --verbose)")
            else:
                print("  nothing answered. Either the lights have no RDM, or the adapter cannot receive\n"
                      "  (most Open-DMX style dongles are transmit only). Use 'find' to see which light\n"
                      "  sits at which address, and put them in lights.json.")
            return
        print(f"  {len(uids)} light(s) found:")
        for uid in uids:
            info = rdm.info(uid)
            extra = "  ".join(f"{k} {v}" for k, v in info.items() if k != "uid")
            print(f"  {info['uid']}  {extra}")


def cmd_find(a, cfg):
    step = a.step or len(a.channels)
    vals = channel_values(a.channels, (255, 255, 255), 255)
    print(f"each start address lights up white for {a.dwell:g} s ({a.channels}, step {step}); "
          f"Ctrl+C stops (everything is set back to black)")
    with DMXPort(a.port) as port:
        try:
            for addr in range(a.start, a.to + 1, step):
                if addr + len(vals) - 1 > 512:
                    break
                port.data[:] = bytes(512)
                port.set(addr, vals)
                print(f"  @{addr}  (channels {addr}..{addr + len(vals) - 1})", flush=True)
                port.hold(a.dwell)
        except KeyboardInterrupt:
            print()
        finally:
            port.data[:] = bytes(512)
            port.hold(0.3)
            save_state(bytes(512))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=CONFIG, help="lights file (default lights.json next to this script)")
    ap.add_argument("--port", help="serial device (default: 'port' in lights.json, else /dev/dmx)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("list", help="lights in lights.json + RDM discovery")
    p.add_argument("--verbose", action="store_true", help="print every RDM exchange")

    for name in ("set", "off"):
        p = sub.add_parser(name, help="set a colour" if name == "set" else "black")
        if name == "set":
            p.add_argument("color", help="name, #rrggbb or r,g,b")
        p.add_argument("targets", nargs="*", help="light names from lights.json or @ADDRESS (default: all)")
        p.add_argument("--channels", default="rgb", help="layout for @ADDRESS targets (default rgb)")
        p.add_argument("--dimmer", type=int, default=255, help="0..255 (default 255)")
        p.add_argument("--hold", type=float, default=1.0, help="s to keep sending (default 1)")
        p.add_argument("--forever", action="store_true", help="keep sending until Ctrl+C")

    p = sub.add_parser("find", help="light each address in turn")
    p.add_argument("--channels", default="rgb", help="layout of one light (default rgb)")
    p.add_argument("--from", dest="start", type=int, default=1)
    p.add_argument("--to", type=int, default=64)
    p.add_argument("--step", type=int, help="address step (default: number of channels)")
    p.add_argument("--dwell", type=float, default=1.0, help="s per address (default 1)")

    a = ap.parse_args()
    cfg = load_config(a.config)
    a.port = a.port or cfg.get("port", "/dev/dmx")
    try:
        if a.cmd == "list":
            cmd_list(a, cfg)
        elif a.cmd == "set":
            cmd_set(a, cfg, parse_color(a.color))
        elif a.cmd == "off":
            cmd_set(a, cfg, (0, 0, 0))
        elif a.cmd == "find":
            cmd_find(a, cfg)
    except PermissionError:
        sys.exit(f"no access to {a.port} (run as root or add the user to the dialout group)")
    except FileNotFoundError as e:
        sys.exit(f"{e.filename or a.port}: not found (adapter plugged in?)")


if __name__ == "__main__":
    main()

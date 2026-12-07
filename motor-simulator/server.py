#!/usr/bin/env python3
"""Motor simulator server: holds the state of all motors and serves the 3D viewer.

    python3 server.py                     # http://localhost:8000/
    python3 server.py --port 8000 --config motors.json --bind 127.0.0.1

Endpoints:
    GET  /                  3D viewer
    GET  /api/config        motors.json (static configuration)
    GET  /api/state         {"seq", "t", "positions": {id: mm}}
    GET  /api/events        Server-Sent Events: the state above, pushed on change (at most 30/s,
                            always the latest; compact: "leds_hex", "bulbs_lit" = only the lit
                            bulbs, "dmx_map" only when it changed)
    POST /api/state         set positions (see below); values are clamped to [min, max]
    POST /api/reset         back to current_position_mm from motors.json

POST /api/state body, any of (can be combined):
    {"positions": {"L0@45": 120, "can1:3": 50}}             address -> mm
    {"positions": [{"layer": 0, "angle": 45, "position_mm": 120},
                   {"bus": "can1", "can_id": 3, "position_mm": 50},
                   {"id": "L2@15", "position_mm": 10}]}
    {"all": 150}                                            every motor
    {"layers": {"1": 200}}                                  every motor of a layer
Addresses: "L0@45" / "0@45" (layer@angle), "can1:3" (bus:can_id).
LED strip (ring around the base, ../led_strip/led_strip.json: count, zero_index, direction):
    {"led_ranges": [[start, stop, r, g, b], ...]}     same as the strip's own command (stop exclusive)
    {"leds": [[r, g, b], ...]}                          every LED, by LED number
    {"led_angles": {"90": [255, 0, 0]}}                 the LED nearest to an angle
The state carries "leds": [[r, g, b] per LED number]; /api/config carries "led_strip" with the
angle of every LED ("angles_deg").
Bulbs (one RGB light on every ball). The DMX mapping comes from ../event_bridge/layout_target.json
(written by mapper.py: "dmx" = start address of the light at a place, "dmx_channels" default "rgb";
letters r g b w d x as in ../light_bulbs). The file is re-read when it changes.
    {"bulbs": {"L1@90": [255, 0, 0]}}                   by place (any motor address above)
    {"bulbs_all": [0, 0, 255]}                          every ball
    {"dmx": {"4": [255, 0, 0]}}                         the light whose DMX start address is 4
    {"dmx_universe": [v1, v2, ...]}                     DMX channel values from channel 1 (what the
                                                        real adapter sends): every mapped light
                                                        takes its colour from its channels
The state carries "bulbs": {place: [r, g, b]} (every ball) and "dmx_map": {place: {"dmx",
"channels"}} (the mapped ones).
Reply: {"ok", "seq", "applied", "clamped": [ids], "errors": [msgs]}
"""
import argparse
import json
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
LED_DIR = os.path.join(os.path.dirname(HERE), "led_strip")
LAYOUT = os.path.join(os.path.dirname(HERE), "event_bridge", "layout_target.json")
DMX_LETTERS = set("rgbwdx")
SSE_HZ = 30.0          # max pushes per second to a viewer (/api/events)
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8", ".json": "application/json", ".svg": "image/svg+xml"}


def load_led_strip(path):
    """The LED ring from led_strip.json (None if missing / no count), with every LED's angle."""
    if not path or not os.path.isfile(path):
        return None
    sys.path.insert(0, os.path.dirname(os.path.abspath(path)))
    try:
        import led_strip
        cfg = led_strip.load_config(path)
        angles = led_strip.led_angles(cfg)
    except (ImportError, ValueError) as e:
        print(f"LED strip not shown ({path}: {e})", flush=True)
        return None
    return {"count": len(angles), "zero_index": int(cfg.get("zero_index", 0)) % len(angles),
            "direction": cfg.get("direction", "ccw"), "radius_mm": float(cfg.get("radius_mm", 520)),
            "angles_deg": angles}


def dmx_color(values, channels):
    """RGB of a light from its DMX channel values (letters r g b w d x, see ../light_bulbs)."""
    v = {c: 0 for c in "rgbw"}
    dim = 255
    for c, x in zip(channels, values):
        x = max(0, min(255, int(x)))
        if c in v:
            v[c] = x
        elif c == "d":
            dim = x
    return [min(255, (v[c] + v["w"]) * dim // 255) for c in "rgb"]


class DmxMap:
    """place -> {"dmx": start address, "channels": letters}, from layout_target.json, re-read when the
    file changes (the mapper edits it while the simulator runs)."""

    def __init__(self, path, places):
        self.path, self.places = path, places
        self.mtime, self.by_place = None, {}

    def get(self):
        try:
            mt = os.path.getmtime(self.path)
        except OSError:
            mt = None
        if mt == self.mtime:
            return self.by_place
        self.mtime, out = mt, {}
        try:
            with open(self.path) as f:
                motors = json.load(f).get("motors", [])
        except (OSError, ValueError) as e:
            print(f"DMX map not read ({self.path}: {e})", flush=True)
            motors = []
        for m in motors:
            if m.get("dmx") is None or m.get("id") not in self.places:
                continue
            ch = m.get("dmx_channels") or "rgb"
            if set(ch) - DMX_LETTERS:
                continue
            out[m["id"]] = {"dmx": int(m["dmx"]), "channels": ch}
        self.by_place = out
        print(f"DMX map: {len(out)} lights mapped ({self.path})", flush=True)
        return out


class Simulator:
    def __init__(self, config_path, led_path=None, layout_path=LAYOUT):
        with open(config_path) as f:
            self.config = json.load(f)
        self.motors = {m["id"]: m for m in self.config["motors"]}
        self.by_layer_angle = {(m["layer"], round(float(m["angle_deg"]), 3)): m for m in self.config["motors"]}
        self.by_can = {(m["bus"], int(m["can_id"])): m for m in self.config["motors"]}
        self.config["led_strip"] = self.led = load_led_strip(led_path)
        self.dmx_map = DmxMap(layout_path, set(self.motors))
        self.dmx_map.get()
        self.cond = threading.Condition()
        self.seq = 0
        self.t = time.time()
        self.positions = {}
        self.leds = []
        self.bulbs = {}
        self.reset()

    def reset(self):
        with self.cond:
            self.positions = {i: float(m.get("current_position_mm", m["min_length_mm"])) for i, m in self.motors.items()}
            self.leds = [[0, 0, 0] for _ in range(self.led["count"] if self.led else 0)]
            self.bulbs = {i: [0, 0, 0] for i in self.motors}
            self._changed()

    def _changed(self):
        self.seq += 1
        self.t = time.time()
        self.cond.notify_all()

    def _snap(self):
        return {"seq": self.seq, "t": self.t, "positions": dict(self.positions),
                "leds": [list(c) for c in self.leds],
                "bulbs": {k: list(c) for k, c in self.bulbs.items()}, "dmx_map": self.dmx_map.get()}

    # --- bulbs (one light per ball, DMX mapping from layout_target.json) -------------------------
    def _bulb_updates(self, body, errors):
        """[(place, [r, g, b])] from bulbs / bulbs_all / dmx / dmx_universe."""
        out = []

        def rgb(v):
            r, g, b = (max(0, min(255, int(x))) for x in v)
            return [r, g, b]
        try:
            if body.get("bulbs_all") is not None:
                c = rgb(body["bulbs_all"])
                out += [(p, c) for p in self.motors]
            for addr, c in (body.get("bulbs") or {}).items():
                m = self.resolve(addr)
                if m is None:
                    errors.append(f"bulbs: unknown place {addr!r}")
                else:
                    out.append((m["id"], rgb(c)))
            dmap = self.dmx_map.get() if ("dmx" in body or "dmx_universe" in body) else {}
            by_addr = {v["dmx"]: p for p, v in dmap.items()}
            for addr, c in (body.get("dmx") or {}).items():
                p = by_addr.get(int(addr))
                if p is None:
                    errors.append(f"dmx: no light mapped at address {addr} (layout_target.json)")
                else:
                    out.append((p, rgb(c)))
            uni = body.get("dmx_universe")
            if uni is not None:
                uni = list(uni)
                for p, v in dmap.items():
                    a, ch = v["dmx"], v["channels"]
                    vals = uni[a - 1:a - 1 + len(ch)]
                    out.append((p, dmx_color(vals + [0] * (len(ch) - len(vals)), ch)))
        except (TypeError, ValueError, AttributeError) as e:
            errors.append(f"bad bulb data: {e}")
        return out

    def snapshot(self):
        with self.cond:
            return self._snap()

    def wait_change(self, seq, timeout):
        with self.cond:
            self.cond.wait_for(lambda: self.seq != seq, timeout=timeout)
            return self._snap()

    # --- LED strip ----------------------------------------------------------
    def _led_updates(self, body, errors):
        """[(index, [r, g, b])] from led_ranges / leds / led_angles."""
        out = []
        if not any(k in body for k in ("led_ranges", "leds", "led_angles")):
            return out
        if not self.led:
            errors.append("no LED strip configured (../led_strip/led_strip.json)")
            return out
        n = self.led["count"]

        def rgb(v):
            r, g, b = (max(0, min(255, int(x))) for x in v)
            return [r, g, b]
        try:
            for item in body.get("led_ranges") or []:
                start, stop = max(0, int(item[0])), min(n, int(item[1]))
                c = rgb(item[2:5])
                out += [(i, c) for i in range(start, stop)]
            for i, c in enumerate((body.get("leds") or [])[:n]):
                out.append((i, rgb(c)))
            angles = self.led["angles_deg"]
            for deg, c in (body.get("led_angles") or {}).items():
                d = float(deg) % 360.0
                i = min(range(n), key=lambda k: min(abs(angles[k] - d), 360 - abs(angles[k] - d)))
                out.append((i, rgb(c)))
        except (TypeError, ValueError, IndexError) as e:
            errors.append(f"bad LED data: {e}")
        return out

    # --- addressing -------------------------------------------------------
    def resolve(self, addr):
        """addr: str ("L0@45", "0@45", "can1:3", exact id) or dict (id | layer+angle | bus+can_id)."""
        if isinstance(addr, dict):
            if "id" in addr:
                return self.resolve(str(addr["id"]))
            if "layer" in addr and ("angle" in addr or "angle_deg" in addr):
                a = float(addr.get("angle", addr.get("angle_deg")))
                return self.by_layer_angle.get((int(addr["layer"]), round(a % 360.0, 3)))
            if "bus" in addr and "can_id" in addr:
                return self.by_can.get((str(addr["bus"]), int(addr["can_id"])))
            return None
        s = str(addr).strip()
        if s in self.motors:
            return self.motors[s]
        try:
            if "@" in s:
                layer, angle = s.split("@", 1)
                layer = layer.strip().lstrip("Ll")
                return self.by_layer_angle.get((int(layer), round(float(angle) % 360.0, 3)))
            if ":" in s:
                bus, cid = s.split(":", 1)
                return self.by_can.get((bus.strip(), int(cid)))
        except ValueError:
            return None
        return None

    # --- updates ----------------------------------------------------------
    def apply(self, body):
        updates, errors = [], []  # (motor, value)

        def add(addr, value):
            m = self.resolve(addr)
            if m is None:
                errors.append(f"unknown motor {addr!r}")
                return
            try:
                updates.append((m, float(value)))
            except (TypeError, ValueError):
                errors.append(f"{m['id']}: bad value {value!r}")

        if not isinstance(body, dict):
            raise ValueError("body must be a JSON object")
        if "all" in body:
            for m in self.motors.values():
                add(m["id"], body["all"])
        for layer, value in (body.get("layers") or {}).items():
            ms = [m for m in self.motors.values() if str(m["layer"]) == str(layer).lstrip("Ll")]
            if not ms:
                errors.append(f"unknown layer {layer!r}")
            for m in ms:
                add(m["id"], value)
        pos = body.get("positions")
        if isinstance(pos, dict):
            for addr, value in pos.items():
                add(addr, value)
        elif isinstance(pos, list):
            for item in pos:
                if not isinstance(item, dict) or not any(k in item for k in ("position_mm", "position")):
                    errors.append(f"entry without position_mm: {item!r}")
                    continue
                add(item, item.get("position_mm", item.get("position")))
        elif pos is not None:
            errors.append("positions must be an object or a list")
        led_updates = self._led_updates(body, errors)
        bulb_updates = self._bulb_updates(body, errors)

        clamped = []
        with self.cond:
            for m, v in updates:
                lo, hi = float(m["min_length_mm"]), float(m["max_length_mm"])
                if v < lo or v > hi:
                    clamped.append(m["id"])
                    v = min(max(v, lo), hi)
                self.positions[m["id"]] = v
            for i, c in led_updates:
                self.leds[i] = c
            for p, c in bulb_updates:
                self.bulbs[p] = c
            if updates or led_updates or bulb_updates:
                self._changed()
            seq = self.seq
        n = len(updates) + len(led_updates) + len(bulb_updates)
        return {"ok": not errors, "seq": seq, "applied": n, "clamped": clamped, "errors": errors}


def make_handler(sim, quiet):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            if not quiet:
                sys.stderr.write("%s %s\n" % (self.address_string(), fmt % args))

        def _send(self, code, body, ctype="application/json"):
            if not isinstance(body, (bytes, bytearray)):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/api/config":
                return self._send(200, sim.config)
            if path == "/api/state":
                return self._send(200, sim.snapshot())
            if path == "/api/events":
                return self._events()
            if path == "/":
                path = "/index.html"
            full = os.path.realpath(os.path.join(WEB, path.lstrip("/")))
            if not full.startswith(os.path.realpath(WEB) + os.sep) or not os.path.isfile(full):
                return self._send(404, {"error": "not found"})
            with open(full, "rb") as f:
                self._send(200, f.read(), MIME.get(os.path.splitext(full)[1], "application/octet-stream"))

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path == "/api/reset":
                sim.reset()
                return self._send(200, {"ok": True, "seq": sim.seq})
            if path != "/api/state":
                return self._send(404, {"error": "not found"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                res = sim.apply(body)
            except (ValueError, json.JSONDecodeError) as e:
                return self._send(400, {"ok": False, "errors": [str(e)]})
            self._send(200 if res["applied"] or not res["errors"] else 400, res)

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.close_connection = True
            # Never let updates pile up for a slow viewer (they made it seconds late, then it jumped):
            # a small socket buffer makes the write block instead of queueing, and at most SSE_HZ
            # pushes per second; each push is the LATEST state (states in between are skipped).
            try:
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
            except OSError:
                pass
            last_map = [None]

            def compact(s):
                """Smaller event (~1 KB instead of ~2.3): lit bulbs only ("bulbs_lit", the others are
                off), LED colours as one hex string, the DMX map only when it changed."""
                out = {"seq": s["seq"], "t": s["t"], "positions": s["positions"],
                       "leds_hex": "".join("%02x%02x%02x" % tuple(c) for c in s["leds"]),
                       "bulbs_lit": {k: c for k, c in s["bulbs"].items() if any(c)}}
                if s["dmx_map"] != last_map[0]:
                    out["dmx_map"] = last_map[0] = s["dmx_map"]
                return b"data: " + json.dumps(out, separators=(",", ":")).encode() + b"\n\n"

            snap = sim.snapshot()
            try:
                self.wfile.write(compact(snap))
                self.wfile.flush()
                while True:
                    sent_at = time.time()
                    new = sim.wait_change(snap["seq"], timeout=15)
                    if new["seq"] == snap["seq"]:
                        self.wfile.write(b": ping\n\n")          # keep-alive
                    else:
                        time.sleep(max(0.0, 1.0 / SSE_HZ - (time.time() - sent_at)))
                        snap = sim.snapshot()                      # latest, after the wait
                        self.wfile.write(compact(snap))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Motor simulator server")
    ap.add_argument("--config", default=os.path.join(HERE, "motors.json"))
    ap.add_argument("--bind", default="127.0.0.1", help="0.0.0.0 to accept other machines")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--quiet", action="store_true", help="no per-request log")
    ap.add_argument("--leds", default=os.path.join(LED_DIR, "led_strip.json"),
                    help="LED ring config (count, zero_index, direction); '' = no LED strip")
    ap.add_argument("--layout", default=LAYOUT,
                    help="layout_target.json with the DMX address of each place's light (mapper.py)")
    args = ap.parse_args()
    sim = Simulator(args.config, args.leds, args.layout)
    srv = ThreadingHTTPServer((args.bind, args.port), make_handler(sim, args.quiet))
    srv.daemon_threads = True
    led = f", LED ring of {sim.led['count']}" if sim.led else ""
    print(f"{len(sim.motors)} motors from {args.config}{led}; viewer: http://{args.bind}:{args.port}/", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

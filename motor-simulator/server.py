#!/usr/bin/env python3
"""Motor simulator server: holds the state of all motors and serves the 3D viewer.

    python3 server.py                     # http://localhost:8000/
    python3 server.py --port 8000 --config motors.json --bind 127.0.0.1

Endpoints:
    GET  /                  3D viewer
    GET  /api/config        motors.json (static configuration)
    GET  /api/state         {"seq", "t", "positions": {id: mm}}
    GET  /api/events        Server-Sent Events: the state above, pushed on every change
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
Reply: {"ok", "seq", "applied", "clamped": [ids], "errors": [msgs]}
"""
import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8", ".json": "application/json", ".svg": "image/svg+xml"}


class Simulator:
    def __init__(self, config_path):
        with open(config_path) as f:
            self.config = json.load(f)
        self.motors = {m["id"]: m for m in self.config["motors"]}
        self.by_layer_angle = {(m["layer"], round(float(m["angle_deg"]), 3)): m for m in self.config["motors"]}
        self.by_can = {(m["bus"], int(m["can_id"])): m for m in self.config["motors"]}
        self.cond = threading.Condition()
        self.seq = 0
        self.t = time.time()
        self.positions = {}
        self.reset()

    def reset(self):
        with self.cond:
            self.positions = {i: float(m.get("current_position_mm", m["min_length_mm"])) for i, m in self.motors.items()}
            self._changed()

    def _changed(self):
        self.seq += 1
        self.t = time.time()
        self.cond.notify_all()

    def snapshot(self):
        with self.cond:
            return {"seq": self.seq, "t": self.t, "positions": dict(self.positions)}

    def wait_change(self, seq, timeout):
        with self.cond:
            self.cond.wait_for(lambda: self.seq != seq, timeout=timeout)
            return {"seq": self.seq, "t": self.t, "positions": dict(self.positions)}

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

        clamped = []
        with self.cond:
            for m, v in updates:
                lo, hi = float(m["min_length_mm"]), float(m["max_length_mm"])
                if v < lo or v > hi:
                    clamped.append(m["id"])
                    v = min(max(v, lo), hi)
                self.positions[m["id"]] = v
            if updates:
                self._changed()
            seq = self.seq
        return {"ok": not errors, "seq": seq, "applied": len(updates), "clamped": clamped, "errors": errors}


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
            snap = sim.snapshot()
            try:
                self.wfile.write(b"data: " + json.dumps(snap).encode() + b"\n\n")
                self.wfile.flush()
                while True:
                    new = sim.wait_change(snap["seq"], timeout=15)
                    if new["seq"] == snap["seq"]:
                        self.wfile.write(b": ping\n\n")          # keep-alive
                    else:
                        snap = new
                        self.wfile.write(b"data: " + json.dumps(snap).encode() + b"\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Motor simulator server")
    ap.add_argument("--config", default=os.path.join(HERE, "motors.json"))
    ap.add_argument("--bind", default="127.0.0.1", help="0.0.0.0 to accept other machines")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--quiet", action="store_true", help="no per-request log")
    args = ap.parse_args()
    sim = Simulator(args.config)
    srv = ThreadingHTTPServer((args.bind, args.port), make_handler(sim, args.quiet))
    srv.daemon_threads = True
    print(f"{len(sim.motors)} motors from {args.config}; viewer: http://{args.bind}:{args.port}/", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

"""Debug page server for bridge.py (standard library only).

    GET  /              web/ui.html
    GET  /api/state     snapshot of the bridge (tracking, conditions, rules, motors, log)
    GET  /api/events    Server-Sent Events: the snapshot ~10 times per second
    POST /api/enable    {"kind": "condition"|"rule", "name": "...", "enabled": true|false}
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


def start_ui(bridge, host, port, rate=10.0):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            try:
                if path in ("/", "/index.html"):
                    with open(os.path.join(WEB, "ui.html"), "rb") as f:
                        self._send(200, f.read(), "text/html; charset=utf-8")
                elif path == "/api/state":
                    self._send(200, bridge.snapshot())
                elif path == "/api/events":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    self.close_connection = True
                    while True:
                        self.wfile.write(b"data: " + json.dumps(bridge.snapshot()).encode() + b"\n\n")
                        self.wfile.flush()
                        time.sleep(1.0 / rate)
                else:
                    self._send(404, {"error": "not found"})
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            if self.path.split("?", 1)[0] != "/api/enable":
                return self._send(404, {"error": "not found"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                b = json.loads(self.rfile.read(n) or b"{}")
                bridge.set_enabled(b["kind"], b["name"], bool(b["enabled"]))
                self._send(200, {"ok": True})
            except (KeyError, ValueError) as e:
                self._send(400, {"ok": False, "error": f"bad request: {e}"})

    srv = ThreadingHTTPServer((host, port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True, name="ui").start()
    return srv

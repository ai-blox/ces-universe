"""Debug page server for bridge.py (standard library only).

    GET  /                  web/ui.html
    GET  /api/state         snapshot of the bridge (tracking, conditions, rules, motors, log, recording)
    GET  /api/events        Server-Sent Events: the snapshot ~10 times per second
    POST /api/enable        {"kind": "condition"|"rule", "name": "...", "enabled": true|false}
    POST /api/record        {"action": "start", "name": "..."} | {"action": "stop"} |
                            {"action": "delete", "name": "<recording dir>"}   (recorder.py)
    GET  /api/recordings    the recordings (name, start, duration, files + sizes)
    GET  /rec/<dir>/<file>  download a file of a recording (video.mp4, frames.jsonl, ...)
"""
import json
import os
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
CTYPES = {".mp4": "video/mp4", ".mjpg": "video/x-motion-jpeg", ".json": "application/json",
          ".jsonl": "application/x-ndjson"}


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

        def _file(self, path):
            """A recording file, streamed (videos are large); Range for seeking in the browser."""
            size = os.path.getsize(path)
            start, end = 0, size - 1
            rng = self.headers.get("Range", "")
            if rng.startswith("bytes="):
                a, _, b = rng[6:].split(",")[0].partition("-")
                try:
                    if a:
                        start, end = int(a), int(b) if b else size - 1
                    elif b:
                        start = max(0, size - int(b))
                except ValueError:
                    start, end = 0, size - 1
                end = min(end, size - 1)
                if start > end:
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{size}")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self.send_response(206)
                self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
            else:
                self.send_response(200)
            self.send_header("Content-Type", CTYPES.get(os.path.splitext(path)[1], "application/octet-stream"))
            self.send_header("Content-Length", str(end - start + 1))
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            with open(path, "rb") as f:
                f.seek(start)
                left = end - start + 1
                while left > 0:
                    chunk = f.read(min(1 << 20, left))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    left -= len(chunk)

        def do_GET(self):
            path = urllib.parse.unquote(self.path.split("?", 1)[0])
            try:
                if path in ("/", "/index.html"):
                    with open(os.path.join(WEB, "ui.html"), "rb") as f:
                        self._send(200, f.read(), "text/html; charset=utf-8")
                elif path == "/api/state":
                    self._send(200, bridge.snapshot())
                elif path == "/api/recordings":
                    self._send(200, bridge.recorder.list() if bridge.recorder else [])
                elif path.startswith("/rec/"):
                    parts = path[5:].split("/")
                    p = bridge.recorder.file_path(*parts) if bridge.recorder and len(parts) == 2 else None
                    if not p:
                        return self._send(404, {"error": "no such file"})
                    self._file(p)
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
            path = self.path.split("?", 1)[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
                b = json.loads(self.rfile.read(n) or b"{}")
                if path == "/api/enable":
                    bridge.set_enabled(b["kind"], b["name"], bool(b["enabled"]))
                    return self._send(200, {"ok": True})
                if path == "/api/record":
                    rec = bridge.recorder
                    if rec is None:
                        return self._send(400, {"ok": False, "error": "no recorder"})
                    act = b.get("action")
                    if act == "start":
                        return self._send(200, rec.start(b.get("name")))
                    if act == "stop":
                        return self._send(200, rec.stop())
                    if act == "delete":
                        return self._send(200, rec.delete(b.get("name")))
                    return self._send(400, {"ok": False, "error": f"bad action {act!r}"})
                self._send(404, {"error": "not found"})
            except (KeyError, ValueError, RuntimeError, OSError) as e:
                self._send(400, {"ok": False, "error": str(e)})

    srv = ThreadingHTTPServer((host, port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True, name="ui").start()
    return srv

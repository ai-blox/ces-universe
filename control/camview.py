"""camview: the camera page of the control screen: who the installation follows, a few frames a second.

While on (start() / stop(), autostart's camera page), a reader keeps the newest picture + persons
of the AI stream (pose_json_stream.py /bin/<camera>: JPEG and metadata of the same frame, so the
boxes sit on the picture). Every 1/fps s the newest one is scaled to 416x312, the boxes drawn on it
and sent to the screen (Screen.cam):
  - the main person, the one the event bridge follows (its /api/state debug.main; stable ids from
    the stream, so the id names the same person), thick yellow box + skeleton + "P<id>",
  - everybody else: thin grey box + id. Without the bridge: the largest box (what it would pick).
Right of the picture: "Person <id>", how many people, score / distance, what the bridge plays.
Needs cv2 + numpy (there on the box); without them the page says so. Nothing is read while off.
"""
import json
import struct
import threading
import time
import urllib.request

try:
    import cv2
    import numpy as np
except ImportError:          # the page then only says why there is no picture
    cv2 = np = None

W, H = 416, 312               # the board's picture size (firmware UI_CAM_W x UI_CAM_H)
MAIN = (0, 230, 255)          # BGR yellow: the tracked person
OTHER = (170, 170, 170)
SKELETON = [("left_shoulder", "right_shoulder"), ("left_shoulder", "left_elbow"), ("left_elbow", "left_wrist"),
            ("right_shoulder", "right_elbow"), ("right_elbow", "right_wrist"), ("left_shoulder", "left_hip"),
            ("right_shoulder", "right_hip"), ("left_hip", "right_hip"), ("left_hip", "left_knee"),
            ("left_knee", "left_ankle"), ("right_hip", "right_knee"), ("right_knee", "right_ankle"),
            ("nose", "left_eye"), ("nose", "right_eye")]
HINT = "press = back    hold = stop bridge"


def _area(b):
    return (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]) if b else 0


class CamView(threading.Thread):
    def __init__(self, screen, ai_port=8080, bridge_port=8090, camera=0, fps=3.0, quality=70,
                 min_score=0.5):
        super().__init__(daemon=True, name="camview")
        self.screen, self.ai_port, self.bridge_port = screen, ai_port, bridge_port
        self.camera, self.period, self.quality, self.min_score = camera, 1.0 / fps, quality, min_score
        self.on = threading.Event()
        self.lock = threading.Lock()
        self.latest = None            # (jpeg bytes, meta dict) newest frame from the stream
        self.seq = 0
        self.error = ""

    # --- control ---
    def start_view(self):
        self.error = ""
        self.on.set()
        if not self.is_alive():
            self.start()

    def stop_view(self):
        self.on.clear()

    # --- the stream reader (one connection while on) ---
    def _read(self):
        url = f"http://127.0.0.1:{self.ai_port}/bin/{self.camera}?depth=0"
        while self.on.is_set():
            try:
                with urllib.request.urlopen(url, timeout=3) as r:
                    self.error = ""
                    while self.on.is_set():
                        head = r.read(12)
                        if len(head) < 12:
                            break
                        lm, lj, ld = struct.unpack(">III", head)
                        m, jpg = r.read(lm), r.read(lj)
                        if ld:
                            r.read(ld)
                        with self.lock:
                            self.latest = (jpg, json.loads(m).get("meta", {}))
                            self.seq += 1
            except (OSError, ValueError) as e:
                self.error = f"AI stream: {e}"
                time.sleep(1)

    def _bridge(self):
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{self.bridge_port}/api/state", timeout=0.5) as r:
                return json.load(r)
        except (OSError, ValueError):
            return None

    # --- one picture ---
    def _render(self, jpg, meta, main_id):
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR) if jpg else None
        if img is None:
            img = np.zeros((H, W, 3), np.uint8)
        else:
            img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
        fw, fh = meta.get("size") or ((img.shape[1], img.shape[0]) if jpg else (W, H))   # box coordinates
        sx, sy = W / fw, H / fh
        font = cv2.FONT_HERSHEY_SIMPLEX
        persons = sorted(meta.get("persons", []), key=lambda p: p.get("id") == main_id)   # main on top
        for p in persons:
            b = p.get("box")
            if not b or (p.get("score") or 0) < self.min_score:
                continue
            main = p.get("id") == main_id
            col = MAIN if main else OTHER
            x1, y1, x2, y2 = (int(round(v)) for v in (b["x1"] * sx, b["y1"] * sy, b["x2"] * sx, b["y2"] * sy))
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 3 if main else 1)
            if main:
                kp = p.get("keypoints", {})
                ok = lambda n: n in kp and kp[n].get("conf", 1) >= 0.3   # noqa: E731
                for a, c in SKELETON:
                    if ok(a) and ok(c):
                        cv2.line(img, (int(kp[a]["x"] * sx), int(kp[a]["y"] * sy)),
                                 (int(kp[c]["x"] * sx), int(kp[c]["y"] * sy)), col, 2)
            label = f"P{p.get('id')}"
            (tw, th), _ = cv2.getTextSize(label, font, 0.7, 2)
            ty = max(y1, th + 6)
            cv2.rectangle(img, (x1, ty - th - 6), (x1 + tw + 6, ty), col, -1)
            cv2.putText(img, label, (x1 + 3, ty - 4), font, 0.7, (0, 0, 0), 2, cv2.LINE_AA)
        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        return enc.tobytes() if ok else None

    def _describe(self, meta, st):
        """(main id, title, text) from the frame and the bridge state (None: bridge not answering)."""
        persons = [p for p in meta.get("persons", []) if (p.get("score") or 0) >= self.min_score]
        lines = [f"{len(persons)} in view" if persons else "nobody in view"]
        if st is not None:
            main_id = (st.get("debug") or {}).get("main")
            rule = st.get("current")
            lines.append(f"playing: {rule or 'idle'}")
        else:
            big = max(persons, key=lambda p: _area(p.get("box")), default=None)
            main_id = big.get("id") if big else None
            lines.append("bridge not running")
        main = next((p for p in persons if p.get("id") == main_id), None)
        if main is None:
            return None, "Nobody tracked", "\n".join(lines)
        extra = f"score {main.get('score') or 0:.2f}"
        if main.get("depth_m") is not None:
            extra += f"   {main['depth_m']:.1f} m"
        lines.insert(1, extra)
        return main_id, f"Person {main_id}" + ("" if st is not None else " (largest)"), "\n".join(lines)

    def run(self):
        reader = None
        while True:
            self.on.wait()
            if reader is None or not reader.is_alive():
                reader = threading.Thread(target=self._read, daemon=True, name="camview-read")
                reader.start()
            t0, last = time.monotonic(), -1
            while self.on.is_set():
                with self.lock:
                    item, seq = self.latest, self.seq
                if cv2 is None:
                    self.screen.cam(title="No picture", text="cv2 / numpy missing on this box", hint=HINT)
                elif item is None or seq == last:
                    if self.error or item is None:
                        self.screen.cam(title="Camera", text=self.error or "waiting for the AI stream...", hint=HINT)
                else:
                    last = seq
                    jpg, meta = item
                    main_id, title, text = self._describe(meta, self._bridge())
                    pic = self._render(jpg, meta, main_id)
                    self.screen.cam(pic, title, text, HINT)
                t0 += self.period
                time.sleep(max(0.0, t0 - time.monotonic()))
                t0 = max(t0, time.monotonic() - self.period)
            with self.lock:
                self.latest = None

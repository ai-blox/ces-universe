"""recorder: record a session (camera video + what the AI saw + what the motors did) from the bridge.

Started / stopped from the debug page (Recording panel) or the API:
    POST /api/record {"action": "start", "name": "wave test"}   (name optional)
    POST /api/record {"action": "stop"}
    POST /api/record {"action": "delete", "name": "<recording dir>"}
    GET  /api/recordings                                         list
    GET  /rec/<recording dir>/<file>                             download a file

One directory per recording, <config recording.dir>/<YYYYmmdd-HHMMSS>[-name]/:
    video.mp4      the camera (H.264, encoded after the stop with ffmpeg; until then, or if the
                   encode fails, video.mjpg = the JPEG frames back to back)
    frames.jsonl   one line per video frame, same order as the video: {"i": frame number,
                   "t": time received, "meta": the AI's /stream frame (persons + keypoints, hands,
                   face, objects, depth; "ts" = capture time)}. Replay it through the bridge (new
                   rules / effects against the same people):  bridge.py --replay .../frames.jsonl
    motion.jsonl   one line per bridge tick (rate_hz): {"t", "rule", "effect", "rule_t" (s since
                   the rule started), "conds": active conditions, "ctx": tracked values (person
                   angle, hands, fingers, gesture...), "pos": motor positions in mm, in the order of
                   session.json "motors"}
    session.json   start / stop time, camera, frame count and fps, the motor layout (id, layer,
                   angle, radius, min / max mm), the rules and detection settings in use, and the
                   event log lines of the recording
To sync motion and video: frame i of video.mp4 is frames.jsonl line i; both have "t" (same clock).

Video: the AI's /stream/<camera> (frames + their metadata, already paired), opened only while
recording, at the size the AI streams (pose_json_stream.py --video-scale, default 0.5 = 320x240;
the coordinates in meta are camera pixels, meta["size"]). Raw MJPEG is ~0.6 MB/s at 320x240:
recording.max_s (1800 s) stops it, and it does not start with less than recording.min_free_gb free. Standard library only (+ ffmpeg for the mp4).
"""
import base64
import json
import os
import re
import shutil
import subprocess
import threading
import time
import urllib.request

NAME_RE = re.compile(r"^[0-9]{8}-[0-9]{6}(-[A-Za-z0-9_-]{1,40})?$")


def safe_name(name):
    return re.sub(r"[^A-Za-z0-9_-]+", "-", (name or "").strip()).strip("-")[:40]


class Recorder:
    def __init__(self, cfg, motors, log, here):
        """log(msg) writes to the bridge log; the bridge passes every log line to note()."""
        rc = cfg.get("recording", {})
        d = rc.get("dir", "../recordings")
        self.root = d if os.path.isabs(d) else os.path.normpath(os.path.join(here, d))
        self.max_s = float(rc.get("max_s", 1800))
        self.min_free = float(rc.get("min_free_gb", 2.0)) * 1e9
        self.encode = bool(rc.get("encode", True))
        self.cfg, self.motors, self.log = cfg, motors, log
        self.camera = cfg.get("detection", {}).get("camera", 0)
        self.lock = threading.Lock()
        self.cur = None                 # dict of the recording in progress
        self.encoding = {}              # name -> "encoding" | "error: ..."
        self.last_error = None
        if self.encode:                 # left as video.mjpg by a bridge stop / crash: encode now
            threading.Thread(target=self._leftovers, daemon=True, name="rec-leftovers").start()

    def _leftovers(self):
        if not os.path.isdir(self.root):
            return
        for n in sorted(os.listdir(self.root)):
            p = os.path.join(self.root, n)
            if not NAME_RE.match(n) or not os.path.isfile(os.path.join(p, "video.mjpg")) \
                    or os.path.exists(os.path.join(p, "video.mp4")):
                continue
            cur = {"name": n, "path": p, "frames": 0, "first_ts": None, "last_ts": None}
            try:
                with open(os.path.join(p, "frames.jsonl")) as f:
                    for line in f:
                        try:
                            ts = json.loads(line)["meta"].get("ts")
                        except (ValueError, KeyError, AttributeError):
                            continue
                        cur["frames"] += 1
                        if ts:
                            cur["first_ts"] = cur["first_ts"] or ts
                            cur["last_ts"] = ts
            except OSError:
                pass
            if cur["frames"]:
                self.encoding[n] = "encoding"
                self._to_mp4(cur)

    # ---- control --------------------------------------------------------------------------
    def start(self, name=None):
        with self.lock:
            if self.cur:
                raise RuntimeError(f"already recording ({self.cur['name']})")
            os.makedirs(self.root, exist_ok=True)
            free = shutil.disk_usage(self.root).free
            if free < self.min_free:
                raise RuntimeError(f"only {free / 1e9:.1f} GB free in {self.root}")
            n = time.strftime("%Y%m%d-%H%M%S") + (f"-{safe_name(name)}" if safe_name(name) else "")
            path = os.path.join(self.root, n)
            os.makedirs(path)
            now = time.time()
            self.cur = {
                "name": n, "path": path, "t0": now, "frames": 0, "ticks": 0, "bytes": 0,
                "video": open(os.path.join(path, "video.mjpg"), "wb"),
                "fjson": open(os.path.join(path, "frames.jsonl"), "w"),
                "motion": open(os.path.join(path, "motion.jsonl"), "w"),
                "stop": threading.Event(), "first_ts": None, "last_ts": None, "video_error": None,
                "log": [],
            }
            self.last_error = None
            self._write_session(self.cur, done=False)
            cur = self.cur
        threading.Thread(target=self._video, args=(cur,), daemon=True, name="rec-video").start()
        self.log(f"REC start {n}")
        return {"ok": True, "name": n}

    def stop(self, reason="stopped"):
        with self.lock:
            cur, self.cur = self.cur, None
            if not cur:
                raise RuntimeError("not recording")
            cur["stop"].set()
            cur["t1"] = time.time()
            for k in ("video", "fjson", "motion"):
                try:
                    cur[k].close()
                except OSError:
                    pass
        self._write_session(cur, done=True, reason=reason)
        self.log(f"REC {reason} {cur['name']}: {cur['t1'] - cur['t0']:.0f} s, {cur['frames']} frames")
        if self.encode and cur["frames"]:
            self.encoding[cur["name"]] = "encoding"
            threading.Thread(target=self._to_mp4, args=(cur,), daemon=True, name="rec-encode").start()
        return {"ok": True, "name": cur["name"]}

    def delete(self, name):
        if not NAME_RE.match(name or ""):
            raise ValueError(f"bad recording name {name!r}")
        with self.lock:
            if self.cur and self.cur["name"] == name:
                raise RuntimeError("recording in progress: stop it first")
        if self.encoding.get(name) == "encoding":
            raise RuntimeError("still encoding the video: try again in a moment")
        path = os.path.join(self.root, name)
        if not os.path.isdir(path):
            raise ValueError(f"no recording {name}")
        shutil.rmtree(path)
        self.encoding.pop(name, None)
        self.log(f"REC deleted {name}")
        return {"ok": True}

    # ---- called by the bridge ---------------------------------------------------------------
    def note(self, t, msg):
        """A bridge log line (events, effects, UI): kept in session.json "log"."""
        cur = self.cur
        if cur and len(cur["log"]) < 100000:
            cur["log"].append([round(t, 2), msg])


    def tick(self, now, rule, t_rule, ctx, positions):
        cur = self.cur
        if not cur:
            return
        if now - cur["t0"] > self.max_s:
            try:
                self.stop(f"stopped after max {self.max_s:.0f} s")
            except RuntimeError:
                pass
            return
        line = {"t": round(now, 3), "rule": rule.get("name"), "effect": rule.get("effect"),
                "rule_t": round(t_rule, 3), "conds": sorted(ctx.get("active", [])),
                "ctx": {k: v for k, v in ctx.items() if k != "active"},
                "pos": [positions[m["id"]] for m in self.motors]}
        with self.lock:
            if self.cur is cur:
                cur["motion"].write(json.dumps(line, default=str) + "\n")
                cur["ticks"] += 1

    # ---- video thread -----------------------------------------------------------------------
    def _video(self, cur):
        url = f"{self.cfg['axelera_url'].rstrip('/')}/stream/{self.camera}"
        while not cur["stop"].is_set():
            try:
                with urllib.request.urlopen(url, timeout=5) as r:
                    cur["video_error"] = None
                    for raw in r:
                        if cur["stop"].is_set():
                            return
                        if not raw.startswith(b"data: "):
                            continue
                        d = json.loads(raw[6:])
                        jpg = base64.b64decode(d["jpeg"])
                        meta = d.get("meta") or {}
                        with self.lock:
                            if self.cur is not cur:
                                return
                            cur["video"].write(jpg)
                            cur["fjson"].write(json.dumps({"i": cur["frames"], "t": round(time.time(), 3),
                                                           "meta": meta}) + "\n")
                            cur["frames"] += 1
                            cur["bytes"] += len(jpg)
                            ts = meta.get("ts")
                            if ts:
                                cur["first_ts"] = cur["first_ts"] or ts
                                cur["last_ts"] = ts
            except Exception as e:          # device restarting, network: try again
                if cur["video_error"] is None:
                    self.log(f"REC video: {type(e).__name__}: {e} (retrying)")
                cur["video_error"] = f"{type(e).__name__}: {e}"
                cur["stop"].wait(2.0)

    @staticmethod
    def _fps(cur):
        if cur.get("first_ts") and cur.get("last_ts") and cur["frames"] > 1 and cur["last_ts"] > cur["first_ts"]:
            return (cur["frames"] - 1) / (cur["last_ts"] - cur["first_ts"])
        return None

    def _to_mp4(self, cur):
        src, final = os.path.join(cur["path"], "video.mjpg"), os.path.join(cur["path"], "video.mp4")
        dst = final + ".tmp"            # renamed when complete: a killed encode leaves no video.mp4
        fps = self._fps(cur) or 30.0
        err = "ffmpeg not found"
        for codec in (["-c:v", "h264_rkmpp", "-b:v", "3M"], ["-c:v", "libx264", "-preset", "veryfast", "-crf", "23"]):
            if not shutil.which("ffmpeg"):
                break
            p = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "mjpeg",
                                "-framerate", f"{fps:.3f}", "-i", src, *codec, "-pix_fmt", "yuv420p",
                                "-movflags", "+faststart", "-f", "mp4", dst],
                               stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
            if p.returncode == 0 and os.path.getsize(dst) > 0:
                os.replace(dst, final)
                os.remove(src)
                self.encoding.pop(cur["name"], None)
                self.log(f"REC {cur['name']}: video.mp4 ready ({codec[1]}, {fps:.1f} fps)")
                return
            err = (p.stderr.strip().splitlines() or [f"exit {p.returncode}"])[-1]
        if os.path.exists(dst):
            os.remove(dst)
        self.encoding[cur["name"]] = f"error: {err} (video.mjpg kept)"
        self.log(f"REC {cur['name']}: mp4 encode failed: {err}; video.mjpg kept")

    # ---- session.json -------------------------------------------------------------------------
    def _write_session(self, cur, done, reason=None):
        t1 = cur.get("t1")
        s = {
            "name": cur["name"],
            "started": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(cur["t0"])), "t0": cur["t0"],
            "stopped": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t1)) if t1 else None, "t1": t1,
            "end": reason, "duration_s": round(t1 - cur["t0"], 1) if t1 else None,
            "camera": self.camera, "axelera_url": self.cfg.get("axelera_url"),
            "frames": cur["frames"], "video_fps": round(self._fps(cur), 2) if self._fps(cur) else None,
            "ticks": cur["ticks"], "rate_hz": self.cfg.get("rate_hz"),
            "files": {"video.mp4": "camera (H.264; video.mjpg = raw JPEGs before / without the encode)",
                      "frames.jsonl": "per video frame: i, t, meta (AI output)",
                      "motion.jsonl": "per bridge tick: t, rule, effect, rule_t, conds, ctx, pos (mm, motors order)"},
            "motors": [{"id": m["id"], "layer": m.get("layer"), "angle_deg": m.get("angle_deg"),
                        "radius_mm": m.get("radius_mm"), "min_mm": m["min_length_mm"], "max_mm": m["max_length_mm"]}
                       for m in self.motors],
            "rules": self.cfg.get("rules"), "idle": self.cfg.get("idle"),
            "detection": self.cfg.get("detection"),
            "log": list(cur["log"]) if done else [],
        }
        tmp = os.path.join(cur["path"], "session.json.tmp")
        with open(tmp, "w") as f:
            json.dump(s, f, indent=1)
        os.replace(tmp, os.path.join(cur["path"], "session.json"))

    # ---- state for the page -------------------------------------------------------------------
    def status(self):
        cur = self.cur
        st = {"active": bool(cur), "dir": self.root, "error": self.last_error,
              "encoding": dict(self.encoding), "max_s": self.max_s}
        if cur:
            st.update(name=cur["name"], elapsed_s=round(time.time() - cur["t0"], 1), frames=cur["frames"],
                      ticks=cur["ticks"], mb=round(cur["bytes"] / 1e6, 1),
                      fps=round(self._fps(cur), 1) if self._fps(cur) else None, video_error=cur["video_error"])
        return st

    def list(self):
        out = []
        if not os.path.isdir(self.root):
            return out
        for n in sorted(os.listdir(self.root), reverse=True):
            p = os.path.join(self.root, n)
            if not NAME_RE.match(n) or not os.path.isdir(p):
                continue
            files = {f: os.path.getsize(os.path.join(p, f)) for f in sorted(os.listdir(p))
                     if os.path.isfile(os.path.join(p, f)) and not f.endswith(".tmp")}
            try:
                with open(os.path.join(p, "session.json")) as f:
                    s = json.load(f)
            except (OSError, ValueError):
                s = {}
            out.append({"name": n, "started": s.get("started"), "duration_s": s.get("duration_s"),
                        "frames": s.get("frames"), "recording": bool(self.cur and self.cur["name"] == n),
                        "encoding": self.encoding.get(n), "files": files})
        return out

    def file_path(self, name, fname):
        """Absolute path of a recording's file, or None (no path tricks)."""
        if not NAME_RE.match(name or "") or "/" in fname or fname.startswith("."):
            return None
        p = os.path.join(self.root, name, fname)
        return p if os.path.isfile(p) else None

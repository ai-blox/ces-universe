#!/usr/bin/env python
"""Headless multi-USB-camera pose streaming + network server.

Runs on the Axelera AIPU, in parallel on each frame (network "pose-dets-depth"): YOLO26s pose,
YOLO26s COCO object detection and FastDepth monocular depth. Adds 21-point hand
landmarks (fingers) per wrist and a smile score per face on the RK3588 NPU (CPU
fallback), prints one JSON line per frame to stdout, and serves the camera frames + pose metadata over HTTP so a PC
can render the inference. Nothing is shown on the device's screen.

HTTP endpoints (default port 8080):
    /                     browser viewer: draws frames + skeletons client-side
    /bin/<id>             binary per-frame [u32 meta_len][u32 jpeg_len][u32 depth_len][meta][jpeg][depth png]
                          (used by viewer; ?video=0 / ?depth=0 to skip the images)
    /stream/<id>          SSE: per-frame {"meta":..., "jpeg": base64} (synced pair)
    /video/<id>.mjpg      raw camera MJPEG (VLC / OpenCV / <img>)
    /meta                 SSE: pose (+hands, smile) JSON for all streams
    /info                 JSON: stream list
    /time                 JSON: device clock (for latency measurement)

Usage (inside the Voyager SDK container, venv activated):
    python pose_json_stream.py
    python pose_json_stream.py --sources usb:0:640x480@30 --min-score 0.4 --port 8080 --quiet
    python pose_json_stream.py --network yolo26spose-coco-onnx    # pose only (no objects / depth)

Parallel networks: models/pose-dets-depth.yaml (default), models/pose-det-depth.yaml (see tools/metis/link_builds.sh).
Person ids are stable: a person keeps the same "id" while seen (box overlap from frame to frame,
held --track-hold s through a dropout), persons listed by id. See PersonIds.
Per frame JSON: persons (+hands, face/smile, depth_m), objects (label, score, box, depth_m),
depth (summary of the depth map: size, center_m, ...).
"""
import argparse
import base64
import json
import os
import signal
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

cv2.setNumThreads(1)  # avoid oversubscribing cores shared with the GStreamer pipeline

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(HERE)
sys.path.append("/home/ubuntu/voyager-sdk")

from axelera.app import create_inference_stream  # noqa: E402

COCO_KEYPOINTS = [
    "nose", "left_eye", "right_eye", "left_ear", "right_ear",
    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
    "left_wrist", "right_wrist", "left_hip", "right_hip",
    "left_knee", "right_knee", "left_ankle", "right_ankle",
]


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--network", default="pose-dets-depth",
                   help="pose-dets-depth (pose + yolo26s objects + depth), pose-det-depth (yolo26n objects) "
                        "or a single pose network")
    p.add_argument("--sources", nargs="+", default=["usb:0:640x480@30"])
    p.add_argument("--aipu-cores", type=int, default=4)
    p.add_argument("--low-latency", action=argparse.BooleanOptionalAction, default=True,
                   help="SDK low-latency mode: GStreamer queues of 1 instead of 4 "
                        "(cuts ~190 ms of pipeline latency; default on)")
    p.add_argument("--frame-rate", type=int, default=0,
                   help="pace sources to this fps (useful for video files; 0 = native)")
    p.add_argument("--drop-late", action=argparse.BooleanOptionalAction, default=True,
                   help="let the SDK pipeline drop results Python can't take in time instead of "
                        "stalling (keeps latency low under load; default on)")
    p.add_argument("--min-score", type=float, default=0.0, help="drop persons below this score")
    p.add_argument("--track-hold", type=float, default=1.0,
                   help="stable person ids: keep a person's id through this many seconds unseen "
                        "(0 = no tracking, ids are the network's order)")
    p.add_argument("--det-min-score", type=float, default=0.0,
                   help="drop detected objects below this score (the network already uses 0.4)")
    p.add_argument("--det-persons", action=argparse.BooleanOptionalAction, default=True,
                   help="keep 'person' in objects (already covered by the pose model); --no-det-persons drops them")
    p.add_argument("--depth-max", type=float, default=8.0,
                   help="depth (m) mapped to 255 in the depth image sent to the viewer")
    p.add_argument("--pretty", action="store_true", help="indent JSON output")
    p.add_argument("--quiet", action="store_true", help="don't print JSON to the console")
    p.add_argument("--hands", action=argparse.BooleanOptionalAction, default=True,
                   help="21-point hand/finger landmarks per wrist (default on)")
    p.add_argument("--hand-model", default=os.path.join(HERE, "hand_models",
                                                         "handpose_estimation_mediapipe_2023feb.onnx"))
    p.add_argument("--hand-min-score", type=float, default=0.5, help="hand presence threshold")
    p.add_argument("--hand-threads", type=int, default=2, help="CPU threads per camera for hand model")
    p.add_argument("--smile", action=argparse.BooleanOptionalAction, default=True,
                   help="smile score per face (FER+ happiness probability, default on)")
    p.add_argument("--npu", action=argparse.BooleanOptionalAction, default=True,
                   help="run hand + smile models on the RK3588 NPU, one NPU core per camera "
                        "(default; falls back to CPU if unavailable). --no-npu = CPU")
    p.add_argument("--stats", type=float, default=0,
                   help="print per-stream fps / skipped frames / hand time to stderr every N s")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8080, help="HTTP port (0 disables the server)")
    p.add_argument("--jpeg-quality", type=int, default=70)
    p.add_argument("--video-scale", type=float, default=0.5,
                   help="scale of the JPEG frames sent to the viewer (0.5 = 320x240 for 640x480 cameras)")
    return p.parse_args()


# ----------------------------------------------------------------------------- pose -> dict

def r(v, n=1):
    return round(float(v), n)


def pose_meta(frame_result):
    meta = frame_result.meta
    if meta is None:
        return None
    for _name, m in meta.items():
        if hasattr(m, "keypoints") and hasattr(m, "boxes"):
            return m
    return None


def detection_meta(frame_result):
    """Object detection result (boxes + class_ids, no keypoints), or None."""
    for _name, m in (frame_result.meta or {}).items():
        if hasattr(m, "class_ids") and hasattr(m, "boxes") and not hasattr(m, "keypoints"):
            return m
    return None


def depth_map(frame_result):
    """FastDepth output as a 2D float32 array in metres (224x224), or None."""
    for _name, m in (frame_result.meta or {}).items():
        img = getattr(m, "img", None)
        if isinstance(img, np.ndarray):
            return np.array(np.squeeze(img), dtype=np.float32)  # copy: used later in the worker thread
    return None


def label_name(labels, cid):
    try:
        if isinstance(labels, (tuple, list)):
            return str(labels[cid])
        return labels(cid).name
    except Exception:
        return str(cid)


def objects_list(m, min_score, keep_persons):
    out = []
    if m is None:
        return out
    for i in range(len(m.boxes)):
        score = float(m.scores[i])
        if score < min_score:
            continue
        cid = int(m.class_ids[i])
        label = label_name(m.labels, cid) if m.labels is not None else str(cid)
        if not keep_persons and label == "person":
            continue
        x1, y1, x2, y2 = (r(v) for v in m.boxes[i][:4])
        out.append({"label": label, "class_id": cid, "score": r(score, 3),
                    "box": {"x1": x1, "y1": y1, "x2": x2, "y2": y2}})
    return out


def box_depth(depth, box, w, h, shrink=0.3):
    """Median depth (m) of the central part of a box given in camera pixels.
    FastDepth sees the whole frame resized (not letterboxed) to its input size."""
    dh, dw = depth.shape
    cx, cy = (box["x1"] + box["x2"]) / 2, (box["y1"] + box["y2"]) / 2
    hw, hh = (box["x2"] - box["x1"]) * shrink / 2, (box["y2"] - box["y1"]) * shrink / 2
    x1 = int(np.clip((cx - hw) * dw / w, 0, dw - 1)); x2 = int(np.clip((cx + hw) * dw / w, 0, dw - 1)) + 1
    y1 = int(np.clip((cy - hh) * dh / h, 0, dh - 1)); y2 = int(np.clip((cy + hh) * dh / h, 0, dh - 1)) + 1
    return r(np.median(depth[y1:y2, x1:x2]), 2)


def add_depth(d, depth):
    """Depth summary + per person / object distance (m)."""
    w, h = d["size"] or (640, 480)
    dh, dw = depth.shape
    d["depth"] = {"size": [dw, dh], "min_m": r(depth.min(), 2), "max_m": r(depth.max(), 2),
                  "center_m": r(np.median(depth[dh * 2 // 5: dh * 3 // 5, dw * 2 // 5: dw * 3 // 5]), 2)}
    for item in d["persons"] + d.get("objects", []):
        if "box" in item:
            item["depth_m"] = box_depth(depth, item["box"], w, h)


def frame_to_dict(frame_result, sources, min_score, det_min_score=0.0, det_persons=True):
    sid = frame_result.stream_id
    out = {
        "ts": round(time.time(), 3),
        "stream_id": sid,
        "source": sources[sid] if 0 <= sid < len(sources) else None,
        "size": [frame_result.image.width, frame_result.image.height] if frame_result.image else None,
        "persons": [],
    }
    det = detection_meta(frame_result)
    if det is not None:
        out["objects"] = objects_list(det, det_min_score, det_persons)
    m = pose_meta(frame_result)
    if m is None:
        return out
    kps, boxes, scores = m.keypoints, m.boxes, m.scores
    for i in range(len(kps)):
        score = float(scores[i]) if i < len(scores) else None
        if score is not None and score < min_score:
            continue
        person = {"id": i, "score": r(score, 3) if score is not None else None}
        if i < len(boxes):
            x1, y1, x2, y2 = (r(v) for v in boxes[i][:4])
            person["box"] = {"x1": x1, "y1": y1, "x2": x2, "y2": y2}
        pts = {}
        for k, kp in enumerate(kps[i]):
            name = COCO_KEYPOINTS[k] if k < len(COCO_KEYPOINTS) else f"kp{k}"
            pt = {"x": r(kp[0]), "y": r(kp[1])}
            if len(kp) > 2:
                pt["conf"] = r(kp[2], 3)
            pts[name] = pt
        person["keypoints"] = pts
        out["persons"].append(person)
    return out


# ----------------------------------------------------------------------------- image -> BGR

def _iou(a, b):
    ix = max(0.0, min(a["x2"], b["x2"]) - max(a["x1"], b["x1"]))
    iy = max(0.0, min(a["y2"], b["y2"]) - max(a["y1"], b["y1"]))
    inter = ix * iy
    union = (a["x2"] - a["x1"]) * (a["y2"] - a["y1"]) + (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]) - inter
    return inter / union if union > 0 else 0.0


class PersonIds:
    """Stable person ids for one camera: the pose network lists persons in no fixed order, so
    person["id"] (its index) swaps between people from frame to frame. Each person is matched to the
    track whose last box overlaps it most (IoU >= min_iou, or centre within max_jump box widths,
    greedy best-first) and takes that track's id; unmatched persons get the lowest free id. A track
    survives hold_s without a match (pose dropout, occlusion), so a person keeps their id through a
    short miss. Persons are listed by id: persons[0] is the person seen longest (lowest id)."""

    def __init__(self, hold_s=1.0, min_iou=0.25, max_jump=0.5):
        self.hold_s, self.min_iou, self.max_jump = hold_s, min_iou, max_jump
        self.tracks = {}          # id -> {"box", "seen"}

    def _fit(self, tb, b):
        """Match score of box b to track box tb, None = no match."""
        iou = _iou(tb, b)
        tw = max(tb["x2"] - tb["x1"], 1.0)
        jump = abs((b["x1"] + b["x2"]) / 2 - (tb["x1"] + tb["x2"]) / 2) / tw
        if iou >= self.min_iou or jump <= self.max_jump:
            return iou - 0.2 * jump
        return None

    def assign(self, persons, now, dup_iou=0.7):
        """Sets person["id"] in place, sorts persons by id. Drops duplicate detections first (two
        boxes of the same person, IoU >= dup_iou: the lower score goes), else they fight for one id."""
        keep = []
        for p in sorted(persons, key=lambda p: -(p.get("score") or 0)):
            if not p.get("box") or all(not q.get("box") or _iou(p["box"], q["box"]) < dup_iou for q in keep):
                keep.append(p)
        persons[:] = keep
        self.tracks = {i: t for i, t in self.tracks.items() if now - t["seen"] <= self.hold_s}
        pairs = []
        for k, p in enumerate(persons):
            if p.get("box"):
                for i, t in self.tracks.items():
                    s = self._fit(t["box"], p["box"])
                    if s is not None:
                        pairs.append((s, k, i))
        got, used = {}, set()
        for s, k, i in sorted(pairs, reverse=True):
            if k not in got and i not in used:
                got[k] = i
                used.add(i)
        for k, p in enumerate(persons):
            i = got.get(k)
            if i is None:
                i = next(n for n in range(len(self.tracks) + len(persons) + 1) if n not in self.tracks)
            if p.get("box"):
                self.tracks[i] = {"box": p["box"], "seen": now}
            else:
                self.tracks.setdefault(i, {"box": {"x1": 0, "y1": 0, "x2": 0, "y2": 0}, "seen": now})
            p["id"] = i
        persons.sort(key=lambda p: p["id"])


def to_bgr(a, color_format, w, h):
    """Convert a raw frame array (axelera Image.asarray()) to a BGR numpy array."""
    fmt = color_format.split(".")[-1].upper()
    if fmt == "BGR":
        return a.copy()
    if fmt == "RGB":
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if fmt == "BGRA":
        return cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    if fmt == "RGBA":
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    if fmt == "NV12":
        return cv2.cvtColor(a.reshape(h * 3 // 2, w), cv2.COLOR_YUV2BGR_NV12)
    if fmt == "NV16":
        # Y plane (h x w) followed by interleaved UV plane (h x w) -> repack as YUY2
        a = a.reshape(h * 2, w)
        yuy2 = np.empty((h, w, 2), np.uint8)
        yuy2[..., 0] = a[:h]
        yuy2[..., 1] = a[h:]
        return cv2.cvtColor(yuy2, cv2.COLOR_YUV2BGR_YUY2)
    if fmt in ("YUY2", "YUYV"):
        return cv2.cvtColor(a.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    if fmt == "GRAY":
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported color format {fmt}")


# ----------------------------------------------------------------------------- broadcast hub

class StreamSlot:
    """Per-camera worker. The inference loop only hands over the newest frame;
    this thread adds hand landmarks, prints the JSON line, publishes metadata and
    (only while a client watches) encodes the JPEG. If it falls behind, older
    frames are skipped, so latency never builds up."""

    def __init__(self, sid, quality, emit, hands=None, smile=None, npu=None, video_scale=0.5, depth_max=8.0):
        self.sid = sid
        self.quality = quality
        self.emit = emit          # callable(meta_json) -> console + /meta
        self.hands = hands        # HandTracker or None
        self.smile = smile        # SmileDetector or None
        self.npu = npu            # NpuHelper or None (shared by hands + smile)
        self.cond = threading.Condition()
        self.raw = None           # (frame, frame dict, timing, depth map or None)
        self.raw_seq = 0
        self.out = None           # (jpeg_bytes, meta_json, timing, depth_png_bytes)
        self.out_seq = 0
        self.clients = 0          # all /bin, /stream, /video clients
        self.video_clients = 0    # clients that want JPEG frames
        self.video_scale = video_scale
        self.depth_max = depth_max
        self.skipped = 0
        self.stat_n = 0
        self.stat_hands_s = 0.0
        self.lat = np.zeros(5)    # sums: pipeline, sdk queue, worker wait, worker, total (src->emit)
        self.running = True
        self.thread = threading.Thread(target=self._work, daemon=True, name=f"cam{sid}")
        self.thread.start()

    def push(self, image, d, timing, depth=None):
        need_image = self.video_clients > 0 or self.hands is not None or self.smile is not None
        frame = ((image.asarray().copy(), str(image.color_format), image.width, image.height)
                 if need_image else None)
        with self.cond:
            if self.raw is not None:
                self.skipped += 1
            self.raw = (frame, d, timing, depth)
            self.raw_seq += 1
            self.cond.notify_all()

    def _work(self):
        last = 0
        while self.running:
            with self.cond:
                self.cond.wait_for(lambda: self.raw_seq != last or not self.running, timeout=1.0)
                if self.raw_seq == last or self.raw is None:
                    continue
                last = self.raw_seq
                frame, d, timing, depth = self.raw
                self.raw = None
            try:
                t0 = time.time()
                bgr = to_bgr(*frame) if frame is not None else None
                if bgr is not None and d["persons"]:
                    if self.hands is not None:
                        self.hands.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), d["persons"])
                    if self.smile is not None:
                        self.smile.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), d["persons"])
                if depth is not None:
                    add_depth(d, depth)
                t_hands = time.time()
                meta_json = json.dumps(d)
                self.emit(meta_json, d)
                t_emit = time.time()
                self.stat_n += 1
                self.stat_hands_s += t_hands - t0
                self.lat += (timing["sink"] - timing["src"], timing["loop"] - timing["sink"],
                             t0 - timing["loop"], t_emit - t0, t_emit - timing["src"])
                if self.clients > 0:
                    jpg = b""
                    if self.video_clients > 0 and bgr is not None:
                        img = bgr
                        if self.video_scale != 1.0:
                            img = cv2.resize(bgr, None, fx=self.video_scale, fy=self.video_scale,
                                             interpolation=cv2.INTER_AREA)
                        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                        jpg = enc.tobytes() if ok else b""
                    dpng = b""
                    if depth is not None:
                        # 8-bit grey, 0..depth_max m -> 0..255 (PNG: lossless, the viewer reads values back)
                        g = np.clip(depth * (255.0 / self.depth_max), 0, 255).astype(np.uint8)
                        ok, enc = cv2.imencode(".png", g, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                        dpng = enc.tobytes() if ok else b""
                    timing = dict(timing, enc_start=t0, hands=t_hands, enc=time.time())
                    with self.cond:
                        self.out = (jpg, meta_json, timing, dpng)
                        self.out_seq += 1
                        self.cond.notify_all()
            except Exception as e:  # never kill the worker
                print(f"# stream {self.sid} worker error: {e!r}", file=sys.stderr, flush=True)

    def frames(self, video=True):
        """Generator yielding (jpeg, meta_json, timing, depth_png) for a client. jpeg is b"" when no client
        wants video; a video=False client never triggers JPEG encoding."""
        with self.cond:
            self.clients += 1
            self.video_clients += int(video)
        try:
            last = 0
            while self.running:
                with self.cond:
                    self.cond.wait_for(lambda: self.out_seq != last or not self.running, timeout=2.0)
                    if self.out_seq == last:
                        continue
                    last = self.out_seq
                    item = self.out
                yield item
        finally:
            with self.cond:
                self.clients -= 1
                self.video_clients -= int(video)

    def stop(self):
        with self.cond:
            self.running = False
            self.cond.notify_all()
        if self.thread is not threading.current_thread():
            self.thread.join(timeout=5)


class MetaHub:
    def __init__(self):
        self.cond = threading.Condition()
        self.items = []
        self.seq = 0
        self.clients = 0

    def push(self, meta_json):
        if self.clients <= 0:
            return
        with self.cond:
            self.items.append(meta_json)
            self.items = self.items[-64:]
            self.seq += 1
            self.cond.notify_all()

    def events(self):
        with self.cond:
            self.clients += 1
            last = self.seq
        try:
            while True:
                with self.cond:
                    self.cond.wait_for(lambda: self.seq != last, timeout=2.0)
                    n = min(self.seq - last, len(self.items))
                    batch = self.items[-n:] if n else []
                    last = self.seq
                if not batch:
                    yield None  # keepalive
                for b in batch:
                    yield b
        finally:
            with self.cond:
                self.clients -= 1


# ----------------------------------------------------------------------------- HTTP

VIEWER_HTML = r"""<!doctype html>
<html><head><meta charset="utf-8"><title>Axelera Viewer</title>
<style>
 body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
 header{padding:8px 16px;background:#1b1b1b;display:flex;gap:16px;align-items:center;flex-wrap:wrap}
 #grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:8px;padding:8px}
 .cell{background:#000;position:relative}
 .cell canvas{width:100%;display:block;max-height:calc(100vh - 80px);object-fit:contain}
 .lbl{position:absolute;left:6px;top:4px;background:#000a;padding:2px 6px;border-radius:3px;font:12px ui-monospace,monospace;white-space:pre}
 #clock{display:none;font:bold 64px ui-monospace,monospace;color:#fff;background:#000;padding:8px 16px;text-align:center}
 label{user-select:none}
 .depth canvas{cursor:crosshair}
 .legend{position:absolute;right:6px;bottom:6px;width:180px;height:10px;border:1px solid #0008;
         background:linear-gradient(to right,#7a0403,#f66b19,#e4cf33,#a3fd3d,#28bceb,#4040a2,#30123b)}
 .legend span{position:absolute;top:-17px;font:11px ui-monospace,monospace;color:#ddd;text-shadow:0 0 3px #000}
</style></head><body>
<header><b>Axelera viewer</b>
 <label>min score <input id="ms" type="range" min="0" max="1" step="0.05" value="0.3"> <span id="msv">0.3</span></label>
 <label>min kp conf <input id="kc" type="range" min="0" max="1" step="0.05" value="0.3"> <span id="kcv">0.3</span></label>
 <label><input id="bx" type="checkbox" checked> boxes</label>
 <label><input id="hd" type="checkbox" checked> hands</label>
 <label><input id="sm" type="checkbox" checked> smile</label>
 <label><input id="ob" type="checkbox" checked> objects</label>
 <label><input id="obp" type="checkbox"> objects: persons</label>
 <label><input id="dp" type="checkbox" checked> depth</label>
 <label><input id="vd" type="checkbox" checked> video</label>
 <label><input id="ck" type="checkbox"> latency clock</label>
 <span id="off" style="opacity:.6"></span>
</header>
<div id="clock"></div>
<div id="grid"></div>
<script>
const KP=["nose","left_eye","right_eye","left_ear","right_ear","left_shoulder","right_shoulder","left_elbow","right_elbow","left_wrist","right_wrist","left_hip","right_hip","left_knee","right_knee","left_ankle","right_ankle"];
const SK=[[15,13],[13,11],[16,14],[14,12],[11,12],[5,11],[6,12],[5,6],[5,7],[6,8],[7,9],[8,10],[1,2],[0,1],[0,2],[1,3],[2,4],[3,5],[4,6]];
const HKP=["wrist","thumb_cmc","thumb_mcp","thumb_ip","thumb_tip","index_finger_mcp","index_finger_pip","index_finger_dip","index_finger_tip","middle_finger_mcp","middle_finger_pip","middle_finger_dip","middle_finger_tip","ring_finger_mcp","ring_finger_pip","ring_finger_dip","ring_finger_tip","pinky_mcp","pinky_pip","pinky_dip","pinky_tip"];
const FING=[[0,1,2,3,4],[0,5,6,7,8],[0,9,10,11,12],[0,13,14,15,16],[0,17,18,19,20],[5,9,13,17]];
const FCOL=["#ff9f40","#ffe14d","#5dff7a","#4dc3ff","#c77dff","#ffffff"];
function drawHand(ctx,h){
  const k=HKP.map(n=>h.keypoints[n]);
  ctx.lineWidth=2;
  FING.forEach((f,i)=>{ctx.strokeStyle=FCOL[i];ctx.beginPath();ctx.moveTo(k[f[0]].x,k[f[0]].y);
    for(const j of f.slice(1)) ctx.lineTo(k[j].x,k[j].y); ctx.stroke();});
  for(let j=0;j<k.length;j++){ctx.fillStyle=j%4===0?"#fff":FCOL[Math.min(5,Math.floor((j-1)/4))];
    ctx.beginPath();ctx.arc(k[j].x,k[j].y,2.5,0,7);ctx.fill();}
}
const COL=["#ff4d4d","#4dff88","#4da6ff","#ffd24d","#ff4dff","#4dffff"];
const $=id=>document.getElementById(id);
for(const [i,v] of [["ms","msv"],["kc","kcv"]]) $(i).oninput=()=>$(v).textContent=$(i).value;
$("vd").onchange=()=>views.forEach(v=>v.ctrl&&v.ctrl.abort());  // reconnect with/without video
$("dp").onchange=()=>{views.forEach(v=>{v.dcell.style.display=$("dp").checked?"":"none";v.ctrl&&v.ctrl.abort();});};

// depth colour map (turbo, near = red, far = blue), indexed by the 8-bit depth value
const LUT=new Uint8Array(256*3);
for(let i=0;i<256;i++){const t=1-i/255;
  const c=[34.61+t*(1172.33-t*(10793.56-t*(33300.12-t*(38394.49-t*14825.05)))),
           23.31+t*(557.33+t*(1225.33-t*(3574.96-t*(1073.77+t*707.56)))),
           27.2+t*(3211.1-t*(15327.97-t*(27814-t*(22569.18-t*6838.66))))];
  for(let k=0;k<3;k++) LUT[i*3+k]=Math.max(0,Math.min(255,c[k]));}
const ocolor=s=>{let h=0;for(const ch of s)h=(h*31+ch.charCodeAt(0))%360;return `hsl(${h},90%,60%)`;};
const dist=x=>x===undefined||x===null?"":` ${x.toFixed(1)}m`;
function drawObjects(ctx,m){
  if(!$("ob").checked||!m.objects) return;
  ctx.save();ctx.setLineDash([6,4]);ctx.lineWidth=2;ctx.font="bold 13px sans-serif";
  for(const o of m.objects){
    if(o.label==="person"&&!$("obp").checked) continue;
    const b=o.box,c=ocolor(o.label);ctx.strokeStyle=c;ctx.strokeRect(b.x1,b.y1,b.x2-b.x1,b.y2-b.y1);
    const t=`${o.label} ${(o.score*100).toFixed(0)}%${dist(o.depth_m)}`;const w=ctx.measureText(t).width;
    const y=b.y2+17>ctx.canvas.height?b.y2-3:b.y2+15;
    ctx.fillStyle="#000b";ctx.fillRect(b.x1,y-13,w+6,17);ctx.fillStyle=c;ctx.fillText(t,b.x1+3,y);
  }
  ctx.restore();
}
function drawDepth(v,dep,m){
  const ctx=v.dctx, W=m.size?m.size[0]:640, H=m.size?m.size[1]:480;
  if(ctx.canvas.width!==W||ctx.canvas.height!==H){ctx.canvas.width=W;ctx.canvas.height=H;}
  const {w,h,g}=dep;
  if(!v.doff||v.doff.width!==w||v.doff.height!==h){v.doff=new OffscreenCanvas(w,h);v.dimg=new ImageData(w,h);}
  const px=v.dimg.data;
  for(let i=0;i<w*h;i++){const j=g[i]*3;px[i*4]=LUT[j];px[i*4+1]=LUT[j+1];px[i*4+2]=LUT[j+2];px[i*4+3]=255;}
  v.doff.getContext("2d").putImageData(v.dimg,0,0);
  ctx.imageSmoothingEnabled=true;ctx.drawImage(v.doff,0,0,W,H);
  ctx.font="bold 14px sans-serif";ctx.lineWidth=2;
  const tag=(b,t,c)=>{ctx.strokeStyle=c;ctx.strokeRect(b.x1,b.y1,b.x2-b.x1,b.y2-b.y1);
    const tw=ctx.measureText(t).width;ctx.fillStyle="#000b";ctx.fillRect(b.x1,b.y1,tw+8,19);ctx.fillStyle=c;ctx.fillText(t,b.x1+4,b.y1+15);};
  const ms=+$("ms").value;
  m.persons.forEach((p,i)=>{if(p.box&&(p.score===null||p.score>=ms)) tag(p.box,`person${dist(p.depth_m)}`,"#fff");});
  if($("ob").checked&&m.objects) for(const o of m.objects){
    if(o.label==="person"&&!$("obp").checked) continue; tag(o.box,`${o.label}${dist(o.depth_m)}`,"#ddd");}
  v.dlast={dep,W,H};
}
$("ck").onchange=()=>$("clock").style.display=$("ck").checked?"block":"none";

// device clock offset (device - pc), NTP style: keep the sample with the smallest round trip
let OFF=0;
async function syncClock(){
  let best=null;
  for(let i=0;i<8;i++){
    const t0=Date.now(); const d=await (await fetch("/time",{cache:"no-store"})).json(); const t1=Date.now();
    const rtt=t1-t0, off=d.t*1000-(t0+t1)/2; if(!best||rtt<best[0]) best=[rtt,off];
  }
  OFF=best[1]; $("off").textContent=`clock offset ${OFF.toFixed(0)} ms (rtt ${best[0]} ms)`;
}
syncClock(); setInterval(syncClock,10000);
const devNow=()=>Date.now()+OFF;   // ms in device clock

function draw(ctx,bmp,m){
  const W=m.size?m.size[0]:(bmp?bmp.width:640), H=m.size?m.size[1]:(bmp?bmp.height:480);
  if(ctx.canvas.width!==W||ctx.canvas.height!==H){ctx.canvas.width=W;ctx.canvas.height=H;}
  if(bmp) ctx.drawImage(bmp,0,0,W,H); else {ctx.fillStyle="#181818";ctx.fillRect(0,0,W,H);}
  const ms=+$("ms").value, kc=+$("kc").value;
  ctx.lineWidth=3;
  m.persons.forEach((p,i)=>{
    if(p.score!==null && p.score<ms) return;
    const c=COL[(p.id??i)%COL.length]; ctx.strokeStyle=c; ctx.fillStyle=c;
    if($("bx").checked && p.box){const b=p.box;ctx.lineWidth=2;ctx.strokeRect(b.x1,b.y1,b.x2-b.x1,b.y2-b.y1);
      ctx.font="14px sans-serif";ctx.fillText((p.score??0).toFixed(2)+dist(p.depth_m),b.x1+3,b.y1+15);ctx.lineWidth=3;}
    const k=KP.map(n=>p.keypoints[n]); const ok=q=>q&&(q.conf===undefined||q.conf>=kc);
    for(const [a,b] of SK){if(ok(k[a])&&ok(k[b])){ctx.beginPath();ctx.moveTo(k[a].x,k[a].y);ctx.lineTo(k[b].x,k[b].y);ctx.stroke();}}
    for(const q of k) if(ok(q)){ctx.beginPath();ctx.arc(q.x,q.y,4,0,7);ctx.fill();}
    if($("hd").checked && p.hands) for(const h of Object.values(p.hands)) drawHand(ctx,h);
    if($("sm").checked && p.face){const f=p.face.box, s=p.face.smile;
      const col=`hsl(${Math.round(50+70*s)},100%,${Math.round(45+15*s)}%)`;
      ctx.strokeStyle=col;ctx.lineWidth=2;ctx.strokeRect(f.x1,f.y1,f.x2-f.x1,f.y2-f.y1);
      ctx.font="bold 15px sans-serif";const t=`smile ${(s*100).toFixed(0)}%`;
      const w=ctx.measureText(t).width;ctx.fillStyle="#000a";ctx.fillRect(f.x1,f.y1-19,w+8,18);
      ctx.fillStyle=col;ctx.fillText(t,f.x1+4,f.y1-5);}
  });
  drawObjects(ctx,m);
}

const avg=(a,v,k=0.1)=>a===null?v:a+(v-a)*k;
const views=[];

async function openStream(v){
  // binary framing: [u32 meta_len][u32 jpeg_len][u32 depth_len][meta json][jpeg][depth png]
  for(;;){
    try{
      v.ctrl=new AbortController();
      const r=await fetch(`/bin/${v.id}?video=${$("vd").checked?1:0}&depth=${$("dp").checked?1:0}`,{cache:"no-store",signal:v.ctrl.signal});
      const rd=r.body.getReader();
      let buf=new Uint8Array(0);
      for(;;){
        const {value,done}=await rd.read(); if(done) break;
        const nb=new Uint8Array(buf.length+value.length); nb.set(buf); nb.set(value,buf.length); buf=nb;
        let last=null;
        while(buf.length>=12){
          const dv=new DataView(buf.buffer,buf.byteOffset,12);
          const ml=dv.getUint32(0), jl=dv.getUint32(4), dl=dv.getUint32(8), n=12+ml+jl+dl;
          if(buf.length<n) break;
          last={meta:buf.subarray(12,12+ml), jpg:buf.subarray(12+ml,12+ml+jl), dpng:buf.slice(12+ml+jl,n), recv:devNow()};
          buf=buf.slice(n);
        }
        if(last) v.pending=last;      // only the newest frame matters
        decode(v);
      }
    }catch(e){}
    await new Promise(r=>setTimeout(r,v.ctrl&&v.ctrl.signal.aborted?50:1000));
  }
}

function decode(v){
  if(v.decoding||!v.pending) return;
  const f=v.pending; v.pending=null; v.decoding=true;
  const bmpP=f.jpg.length?createImageBitmap(new Blob([f.jpg],{type:"image/jpeg"})):Promise.resolve(null);
  const depP=f.dpng.length?createImageBitmap(new Blob([f.dpng],{type:"image/png"}),{colorSpaceConversion:"none",premultiplyAlpha:"none"}).then(b=>{
    const oc=new OffscreenCanvas(b.width,b.height), c=oc.getContext("2d",{willReadFrequently:true});
    c.drawImage(b,0,0); const rgba=c.getImageData(0,0,b.width,b.height).data, g=new Uint8Array(b.width*b.height);
    for(let i=0;i<g.length;i++) g[i]=rgba[i*4];
    const out={w:b.width,h:b.height,g}; b.close(); return out;}):Promise.resolve(null);
  Promise.all([bmpP,depP]).then(([bmp,dep])=>{
    const d=JSON.parse(new TextDecoder().decode(f.meta));
    if(v.ready&&v.ready.bmp) v.ready.bmp.close();
    v.ready={bmp,dep,d,recv:f.recv,dec:devNow()};
  }).catch(()=>{}).finally(()=>{v.decoding=false; decode(v);});
}

function frame(){
  for(const v of views){
    if(!v.ready) continue;
    const {bmp,dep,d,recv,dec}=v.ready; v.ready=null;
    draw(v.ctx,bmp,d.meta); if(bmp) bmp.close();
    if(dep&&$("dp").checked){v.dmax=d.depth_max||8;drawDepth(v,dep,d.meta);
      const dm=d.meta.depth; v.dlbl.textContent=`#${v.id} depth (FastDepth)`+(dm?`  centre ${dm.center_m.toFixed(2)} m  range ${dm.min_m.toFixed(1)}-${dm.max_m.toFixed(1)} m`:"")+(v.hover||"");
      v.legend.lastChild.textContent=`${v.dmax} m`;}
    const shown=devNow(), t=d.t, src=t.src*1000;
    v.L.dev=avg(v.L.dev,t.sent*1000-src); v.L.net=avg(v.L.net,recv-t.sent*1000);
    v.L.dec=avg(v.L.dec,dec-recv); v.L.paint=avg(v.L.paint,shown-dec); v.L.tot=avg(v.L.tot,shown-src);
    v.n++; const now=performance.now(); if(now-v.t0>1000){v.fps=v.n*1000/(now-v.t0);v.n=0;v.t0=now;}
    const L=v.L,f=x=>x.toFixed(0).padStart(3);
    const nh=d.meta.persons.reduce((a,p)=>a+(p.hands?Object.keys(p.hands).length:0),0);
    const no=(d.meta.objects||[]).filter(o=>o.label!=="person"||$("obp").checked).length;
    v.lbl.textContent=`#${v.id} ${v.src}  ${v.fps.toFixed(1)} fps  ${d.meta.persons.length} persons  ${nh} hands  ${no} objects\n`+
      `latency ${f(L.tot)} ms = device ${f(L.dev)} + net ${f(L.net)} + decode ${f(L.dec)} + paint ${f(L.paint)}`;
  }
  if($("ck").checked) $("clock").textContent=(Date.now()%100000).toString().padStart(5,"0");
  requestAnimationFrame(frame);
}

fetch("/info").then(r=>r.json()).then(info=>{
  info.streams.forEach(s=>{
    const cell=document.createElement("div");cell.className="cell";
    const cv=document.createElement("canvas");cv.width=640;cv.height=480;
    const lbl=document.createElement("div");lbl.className="lbl";lbl.textContent=`#${s.id} ${s.source}`;
    cell.append(cv,lbl);$("grid").append(cell);
    const dcell=document.createElement("div");dcell.className="cell depth";
    const dcv=document.createElement("canvas");dcv.width=640;dcv.height=480;
    const dlbl=document.createElement("div");dlbl.className="lbl";dlbl.textContent=`#${s.id} depth`;
    const legend=document.createElement("div");legend.className="legend";
    legend.innerHTML=`<span style="left:0">near 0</span><span style="right:0">8 m</span>`;
    dcell.append(dcv,dlbl,legend);$("grid").append(dcell);
    if(!$("dp").checked) dcell.style.display="none";
    const v={id:s.id,src:s.source,ctx:cv.getContext("2d"),lbl,pending:null,ready:null,decoding:false,
             dctx:dcv.getContext("2d"),dlbl,dcell,legend,dlast:null,dmax:8,hover:"",
             n:0,t0:performance.now(),fps:0,L:{dev:null,net:null,dec:null,paint:null,tot:null}};
    dcv.addEventListener("mousemove",ev=>{
      if(!v.dlast) return; const {dep,W,H}=v.dlast, rc=dcv.getBoundingClientRect();
      const sc=Math.min(rc.width/W,rc.height/H), ox=(rc.width-W*sc)/2, oy=(rc.height-H*sc)/2;
      const x=(ev.clientX-rc.left-ox)/sc, y=(ev.clientY-rc.top-oy)/sc;
      if(x<0||y<0||x>=W||y>=H){v.hover="";return;}
      const gx=Math.floor(x*dep.w/W), gy=Math.floor(y*dep.h/H);
      v.hover=`\ncursor ${(dep.g[gy*dep.w+gx]*v.dmax/255).toFixed(2)} m`;});
    dcv.addEventListener("mouseleave",()=>v.hover="");
    views.push(v); openStream(v);
  });
  requestAnimationFrame(frame);
});
</script></body></html>
"""


def make_handler(slots, meta_hub, sources):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):  # keep stdout clean for JSON
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def _start_stream(self, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "close")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.close_connection = True

        def _slot(self, part):
            try:
                return slots[int(part)]
            except (ValueError, IndexError):
                return None

        def do_GET(self):
            path, _, query = self.path.partition("?")
            path = path.rstrip("/") or "/"
            want_video = "video=0" not in query
            want_depth = "depth=0" not in query
            try:
                if path == "/":
                    self._send(200, "text/html; charset=utf-8", VIEWER_HTML.encode())
                elif path == "/time":
                    self._send(200, "application/json", json.dumps({"t": time.time()}).encode())
                elif path == "/info":
                    info = {"streams": [{"id": i, "source": s} for i, s in enumerate(sources)]}
                    self._send(200, "application/json", json.dumps(info).encode())
                elif path.startswith("/stream/"):
                    slot = self._slot(path[len("/stream/"):])
                    if slot is None:
                        return self._send(404, "text/plain", b"no such stream")
                    self._start_stream("text/event-stream")
                    for jpg, meta, timing, _dpng in slot.frames():
                        timing = dict(timing, sent=time.time())
                        payload = '{"meta":%s,"t":%s,"jpeg":"%s"}' % (
                            meta, json.dumps(timing), base64.b64encode(jpg).decode())
                        self.wfile.write(b"data: " + payload.encode() + b"\n\n")
                        self.wfile.flush()
                elif path.startswith("/bin/"):
                    slot = self._slot(path[len("/bin/"):])
                    if slot is None:
                        return self._send(404, "text/plain", b"no such stream")
                    self._start_stream("application/octet-stream")
                    for jpg, meta, timing, dpng in slot.frames(video=want_video):
                        if not want_video:
                            jpg = b""
                        if not want_depth:
                            dpng = b""
                        m = ('{"meta":%s,"t":%s,"depth_max":%s}' % (
                            meta, json.dumps(dict(timing, sent=time.time())), slot.depth_max)).encode()
                        self.wfile.write(struct.pack(">III", len(m), len(jpg), len(dpng)) + m + jpg + dpng)
                        self.wfile.flush()
                elif path.startswith("/video/"):
                    slot = self._slot(path[len("/video/"):].replace(".mjpg", ""))
                    if slot is None:
                        return self._send(404, "text/plain", b"no such stream")
                    self._start_stream("multipart/x-mixed-replace; boundary=frame")
                    for jpg, _meta, _t, _d in slot.frames():
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                elif path == "/meta":
                    self._start_stream("text/event-stream")
                    for m in meta_hub.events():
                        self.wfile.write(b": ka\n\n" if m is None else b"data: " + m.encode() + b"\n\n")
                        self.wfile.flush()
                else:
                    self._send(404, "text/plain", b"not found")
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


# ----------------------------------------------------------------------------- main

def isolate_stdout():
    """Return a writer for the real stdout and route fd 1 to stderr, so log lines that the SDK,
    GStreamer or the RKNN runtime print (from Python or C) never mix with the JSON stream."""
    json_fd = os.dup(1)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    return os.fdopen(json_fd, "w", buffering=1)


def main():
    args = parse_args()
    json_out = isolate_stdout()
    meta_hub = MetaHub()
    print_lock = threading.Lock()

    def emit(meta_json, d):
        if not args.quiet:
            with print_lock:
                json_out.write((meta_json if not args.pretty else json.dumps(d, indent=2)) + "\n")
        meta_hub.push(meta_json)

    model_dir = os.path.dirname(os.path.abspath(args.hand_model))

    def make_models(i):
        """(HandTracker|None, SmileDetector|None, NpuHelper|None) for camera i."""
        names = [n for n, on in (("hand", args.hands), ("smile", args.smile)) if on]
        if not names:
            return None, None, None
        npu = None
        if args.npu:
            try:
                from npu_helper import NpuHelper
                npu = NpuHelper(model_dir, core=i, models=names)
                print(f"# stream {i}: {'+'.join(names)} on RK3588 NPU core {i % 3}", file=sys.stderr, flush=True)
            except Exception as e:
                print(f"# stream {i}: NPU unavailable ({e}), {'+'.join(names)} on CPU", file=sys.stderr, flush=True)
        hands = smile = None
        if args.hands:
            from hand_landmarks import HandLandmarker, HandTracker
            hands = HandTracker(HandLandmarker(args.hand_model, threads=args.hand_threads,
                                               min_score=args.hand_min_score, npu=npu))
        if args.smile:
            from face_smile import SmileDetector
            smile = SmileDetector(os.path.join(model_dir, "fer_clean.onnx"), npu=npu)
        return hands, smile, npu

    slots = [StreamSlot(i, args.jpeg_quality, emit, *make_models(i), video_scale=args.video_scale,
                        depth_max=args.depth_max)
             for i in range(len(args.sources))]

    server = None
    if args.port:
        server = ThreadingHTTPServer((args.host, args.port), make_handler(slots, meta_hub, args.sources))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True, name="http").start()
        print(f"# viewer: http://<device-ip>:{args.port}/", file=sys.stderr, flush=True)

    if args.drop_late:
        # The SDK ends its pipeline with appsink(max-buffers=1, drop=False): whenever Python is slow to
        # pull a result the whole pipeline stalls and frames age in the camera buffers (we measured
        # 400-500 ms). With drop=True the pipeline never stalls; a result Python can't take in time is
        # replaced by a newer one.
        from axelera.app import gst_builder
        _orig_appsink = gst_builder.Builder.appsink

        def _appsink(self, props={}, **kwargs):
            return _orig_appsink(self, dict(props, drop=True), **kwargs)
        gst_builder.Builder.appsink = _appsink

    stream = create_inference_stream(
        network=args.network,
        sources=args.sources,
        aipu_cores=args.aipu_cores,
        low_latency=args.low_latency,
        **({"specified_frame_rate": args.frame_rate} if args.frame_rate else {}),
    )

    if args.stats:
        def stats_loop():
            while True:
                time.sleep(args.stats)
                parts = []
                for sl in slots:
                    n, hs, sk, lat = sl.stat_n, sl.stat_hands_s, sl.skipped, sl.lat
                    sl.stat_n, sl.stat_hands_s, sl.skipped, sl.lat = 0, 0.0, 0, np.zeros(5)
                    msg = (f"cam{sl.sid}: {n / args.stats:.1f} fps, skipped {sk}, "
                           f"convert+models {1000 * hs / max(n, 1):.1f} ms")
                    if sl.npu is not None:
                        for name, st in sl.npu.stats.items():
                            msg += f", {st[0]} {name} @ {1000 * st[1] / max(st[0], 1):.1f} ms"
                            st[0], st[1] = 0, 0.0
                    elif sl.hands is not None:
                        lm = sl.hands.lmk
                        msg += f", {lm.n_calls} hand calls @ {1000 * lm.t_calls / max(lm.n_calls, 1):.1f} ms (cpu)"
                        lm.n_calls, lm.t_calls = 0, 0.0
                    L = 1000 * lat / max(n, 1)
                    msg += (f"\n#   cam{sl.sid} latency ms: total {L[4]:.0f} = pipeline {L[0]:.0f} + sdk-queue "
                            f"{L[1]:.0f} + worker-wait {L[2]:.0f} + worker {L[3]:.0f}")
                    parts.append(msg)
                q = getattr(stream, "_queue", None)
                print("# " + " | ".join(parts) + (f"\n#   sdk queue depth {q.qsize()}" if q else ""),
                      file=sys.stderr, flush=True)
        threading.Thread(target=stats_loop, daemon=True, name="stats").start()

    def stop(*_):
        stream.stop()
    signal.signal(signal.SIGTERM, stop)

    person_ids = {}   # stream id -> PersonIds
    try:
        for frame_result in stream:
            t_loop = time.time()
            sid = frame_result.stream_id
            d = frame_to_dict(frame_result, args.sources, args.min_score, args.det_min_score, args.det_persons)
            if args.track_hold > 0:
                if sid not in person_ids:
                    person_ids[sid] = PersonIds(hold_s=args.track_hold)
                person_ids[sid].assign(d["persons"], t_loop)
            if 0 <= sid < len(slots):
                timing = {"src": frame_result.src_timestamp, "sink": frame_result.sink_timestamp,
                          "loop": t_loop}
                try:
                    slots[sid].push(frame_result.image, d, timing, depth_map(frame_result))
                except Exception as e:  # never kill inference because of streaming
                    print(f"# stream {sid} frame error: {e}", file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for s in slots:   # join workers first: native ORT threads must not outlive Python
            s.stop()
            if s.npu is not None:
                s.npu.close()
        stream.stop()
        if server:
            server.shutdown()


if __name__ == "__main__":
    main()

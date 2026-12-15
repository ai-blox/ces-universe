"""Turn /meta frames from pose_json_stream.py into named, debounced conditions + continuous values.

Conditions (True/False, debounced over frames):
    person          at least one person (score >= min_person_score)
    left_hand_up    main person's left wrist lifted (hand height >= hand_up_at)
    right_hand_up   same for the right wrist
    hand_up         left_hand_up or right_hand_up
    both_hands_wave pulse (one frame): both hands were raised (>= gesture_up_at) and lowered again
                    (<= gesture_down_at) within gesture_min_s..gesture_max_s; ctx["gesture"]["duration_s"]
                    is how long it took (from leaving the low position to being back)
    middle_finger   a hand of the main person (facing the camera) with the middle finger extended
                    (>= middle_finger_ext) and index, ring, pinky curled (<= middle_finger_curl);
                    per-finger extension from ../hand_open.py (0 = curled, 1 = straight), thumb ignored
    smile           main person's smile >= smile_at
    object:<label>  an object of that label (score >= min_object_score), for labels in watch_objects

Values (ctx, for the effects): n_persons, person_x (0..1 across the image), person_angle (deg, see
camera_angle_range), person_depth_m, smile (0..1), and per hand
hands = {"left": {"x", "angle", "height"} | None, "right": ...} (smoothed; None when not visible).
Hand height: 0 = wrist at hip level, 1 = wrist hand_full_up_torso torso lengths above the shoulders
(arm stretched up), measured in torso lengths so it does not depend on the distance to the camera.
left / right are the person's own sides (COCO keypoints), not the image sides.
The "main person" is the one with the largest box.

Direction tuning (direction.json next to this file, written by ../control, re-read while running):
    {"zero_deg": 0.0, "mirror": false}
mirror swaps the image left/right inside camera_angle_range (the arm sweeps the other way round),
then zero_deg is added to every angle (person and hands). No file = no change.
"""

import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # ../hand_open.py
from hand_open import facing, openness  # noqa: E402

SIDES = ("left", "right")
DIRECTION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "direction.json")
DIRECTION_DEFAULT = {"zero_deg": 0.0, "mirror": False}


def load_direction(path=None):
    """{"zero_deg", "mirror"} from direction.json; defaults for a missing / bad file or key."""
    try:
        with open(path or DIRECTION_FILE) as f:
            d = json.load(f)
        return {"zero_deg": float(d.get("zero_deg", 0.0)) % 360.0, "mirror": bool(d.get("mirror", False))}
    except (OSError, ValueError, TypeError, AttributeError):
        return dict(DIRECTION_DEFAULT)


class Debounced:
    """Boolean with hysteresis: turns on after on_frames consecutive True, off after off_frames False."""

    def __init__(self, on_frames, off_frames):
        self.on_frames, self.off_frames = on_frames, off_frames
        self.state, self.count = False, 0

    def update(self, raw):
        """Returns 'start', 'end' or None."""
        if raw == self.state:
            self.count = 0
            return None
        self.count += 1
        if self.count >= (self.on_frames if raw else self.off_frames):
            self.state, self.count = raw, 0
            return "start" if raw else "end"
        return None


class Detector:
    def __init__(self, cfg):
        c = cfg["detection"]
        self.c = c
        self.camera = c.get("camera", 0)
        on, off = c.get("on_frames", 3), c.get("off_frames", 8)
        names = ["person", "hand_up", "left_hand_up", "right_hand_up", "middle_finger", "smile"]
        names += [f"object:{lbl}" for lbl in c.get("watch_objects", [])]
        self.conds = {n: Debounced(on, off) for n in names}
        self.conds["person"] = Debounced(on, c.get("person_off_frames", 30))   # people blink out briefly
        self.conds["both_hands_wave"] = Debounced(1, 1)                         # pulse: on for one frame
        self.g_state, self.g_low_t, self.g_start = "down", None, None
        self.disabled = set()      # conditions forced off (from the debug UI)
        self.raw = {}              # last raw (not debounced) value of each condition
        self.debug = {}            # what the last frame was reduced to: main person, wrists, ...
        self.direction, self._dir_mtime, self._dir_checked = load_direction(), None, 0.0
        self.ctx = {"n_persons": 0, "person_x": None, "person_angle": None, "person_depth_m": None,
                    "smile": 0.0, "hands": {"left": None, "right": None},
                    "gesture": {"state": "down", "duration_s": None, "count": 0},
                    "fingers": {"left": None, "right": None}, "middle_finger_side": None}

    @property
    def active(self):
        return {n for n, d in self.conds.items() if d.state}

    def _reload_direction(self):
        """Pick up a changed direction.json (checked at most once a second)."""
        now = time.time()
        if now - self._dir_checked < 1.0:
            return
        self._dir_checked = now
        try:
            mt = os.stat(DIRECTION_FILE).st_mtime
        except OSError:
            mt = None
        if mt != self._dir_mtime:
            self._dir_mtime, self.direction = mt, load_direction()

    def _angle(self, x):
        a0, a1 = self.c.get("camera_angle_range", [180.0, 0.0])
        if self.direction["mirror"]:
            x = 1.0 - x
        return (a0 + x * (a1 - a0) + self.direction["zero_deg"]) % 360.0

    def _body_scale(self, kp, box):
        """(hip_y, torso length) in pixels, with fallbacks on the box when keypoints are missing."""
        sh = [q for q in (_kp(kp, "left_shoulder"), _kp(kp, "right_shoulder")) if q]
        hp = [q for q in (_kp(kp, "left_hip"), _kp(kp, "right_hip")) if q]
        bh = (box["y2"] - box["y1"]) if box else 400.0
        sh_y = sum(q["y"] for q in sh) / len(sh) if sh else (box["y1"] + 0.2 * bh if box else None)
        hip_y = sum(q["y"] for q in hp) / len(hp) if hp else (box["y1"] + 0.55 * bh if box else None)
        if sh_y is None or hip_y is None or hip_y - sh_y <= 1:
            return None, None
        return hip_y, hip_y - sh_y

    def _track_hands(self, kp, box, w):
        """Update ctx["hands"][side] from the wrists. Returns {side: raw height or None}."""
        hip_y, torso = self._body_scale(kp, box)
        k = self.c.get("hand_smooth", 0.5)
        span = 1.0 + self.c.get("hand_full_up_torso", 1.3)        # hip -> shoulder -> full up
        heights = {}
        for side in SIDES:
            wr = _kp(kp, f"{side}_wrist")
            if wr is None or torso is None:
                self.ctx["hands"][side] = None
                heights[side] = None
                continue
            height = min(max((hip_y - wr["y"]) / (span * torso), 0.0), 1.0)
            x = min(max(wr["x"] / w, 0.0), 1.0)
            prev = self.ctx["hands"][side]
            if prev is not None:
                x = k * prev["x"] + (1 - k) * x
                height_s = k * prev["height"] + (1 - k) * height
            else:
                height_s = height
            self.ctx["hands"][side] = {"x": x, "angle": self._angle(x), "height": height_s}
            self.debug["wrists"][side] = {"x": wr["x"], "y": wr["y"]}
            heights[side] = height
        return heights

    def _fingers(self, hands):
        """Per-finger extension of each hand landmark set facing the camera; True if one of them
        shows the middle finger alone."""
        c, ctx = self.c, self.ctx
        ext, curl = c.get("middle_finger_ext", 0.7), c.get("middle_finger_curl", 0.35)
        ctx["fingers"], ctx["middle_finger_side"] = {"left": None, "right": None}, None
        for side, hand in (hands or {}).items():
            kp = hand.get("keypoints")
            if not kp or hand.get("score", 1.0) < c.get("min_hand_score", 0.5):
                continue
            ok, *_ = facing(kp, 0.45, 1.4, 15)
            if not ok:
                continue
            _, per = openness(kp)
            ctx["fingers"][side] = {f: round(per[f], 2) for f in ("index", "middle", "ring", "pinky")}
            if per["middle"] >= ext and max(per["index"], per["ring"], per["pinky"]) <= curl:
                ctx["middle_finger_side"] = side
        return ctx["middle_finger_side"] is not None

    def _gesture(self, heights, ts):
        """Both hands up then down again -> True on the frame it completes (and ctx["gesture"])."""
        c, g = self.c, self.ctx["gesture"]
        lh, rh = heights.get("left"), heights.get("right")
        if lh is None or rh is None:
            return False
        hi, lo = c.get("gesture_up_at", 0.6), c.get("gesture_down_at", 0.3)
        done = False
        if self.g_state == "down":
            if lh <= lo and rh <= lo:
                self.g_low_t = ts                                  # last moment both were down
            elif lh >= hi and rh >= hi and self.g_low_t is not None:
                self.g_state, self.g_start = "up", self.g_low_t
        elif lh <= lo and rh <= lo:                                # up -> both back down: complete
            dur = ts - self.g_start
            if c.get("gesture_min_s", 0.2) <= dur <= c.get("gesture_max_s", 4.0):
                g["duration_s"], g["count"], done = round(dur, 2), g["count"] + 1, True
            self.g_state, self.g_low_t = "down", ts
        g["state"] = self.g_state
        return done

    def update(self, d):
        """Feed one /meta frame. Returns a list of (condition, 'start'|'end') transitions."""
        if d.get("stream_id", 0) != self.camera:
            return []
        self._reload_direction()
        self.debug = {"main": None, "wrists": {}}
        c, ctx = self.c, self.ctx
        persons = [p for p in d.get("persons", []) if (p.get("score") or 0) >= c.get("min_person_score", 0.5)]
        w, h = d.get("size") or (640, 480)
        raw = {n: False for n in self.conds}
        ctx["n_persons"] = len(persons)
        main = max(persons, key=lambda p: _area(p.get("box")), default=None)
        if main is not None:
            self.debug["main"] = main.get("id")
            raw["person"] = True
            b = main.get("box")
            if b:
                ctx["person_x"] = min(max((b["x1"] + b["x2"]) / 2 / w, 0.0), 1.0)
                ctx["person_angle"] = self._angle(ctx["person_x"])
            ctx["person_depth_m"] = main.get("depth_m")
            heights = self._track_hands(main.get("keypoints", {}), b, w)
            up_at = c.get("hand_up_at", 0.35)
            for side in SIDES:
                raw[f"{side}_hand_up"] = heights[side] is not None and heights[side] >= up_at
            raw["hand_up"] = raw["left_hand_up"] or raw["right_hand_up"]
            raw["both_hands_wave"] = self._gesture(heights, d.get("ts") or time.time())
            raw["middle_finger"] = self._fingers(main.get("hands"))
            face = main.get("face")
            if face:
                ctx["smile"] = face.get("smile", 0.0)
                raw["smile"] = ctx["smile"] >= c.get("smile_at", 0.6)
        else:
            self.g_state, self.g_low_t = "down", None
            ctx["gesture"]["state"] = "down"
            ctx.update(person_x=None, person_angle=None, person_depth_m=None, smile=0.0,
                       hands={"left": None, "right": None}, fingers={"left": None, "right": None},
                       middle_finger_side=None)
        for o in d.get("objects", []):
            key = f"object:{o['label']}"
            if key in raw and o.get("score", 0) >= c.get("min_object_score", 0.5):
                raw[key] = True
        for n in self.disabled:
            if n in raw:
                raw[n] = False
        self.raw = raw
        out = []
        for n, deb in self.conds.items():
            edge = deb.update(raw[n])
            if edge:
                out.append((n, edge))
        return out


def _kp(kp, name, min_conf=0.3):
    p = kp.get(name)
    return p if p and p.get("conf", 1.0) >= min_conf else None


def _area(b):
    return (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]) if b else 0.0

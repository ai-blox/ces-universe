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
    hand_play       hand_up, or a hand above hand_play_min_height moving faster than hand_play_speed
                    torso lengths/s; stays on hand_play_off_frames frames (the hand play effect)
    hand_circle     an arm makes circles (le manege, see _circle); stays on circle_off_frames frames
                    (covers the turn-around when the direction changes); also turns hand_play on
    human_wave      the main person did a human wave (arms out, a ripple from one hand through the
                    elbows to the other hand, see _human_wave); on at the wave, held hw_hold_frames
                    frames; also turns hand_play on. ctx["human_wave"] = {"n" (count), "from", "to"
                    (the person's side it started / ended on), "dur" (s, hand to hand), "t",
                    "turn" (+1 / -1: the way it moved, in installation angle, like the hand angles)}
    finger_gun      the main person holds a finger gun (index out >= gun_index, middle / ring / pinky
                    curled <= gun_curl) on a hand: seen on >= gun_frames frames within gun_hold_s.
                    Stays on gun_off_frames frames after the last one (between shots the gun points at
                    the camera and the fingers are often lost).
    object:<label>  an object of that label (score >= min_object_score), for labels in watch_objects

Finger gun shots (ctx["gun"][side]): a shot is the recoil flick, the wrist jumping UP faster than
shot_vy torso lengths per second while that hand is armed (gun seen within gun_hold_s); the next shot
needs the hand to come back down first (>= shot_reset_vy down) or shot_rearm_s. "shots" counts them,
"aim" = where the hand points now, "shot_aim" = where it pointed shot_aim_lag_s before the flick.
Aim: direction from the wrist's left/right offset from the body centre (gun_aim_gain image widths per
torso length, then camera_angle_range / direction.json like the person angle), height as for hands.

Values (ctx, for the effects): n_persons, person_x (0..1 across the image), person_angle (deg, see
camera_angle_range), person_depth_m, smile (0..1), and per hand
hands = {"left": {"x", "angle", "height"} | None, "right": ...} (smoothed; None when not visible).
Hand height: 0 = wrist at hip level, 1 = wrist hand_full_up_torso torso lengths above the shoulders
(arm stretched up), measured in torso lengths so it does not depend on the distance to the camera.
left / right are the person's own sides (COCO keypoints), not the image sides.
A person farther than max_person_distance_m (their depth_m, from the depth network) is ignored
everywhere, as if not there (a person without a depth is kept). Unset / null = no limit.
The "main person" sticks: the first one is the largest box, then each frame the main person is
the box that overlaps the previous one (IoU >= main_min_iou, or its centre within main_max_jump
box widths), whatever the stream's person ids or order. If the main person is not found (pose
dropout, occlusion) the last values are held for main_hold_s instead of jumping to someone else;
after that the largest box becomes the main person. Someone else takes over only when their box
stays main_switch_ratio times bigger for main_switch_s (stepping in front of the player).

Direction tuning (direction.json next to this file, written by ../control, re-read while running):
    {"zero_deg": 0.0, "mirror": false, "gain_left": 1.0, "gain_right": 1.0}
gain_left / gain_right first stretch (> 1) or shrink (< 1) the angles on that half of the camera
image (left / right as in the video), from the image centre: a person / hand at 0.3 of the width
with gain_left 1.2 counts as at 0.5 - 0.2 x 1.2 = 0.26 (lens distortion, a camera not centred, the
AI's boxes drifting at the edges). Then mirror swaps the image left/right inside
camera_angle_range (the arm sweeps the other way round), then zero_deg is added to every angle
(person and hands). No file = no change.
"""

import collections
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # ../hand_open.py
from hand_open import facing, openness  # noqa: E402

SIDES = ("left", "right")
DIRECTION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "direction.json")
DIRECTION_DEFAULT = {"zero_deg": 0.0, "mirror": False, "gain_left": 1.0, "gain_right": 1.0}
GAIN_RANGE = (0.2, 5.0)


def _gain(v):
    """A correction factor, clamped; a bad one = 1.0 (keeps zero / mirror of the same file)."""
    try:
        g = float(v)
    except (TypeError, ValueError):
        return 1.0
    return min(max(g, GAIN_RANGE[0]), GAIN_RANGE[1]) if math.isfinite(g) else 1.0


def load_direction(path=None):
    """{"zero_deg", "mirror", "gain_left", "gain_right"} from direction.json; defaults for a
    missing / bad file or key."""
    try:
        with open(path or DIRECTION_FILE) as f:
            d = json.load(f)
        return {"zero_deg": float(d.get("zero_deg", 0.0)) % 360.0, "mirror": bool(d.get("mirror", False)),
                "gain_left": _gain(d.get("gain_left", 1.0)), "gain_right": _gain(d.get("gain_right", 1.0))}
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
        self.conds["finger_gun"] = Debounced(on, c.get("gun_off_frames", 45))
        self.guns = {s: self._new_gun() for s in SIDES}      # per hand: gun frames, wrist history, shots
        self._wrist_prev = {}                                 # side -> (ts, x, y): hand speed
        self._circ = {}                                       # side -> [(ts, unwrapped angle, r)]: arm circles
        self._circ_t = {}                                     # side -> last time it was circling (no gun then)
        self.conds["hand_play"] = Debounced(on, c.get("hand_play_off_frames", 25))
        self.conds["hand_circle"] = Debounced(on, c.get("circle_off_frames", 20))
        self._hw = {"hist": {}, "checked": {}, "peaks": [], "last_t": -1e18, "n": 0, "x": {}}   # human wave
        self.conds["human_wave"] = Debounced(1, c.get("hw_hold_frames", 60))   # on at a wave, held ~2-3 s
        self.g_state, self.g_low_t, self.g_start = "down", None, None
        self._main = {"box": None, "seen": -1e18, "bigger_t": None, "switches": 0}   # sticky main person
        self.disabled = set()     # conditions forced off (from the debug UI)
        self.raw = {}              # last raw (not debounced) value of each condition
        self.debug = {}            # what the last frame was reduced to: main person, wrists, ...
        self.direction, self._dir_mtime, self._dir_checked = load_direction(), None, 0.0
        self.ctx = {"n_persons": 0, "person_x": None, "person_angle": None, "person_depth_m": None,
                    "smile": 0.0, "hands": {"left": None, "right": None},
                    "gesture": {"state": "down", "duration_s": None, "count": 0},
                    "fingers": {"left": None, "right": None}, "middle_finger_side": None, "hands_apart": None, "wing_bank": None,
                    "human_wave": {"n": 0},
                    "gun": {s: self._gun_ctx(self.guns[s]) for s in SIDES}}

    @staticmethod
    def _new_gun():
        return {"gun_t": collections.deque(maxlen=30), "hist": collections.deque(maxlen=30),
                "prev": None, "ready": True, "last_shot": 0.0, "shots": 0, "shot_aim": None, "aim": None}

    @staticmethod
    def _gun_ctx(g):
        return {"armed": False, "shots": g["shots"], "aim": g["aim"], "shot_aim": g["shot_aim"]}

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
        dr = self.direction
        off = x - 0.5                                  # left / right correction (image halves)
        x = 0.5 + off * (dr.get("gain_left", 1.0) if off < 0 else dr.get("gain_right", 1.0))
        if dr["mirror"]:
            x = 1.0 - x
        return (a0 + x * (a1 - a0) + dr["zero_deg"]) % 360.0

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

    def _circle(self, side, wr, shp, torso, ts):
        """Arm circles (le manege): the wrist's angle around its shoulder, unwrapped. Circling =
        it swept >= circle_min_deg within circle_window_s with the arm out (median wrist-shoulder
        distance >= circle_min_r torso lengths). Returns the turn rate in deg/s, signed in the
        installation's direction (+ = the way the hand moves over the top of the circle, mapped
        like the hand angles: mirror / camera_angle_range), 0 when not circling."""
        c = self.c
        hist = self._circ.setdefault(side, [])
        if shp is None:
            hist.clear()
            return 0.0
        dx, dy = (wr["x"] - shp["x"]) / torso, (shp["y"] - wr["y"]) / torso
        a = math.degrees(math.atan2(dy, dx))
        if hist and ts - hist[-1][0] < 0.4:
            a = hist[-1][1] + (a - hist[-1][1] + 180.0) % 360.0 - 180.0
        else:
            hist.clear()
        hist.append((ts, a, math.hypot(dx, dy)))
        win = c.get("circle_window_s", 1.5)
        while hist and ts - hist[0][0] > win:
            hist.pop(0)
        if len(hist) < 5:
            return 0.0
        sweep = hist[-1][1] - hist[0][1]
        r = sorted(h[2] for h in hist)[len(hist) // 2]
        if abs(sweep) < c.get("circle_min_deg", 300.0) or r < c.get("circle_min_r", 0.4):
            return 0.0
        rate = sweep / max(hist[-1][0] - hist[0][0], 1e-3)      # image deg/s, + = counter-clockwise
        # counter-clockwise in the image (y up) = the hand goes right -> left over the top;
        # image x -> installation angle: d angle / dx = (a1 - a0), flipped by mirror (see _angle)
        a0, a1 = c.get("camera_angle_range", [180.0, 0.0])
        dadx = (a1 - a0) * (-1.0 if self.direction["mirror"] else 1.0)
        return round(-rate * (1.0 if dadx >= 0 else -1.0), 1)

    HW_CHAIN = ("right_wrist", "right_elbow", "left_elbow", "left_wrist")

    def _human_wave(self, kp, ts):
        """The human wave (dance move, recording 20261221-152406-humane_wave_l_r): arms out, a
        ripple runs from one hand through the elbows to the other hand. Peaks of each wrist /
        elbow height (above the shoulder line, torso lengths; a peak = the highest within hw_look_s
        both sides, risen >= hw_prom) are found hw_look_s late. A wave ends at a wrist peak (B) when:
        the other wrist (A) peaked hw_gap_min_s .. hw_gap_max_s before, both >= hw_min_h; A dropped
        >= hw_sharp_drop within hw_sharp_s after its peak (a plane's wing holds up instead); B's
        elbow peaked in between; each wrist at its peak was >= hw_anti above the other (see-saw).
        Returns {"from": side A, "to": side B, "dur": s} or None."""
        c, st = self.c, self._hw
        sh = [_kp(kp, "left_shoulder"), _kp(kp, "right_shoulder")]
        hp = [_kp(kp, "left_hip"), _kp(kp, "right_hip")]
        if None in sh or None in hp:
            return None
        sy = (sh[0]["y"] + sh[1]["y"]) / 2
        T = (hp[0]["y"] + hp[1]["y"]) / 2 - sy
        if T <= 1:
            return None
        look, prom = c.get("hw_look_s", 0.2), c.get("hw_prom", 0.12)
        hist, peaks = st["hist"], st["peaks"]
        found = None
        for n in self.HW_CHAIN:
            q = _kp(kp, n)
            H = hist.setdefault(n, [])
            if q is not None:
                H.append((ts, (sy - q["y"]) / T))
                if n.endswith("wrist"):                       # last image x of each wrist
                    st["x"][n.split("_")[0]] = [(ts, q["x"])]
            while H and ts - H[0][0] > 2.5:
                H.pop(0)
            for tc, hc in [x for x in H if ts - x[0] >= look and x[0] > st["checked"].get(n, -1e18)]:
                st["checked"][n] = tc
                if any(pk[1] == n and abs(pk[0] - tc) < 0.25 for pk in peaks):
                    continue
                win = [x[1] for x in H if abs(x[0] - tc) <= look]
                before = [x[1] for x in H if tc - 0.8 <= x[0] <= tc]
                after = [x[1] for x in H if x[0] >= tc]
                if hc >= max(win) and hc - min(before) >= prom and hc - min(after) >= prom * 0.5:
                    peaks.append((tc, n, hc))
                    if n.endswith("wrist"):
                        found = self._hw_match(peaks, (tc, n, hc), hist) or found
        st["peaks"] = [pk for pk in peaks if ts - pk[0] <= 3.0]
        if found and found["t"] - st["last_t"] > 0.8:
            st["last_t"] = found["t"]
            return found
        return None

    def _hw_match(self, peaks, wB, hist):
        c = self.c
        tB, nB, hB = wB
        sB = nB.split("_")[0]
        sA = "left" if sB == "right" else "right"
        min_h = c.get("hw_min_h", 0.15)
        if hB < min_h:
            return None

        def at(side, t):                                     # a wrist's height near time t
            hs = [(abs(tt - t), h) for tt, h in hist.get(f"{side}_wrist", []) if abs(tt - t) <= 0.1]
            return min(hs)[1] if hs else None

        for tA, _, hA in sorted((pk for pk in peaks if pk[1] == f"{sA}_wrist" and pk[2] >= min_h
                                 and c.get("hw_gap_min_s", 0.3) <= tB - pk[0] <= c.get("hw_gap_max_s", 1.2)),
                                key=lambda pk: -pk[0]):
            after = [h for t, h in hist.get(f"{sA}_wrist", []) if tA < t <= tA + c.get("hw_sharp_s", 0.4)]
            if not after or hA - min(after) < c.get("hw_sharp_drop", 0.2):
                continue
            if not any(pk[1] == f"{sB}_elbow" and tA + 0.15 <= pk[0] <= tB + 0.25 for pk in peaks):
                continue
            oA, oB = at(sB, tA), at(sA, tB)
            anti = c.get("hw_anti", 0.6)
            if oA is None or oB is None or hA - oA < anti or hB - oB < anti:
                continue
            # which way round: the wave moved across the image from wrist A to wrist B; image x ->
            # installation angle like the hand angles (camera_angle_range, mirror; see _circle)
            xs = {s: st[-1][1] for s, st in self._hw["x"].items() if st}
            dx = (xs.get(sB, 0.0) - xs.get(sA, 0.0)) if len(xs) == 2 else (1.0 if sA == "right" else -1.0)
            a0, a1 = c.get("camera_angle_range", [180.0, 0.0])
            dadx = (a1 - a0) * (-1.0 if self.direction["mirror"] else 1.0)
            turn = 1 if dx * dadx >= 0 else -1          # +1 = increasing installation angle
            return {"t": tB, "from": sA, "to": sB, "dur": round(tB - tA, 2), "turn": turn}
        return None

    def _track_hands(self, kp, box, w, ts=None):
        """Update ctx["hands"][side] from the wrists. Returns {side: raw height or None}.
        Per hand: x (0..1 in the image), angle (from x), height (0 hip .. 1 full up), and for the
        hand play effect: reach (|wrist - shoulder| sideways, torso lengths), speed (torso lengths
        per second, smoothed), aim (direction from the wrist's offset from the body centre,
        gun_aim_gain, like the finger gun aim). ctx["hands_apart"]: wrist distance in torso lengths."""
        hip_y, torso = self._body_scale(kp, box)
        k = self.c.get("hand_smooth", 0.5)
        span = 1.0 + self.c.get("hand_full_up_torso", 1.3)        # hip -> shoulder -> full up
        sh = [q for q in (_kp(kp, "left_shoulder"), _kp(kp, "right_shoulder")) if q]
        body_x = (sum(q["x"] for q in sh) / len(sh)) if sh else ((box["x1"] + box["x2"]) / 2 if box else None)
        ts = ts or time.time()
        heights, wrists = {}, {}
        for side in SIDES:
            wr = _kp(kp, f"{side}_wrist")
            if wr is None or torso is None:
                self.ctx["hands"][side] = None
                heights[side] = None
                self._wrist_prev.pop(side, None)
                self._circ.pop(side, None)
                continue
            wrists[side] = wr
            height = min(max((hip_y - wr["y"]) / (span * torso), 0.0), 1.0)
            x = min(max(wr["x"] / w, 0.0), 1.0)
            prev = self.ctx["hands"][side]
            if prev is not None:
                x = k * prev["x"] + (1 - k) * x
                height_s = k * prev["height"] + (1 - k) * height
            else:
                height_s = height
            shp = _kp(kp, f"{side}_shoulder")
            reach = abs(wr["x"] - shp["x"]) / torso if shp else 0.0
            speed, vx = 0.0, 0.0
            pw = self._wrist_prev.get(side)
            if pw and 0.005 < ts - pw[0] < 0.3:
                dt = ts - pw[0]
                vx = (wr["x"] - pw[1]) / torso / dt
                speed = ((wr["x"] - pw[1]) ** 2 + (wr["y"] - pw[2]) ** 2) ** 0.5 / torso / dt
            self._wrist_prev[side] = (ts, wr["x"], wr["y"])
            ps = prev.get("speed", 0.0) if prev else 0.0
            aim_x = (body_x + (wr["x"] - body_x) / torso * self.c.get("gun_aim_gain", 0.8) * w) / w \
                if body_x is not None else x
            circle = self._circle(side, wr, shp, torso, ts)
            self.ctx["hands"][side] = {"x": x, "angle": self._angle(x), "height": height_s,
                                       "reach": round(reach, 3), "speed": round(0.5 * ps + 0.5 * speed, 3),
                                       "vx": round(vx, 3), "aim": round(self._angle(aim_x), 1),
                                       "circle": circle}
            self.debug["wrists"][side] = {"x": wr["x"], "y": wr["y"]}
            heights[side] = height
        if len(wrists) == 2 and torso:
            a, b = wrists["left"], wrists["right"]
            self.ctx["hands_apart"] = round(((a["x"] - b["x"]) ** 2 + (a["y"] - b["y"]) ** 2) ** 0.5 / torso, 3)
            # "the plane": the wrist-to-wrist line's tilt, deg, + = the person's left hand higher
            self.ctx["wing_bank"] = round(math.degrees(math.atan2(b["y"] - a["y"], abs(a["x"] - b["x"]) + 1e-6)), 1)
        else:
            self.ctx["hands_apart"] = None
            self.ctx["wing_bank"] = None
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

    def _guns(self, main, w, ts):
        """Finger gun pose, aim and recoil shots of the main person's hands. True = a hand is armed."""
        c = self.c
        kp, box, hands = main.get("keypoints", {}), main.get("box"), main.get("hands") or {}
        hip_y, torso = self._body_scale(kp, box)
        sh = [q for q in (_kp(kp, "left_shoulder"), _kp(kp, "right_shoulder")) if q]
        body_x = (sum(q["x"] for q in sh) / len(sh)) if sh else ((box["x1"] + box["x2"]) / 2 if box else None)
        span = 1.0 + c.get("hand_full_up_torso", 1.3)
        hold, need = c.get("gun_hold_s", 1.0), c.get("gun_frames", 3)
        armed_any = False
        for side in SIDES:
            g = self.guns[side]
            hand = hands.get(side)
            wr = _kp(kp, f"{side}_wrist")
            min_h = c.get("gun_min_height", 0.1)               # a hanging hand is no gun
            raised = (wr is not None and torso is not None
                      and (hip_y - wr["y"]) / (span * torso) >= min_h)
            th = self.ctx["hands"].get(side)
            if th and th.get("circle"):                          # an arm circling (le manege) is no gun
                self._circ_t[side] = ts
            if ts - self._circ_t.get(side, -1e9) < c.get("gun_after_circle_s", 2.0):
                raised = False
            if raised and hand and hand.get("keypoints") and hand.get("score", 1.0) >= c.get("min_hand_score", 0.5):
                _, per = openness(hand["keypoints"])
                if (per["index"] >= c.get("gun_index", 0.55)
                        and max(per["middle"], per["ring"], per["pinky"]) <= c.get("gun_curl", 0.3)):
                    g["gun_t"].append(ts)
            armed = sum(1 for t in g["gun_t"] if ts - t <= hold) >= need
            if wr is None or torso is None or body_x is None:
                g["prev"], g["aim"] = None, None
                self.ctx["gun"][side] = dict(self._gun_ctx(g), armed=armed)
                armed_any = armed_any or armed
                continue
            height = min(max((hip_y - wr["y"]) / (span * torso), 0.0), 1.0)
            x = (body_x + (wr["x"] - body_x) / torso * c.get("gun_aim_gain", 0.5) * w) / w
            g["aim"] = {"angle": round(self._angle(x), 1), "height": round(height, 3)}
            g["hist"].append((ts, g["aim"]))
            if g["prev"] is not None and 0.005 < ts - g["prev"][0] < 0.25:
                vy = (wr["y"] - g["prev"][1]) / torso / (ts - g["prev"][0])     # + = down, torso/s
                if vy >= c.get("shot_reset_vy", 0.5) or ts - g["last_shot"] >= c.get("shot_rearm_s", 0.8):
                    g["ready"] = True
                if (armed and g["ready"] and vy <= -c.get("shot_vy", 1.5)
                        and ts - g["last_shot"] >= c.get("shot_min_gap_s", 0.25)):
                    lag = ts - c.get("shot_aim_lag_s", 0.15)        # where it pointed before the flick
                    before = [a for t, a in g["hist"] if t <= lag]
                    aim = before[-1] if before else g["hist"][0][1]
                    g["ready"], g["last_shot"] = False, ts
                    if aim["height"] >= min_h:                      # else: the arm being raised
                        g["shot_aim"] = dict(aim, t=round(ts, 3))
                        g["shots"] += 1
            g["prev"] = (ts, wr["y"])
            self.ctx["gun"][side] = dict(self._gun_ctx(g), armed=armed)
            armed_any = armed_any or armed
        return armed_any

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

    def _pick_main(self, persons, ts):
        """Sticky main person (see the module doc). Returns (person | None, holding)."""
        c, st = self.c, self._main
        boxed = [p for p in persons if p.get("box")]
        largest = max(boxed, key=lambda p: _area(p["box"]), default=None)
        prev, main = st["box"], None
        if prev is None:
            main = largest
        else:
            pw, best = max(prev["x2"] - prev["x1"], 1.0), None
            for p in boxed:
                iou = _iou(prev, p["box"])
                jump = abs(_cx(p["box"]) - _cx(prev)) / pw          # centre shift, in box widths
                if iou >= c.get("main_min_iou", 0.2) or jump <= c.get("main_max_jump", 0.5):
                    s = iou - 0.2 * jump
                    if best is None or s > best:
                        main, best = p, s
            if main is None:
                if ts - st["seen"] <= c.get("main_hold_s", 0.7):
                    return None, True                               # lost a moment: hold
                main = largest                                      # gone: start over
                if main is not None:
                    st["switches"] += 1
            elif largest is not None and largest is not main and \
                    _area(largest["box"]) >= c.get("main_switch_ratio", 2.0) * _area(main["box"]):
                st["bigger_t"] = st["bigger_t"] or ts
                if ts - st["bigger_t"] >= c.get("main_switch_s", 1.5):   # someone stays well in front
                    main = largest
                    st["switches"] += 1
            else:
                st["bigger_t"] = None
        if main is None:
            st["box"] = None
        else:
            if main is largest:
                st["bigger_t"] = None
            st["box"], st["seen"] = main["box"], ts
        return main, False

    def update(self, d):
        """Feed one /meta frame. Returns a list of (condition, 'start'|'end') transitions."""
        if d.get("stream_id", 0) != self.camera:
            return []
        self._reload_direction()
        self.debug = {"main": None, "wrists": {}}
        c, ctx = self.c, self.ctx
        far = c.get("max_person_distance_m")          # farther = ignored (no depth: kept)
        persons = [p for p in d.get("persons", []) if (p.get("score") or 0) >= c.get("min_person_score", 0.5)
                   and not (far and p.get("depth_m") is not None and p["depth_m"] > far)]
        w, h = d.get("size") or (640, 480)
        raw = {n: False for n in self.conds}
        ctx["n_persons"] = len(persons)
        main, holding = self._pick_main(persons, d.get("ts") or time.time())
        self.debug["main_switches"] = self._main["switches"]
        if holding:
            # main person briefly lost: keep the last values (ctx untouched), no new pulses
            for n in self.conds:
                if not n.startswith("object:"):
                    raw[n] = self.raw.get(n, False) and n not in ("both_hands_wave", "human_wave")
            self.debug["main_held"] = True
        elif main is not None:
            self.debug["main"] = main.get("id")
            raw["person"] = True
            b = main.get("box")
            if b:
                ctx["person_x"] = min(max((b["x1"] + b["x2"]) / 2 / w, 0.0), 1.0)
                ctx["person_angle"] = self._angle(ctx["person_x"])
            ctx["person_depth_m"] = main.get("depth_m")
            heights = self._track_hands(main.get("keypoints", {}), b, w, d.get("ts"))
            up_at = c.get("hand_up_at", 0.35)
            for side in SIDES:
                raw[f"{side}_hand_up"] = heights[side] is not None and heights[side] >= up_at
            raw["hand_up"] = raw["left_hand_up"] or raw["right_hand_up"]
            raw["hand_circle"] = any(h is not None and h["circle"] for h in ctx["hands"].values())
            hw = self._human_wave(main.get("keypoints", {}), d.get("ts") or time.time())
            if hw:
                self._hw["n"] += 1
                ctx["human_wave"] = dict(hw, n=self._hw["n"])
            raw["human_wave"] = hw is not None
            raw["hand_play"] = raw["hand_up"] or raw["hand_circle"] or raw["human_wave"] \
                or self.conds["human_wave"].state or any(   # or a hand moving fast above the hip
                h is not None and h["height"] >= c.get("hand_play_min_height", 0.15)
                and h["speed"] >= c.get("hand_play_speed", 2.0) for h in ctx["hands"].values())
            raw["both_hands_wave"] = self._gesture(heights, d.get("ts") or time.time())
            raw["middle_finger"] = self._fingers(main.get("hands"))
            raw["finger_gun"] = self._guns(main, w, d.get("ts") or time.time())
            face = main.get("face")
            if face:
                ctx["smile"] = face.get("smile", 0.0)
                raw["smile"] = ctx["smile"] >= c.get("smile_at", 0.6)
        else:
            self.g_state, self.g_low_t = "down", None
            ctx["gesture"]["state"] = "down"
            ctx.update(person_x=None, person_angle=None, person_depth_m=None, smile=0.0,
                       hands={"left": None, "right": None}, fingers={"left": None, "right": None},
                       middle_finger_side=None, hands_apart=None, wing_bank=None)
            self._wrist_prev, self._circ = {}, {}
            self._hw.update(hist={}, checked={}, peaks=[], x={})
            for side in SIDES:                     # shot counters keep counting (the game compares)
                g = self.guns[side]
                g["gun_t"].clear(); g["hist"].clear()
                g["prev"], g["aim"], g["ready"] = None, None, True
                ctx["gun"][side] = self._gun_ctx(g)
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
        ctx["human_wave"]["recent"] = self.conds["human_wave"].state   # the last wave is still fresh
        return out


def _kp(kp, name, min_conf=0.3):
    p = kp.get(name)
    return p if p and p.get("conf", 1.0) >= min_conf else None


def _area(b):
    return (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]) if b else 0.0


def _cx(b):
    return (b["x1"] + b["x2"]) / 2


def _iou(a, b):
    ix = max(0.0, min(a["x2"], b["x2"]) - max(a["x1"], b["x1"]))
    iy = max(0.0, min(a["y2"], b["y2"]) - max(a["y1"], b["y1"]))
    inter = ix * iy
    union = _area(a) + _area(b) - inter
    return inter / union if union > 0 else 0.0

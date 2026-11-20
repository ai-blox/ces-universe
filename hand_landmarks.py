"""21-point hand landmarks from body-pose wrists.

The body pose model (COCO 17 keypoints) gives wrist + elbow. From the forearm
direction we cut a rotated square crop around each hand (fingers pointing "up"
in the crop, which is what the MediaPipe landmark model expects) and run the
MediaPipe hand-landmark model on it. When a hand was found in the previous
frame, its landmarks give a tighter crop (MediaPipe-style tracking).

Model: handpose_estimation_mediapipe_2023feb.onnx from opencv_zoo (Apache-2.0).
"""
import os
import time
import urllib.request

import cv2
import numpy as np

MODEL_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "handpose_estimation_mediapipe/handpose_estimation_mediapipe_2023feb.onnx")
MODEL_MD5 = "9cd8e22ab5ff56a15806e66ee0df896d"

HAND_KEYPOINTS = [
    "wrist",
    "thumb_cmc", "thumb_mcp", "thumb_ip", "thumb_tip",
    "index_finger_mcp", "index_finger_pip", "index_finger_dip", "index_finger_tip",
    "middle_finger_mcp", "middle_finger_pip", "middle_finger_dip", "middle_finger_tip",
    "ring_finger_mcp", "ring_finger_pip", "ring_finger_dip", "ring_finger_tip",
    "pinky_mcp", "pinky_pip", "pinky_dip", "pinky_tip",
]

IN = 224  # model input size


def ensure_model(path):
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        tmp = path + ".part"
        urllib.request.urlretrieve(MODEL_URL, tmp)
        os.replace(tmp, path)
    return path


def _crop_matrix(center, up, side):
    """2x3 affine mapping crop pixel (u, v) -> image pixel, crop 'up' = image direction `up`."""
    dx, dy = up
    s = side / IN
    R = np.array([[-dy, -dx], [dx, -dy]], np.float64) * s
    t = np.asarray(center, np.float64) - R @ np.array([IN / 2, IN / 2])
    return np.hstack([R, t[:, None]])


class HandLandmarker:
    """npu = npu_helper.NpuHelper hosting the 'hand' model (RK3588 NPU); None = CPU (onnxruntime)."""

    def __init__(self, model_path, threads=1, min_score=0.5, npu=None):
        self.min_score = min_score
        self.npu = npu
        self.n_calls, self.t_calls = 0, 0.0
        if npu is None:
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.intra_op_num_threads = threads
            so.inter_op_num_threads = 1
            so.log_severity_level = 3
            self.sess = ort.InferenceSession(ensure_model(model_path), so, providers=["CPUExecutionProvider"])
            self.input = self.sess.get_inputs()[0].name

    def _infer(self, crop_rgb_u8):
        t = time.perf_counter()
        try:
            if self.npu is not None:
                o = self.npu.infer("hand", crop_rgb_u8)
                return o[:63][None], o[63:64][None], o[64:65][None], o[65:128][None]
            x = crop_rgb_u8.astype(np.float32)[None] * (1.0 / 255.0)
            return self.sess.run(None, {self.input: x})
        finally:
            self.n_calls += 1
            self.t_calls += time.perf_counter() - t

    # -- ROIs ---------------------------------------------------------------------------------

    @staticmethod
    def roi_from_arm(wrist, elbow, person_h):
        w, e = np.asarray(wrist, float), np.asarray(elbow, float)
        v = w - e
        L = float(np.hypot(*v))
        if L < 1e-3:
            return None
        up = v / L
        # forearms pointing at the camera look short: never go below a fraction of body height
        side = max(1.4 * L, 0.20 * person_h, 48.0)
        center = w + up * (0.30 * side)
        return center, up, side

    @staticmethod
    def roi_from_landmarks(lm):
        pts = lm[:, :2]
        v = pts[9] - pts[0]  # wrist -> middle finger MCP
        n = float(np.hypot(*v))
        if n < 1e-3:
            return None
        up = v / n
        right = np.array([-up[1], up[0]])
        a, b = pts @ right, pts @ up
        center = right * (a.min() + a.max()) / 2 + up * (b.min() + b.max()) / 2
        side = max(a.max() - a.min(), b.max() - b.min()) * 2.0
        return center, up, max(side, 32.0)

    # -- inference ----------------------------------------------------------------------------

    def run(self, rgb, roi):
        """Returns (score, landmarks Nx3 in image px, handedness) or None."""
        center, up, side = roi
        M = _crop_matrix(center, up, side)
        crop = cv2.warpAffine(rgb, M, (IN, IN), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
        lm, score, handed, _world = self._infer(crop)
        score = float(score.reshape(-1)[0])
        if score < self.min_score:
            return None
        lm = lm.reshape(21, 3).astype(np.float64)
        xy = lm[:, :2] @ M[:, :2].T + M[:, 2]
        z = lm[:, 2] * (side / IN)
        return score, np.c_[xy, z], float(handed.reshape(-1)[0])


def _iou(a, b):
    ix = max(0.0, min(a["x2"], b["x2"]) - max(a["x1"], b["x1"]))
    iy = max(0.0, min(a["y2"], b["y2"]) - max(a["y1"], b["y1"]))
    inter = ix * iy
    ua = (a["x2"] - a["x1"]) * (a["y2"] - a["y1"]) + (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]) - inter
    return inter / ua if ua > 0 else 0.0


class HandTracker:
    """Per-camera state: last landmarks per hand so the next crop can follow the hand."""

    def __init__(self, landmarker, min_wrist_conf=0.3):
        self.lmk = landmarker
        self.min_wrist_conf = min_wrist_conf
        self.prev = []  # list of (side_name, wrist_xy, landmarks)

    def _match_prev(self, side_name, wrist, radius, used):
        best, bd = None, radius
        for i, (ps, pw, _lm) in enumerate(self.prev):
            if ps != side_name or i in used:
                continue
            d = float(np.hypot(*(pw - wrist)))
            if d < bd:
                best, bd = i, d
        return best

    def process(self, rgb, persons):
        """Adds person['hands'] = {'left': {...}, 'right': {...}} in place."""
        h, w = rgb.shape[:2]
        new_prev, used, found = [], set(), []   # found: (score, person, side, hand_dict)
        for p in persons:
            kp = p.get("keypoints", {})
            box = p.get("box")
            person_h = (box["y2"] - box["y1"]) if box else h / 2
            for side_name in ("left", "right"):
                wr, el = kp.get(f"{side_name}_wrist"), kp.get(f"{side_name}_elbow")
                if not wr or wr.get("conf", 1) < self.min_wrist_conf:
                    continue
                wrist = np.array([wr["x"], wr["y"]])
                rois = []
                if el and el.get("conf", 1) >= self.min_wrist_conf:
                    arm = self.lmk.roi_from_arm(wrist, (el["x"], el["y"]), person_h)
                    if arm:
                        rois.append(arm)
                if not rois:
                    continue
                j = self._match_prev(side_name, wrist, 0.6 * rois[0][2], used)
                if j is not None:
                    tr = self.lmk.roi_from_landmarks(self.prev[j][2])
                    if tr:
                        used.add(j)
                        rois.insert(0, tr)  # try tracked crop first
                for roi in rois:
                    res = self.lmk.run(rgb, roi)
                    if res is None:
                        continue
                    score, lm, _handed = res
                    xy = lm[:, :2]
                    hand = {
                        "score": round(score, 3),
                        "box": {"x1": round(float(xy[:, 0].min()), 1), "y1": round(float(xy[:, 1].min()), 1),
                                "x2": round(float(xy[:, 0].max()), 1), "y2": round(float(xy[:, 1].max()), 1)},
                        "keypoints": {n: {"x": round(float(a), 1), "y": round(float(b), 1), "z": round(float(c), 1)}
                                      for n, (a, b, c) in zip(HAND_KEYPOINTS, lm)},
                    }
                    found.append((score, p, side_name, hand, wrist, lm))
                    break
        # two wrists can land on the same physical hand (clasped hands, pose confusion): keep the best
        kept = []
        for item in sorted(found, key=lambda t: -t[0]):
            if all(_iou(item[3]["box"], k[3]["box"]) < 0.5 for k in kept):
                kept.append(item)
        for _score, p, side_name, hand, wrist, lm in kept:
            p.setdefault("hands", {})[side_name] = hand
            new_prev.append((side_name, wrist, lm))
        self.prev = new_prev



"""Smile score per person from the body-pose face keypoints.

The pose model gives eyes + nose. From them we cut a 64x64 grayscale face crop, rotated so the
eyes are level, and run FER+ (emotion-ferplus-8, ONNX model zoo, MIT). The smile score is the
softmax probability of the "happiness" class.

FER+ classes: neutral, happiness, surprise, sadness, anger, disgust, fear, contempt.
"""
import os

import cv2
import numpy as np

FER_CLASSES = ["neutral", "happiness", "surprise", "sadness", "anger", "disgust", "fear", "contempt"]
SIZE = 64


def _softmax(z):
    z = np.asarray(z, np.float64)
    e = np.exp(z - z.max())
    return e / e.sum()


def face_roi(kp, min_conf=0.5, min_eye_dist=8.0):
    """(center, up, side) for a face crop, or None. Needs both eyes and the nose."""
    le, re, no = kp.get("left_eye"), kp.get("right_eye"), kp.get("nose")
    if not (le and re and no) or min(le.get("conf", 1), re.get("conf", 1), no.get("conf", 1)) < min_conf:
        return None
    l, r = np.array([le["x"], le["y"]]), np.array([re["x"], re["y"]])
    v = l - r                      # person's right eye -> left eye (points image-right when facing camera)
    d = float(np.hypot(*v))
    if d < min_eye_dist:
        return None
    e = v / d
    down = np.array([-e[1], e[0]])
    center = (l + r) / 2 + down * (0.45 * d)
    return center, -down, 2.6 * d


def crop_matrix(center, up, side, size):
    """2x3 affine mapping crop pixel (u, v) -> image pixel, crop 'up' = image direction `up`."""
    dx, dy = up
    s = side / size
    R = np.array([[-dy, -dx], [dx, -dy]], np.float64) * s
    t = np.asarray(center, np.float64) - R @ np.array([size / 2, size / 2])
    return np.hstack([R, t[:, None]])


class SmileDetector:
    """npu = npu_helper.NpuHelper hosting the 'smile' model; None = CPU (onnxruntime, fer_clean.onnx)."""

    def __init__(self, onnx_path, npu=None):
        self.npu = npu
        self.n_calls = 0
        if npu is None:
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.intra_op_num_threads = 1
            so.log_severity_level = 3
            self.sess = ort.InferenceSession(onnx_path, so, providers=["CPUExecutionProvider"])

    def _logits(self, crop_u8):
        self.n_calls += 1
        if self.npu is not None:
            return self.npu.infer("smile", crop_u8.reshape(SIZE, SIZE, 1))
        return self.sess.run(None, {"Input3": crop_u8.astype(np.float32).reshape(1, 1, SIZE, SIZE)})[0][0]

    def crop(self, gray, roi):
        M = crop_matrix(*roi, SIZE)
        crop = cv2.warpAffine(gray, M, (SIZE, SIZE), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_AREA,
                              borderMode=cv2.BORDER_REPLICATE)
        return crop, M

    def process(self, gray, persons):
        """Adds person['face'] = {'box': {...}, 'smile': p, 'expression': top class} in place."""
        for p in persons:
            roi = face_roi(p.get("keypoints", {}))
            if roi is None:
                continue
            crop, M = self.crop(gray, roi)
            prob = _softmax(self._logits(crop))
            corners = np.array([[0, 0, 1], [SIZE, 0, 1], [0, SIZE, 1], [SIZE, SIZE, 1]], float) @ M.T
            k = int(prob.argmax())
            p["face"] = {
                "box": {"x1": round(float(corners[:, 0].min()), 1), "y1": round(float(corners[:, 1].min()), 1),
                        "x2": round(float(corners[:, 0].max()), 1), "y2": round(float(corners[:, 1].max()), 1)},
                "smile": round(float(prob[1]), 3),
                "expression": FER_CLASSES[k],
            }

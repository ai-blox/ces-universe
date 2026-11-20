import sys, os, json, cv2, numpy as np
sys.path.insert(0, "/home/ubuntu/voyager-sdk")
from axelera.app import create_inference_stream
import pose_json_stream as P
from hand_landmarks import HandLandmarker, HandTracker, _crop_matrix, IN
src = sys.argv[1]; out = sys.argv[2]; os.makedirs(out, exist_ok=True)
lmk = HandLandmarker("hand_models/handpose_estimation_mediapipe_2023feb.onnx", threads=2, min_score=0.0)
orig_run = lmk.run
log = []
def run(rgb, roi):
    center, up, side = roi
    M = _crop_matrix(center, up, side)
    crop = cv2.warpAffine(rgb, M, (IN, IN), flags=cv2.WARP_INVERSE_MAP)
    x = crop.astype(np.float32)[None] / 255.
    o = lmk.sess.run(None, {lmk.input: x})
    log.append((crop, [float(v.reshape(-1)[0]) for v in o[1:3]], o[0].reshape(21,3)))
    return orig_run(rgb, roi)
lmk.run = run
tr = HandTracker(lmk)
s = create_inference_stream(network="yolo26spose-coco-onnx", sources=[src], aipu_cores=4, low_latency=True)
saved = 0
for i, fr in enumerate(s):
    if i % 15: continue
    d = P.frame_to_dict(fr, [src], 0.0)
    bgr = P.to_bgr(fr.image.asarray().copy(), str(fr.image.color_format), fr.image.width, fr.image.height)
    log.clear()
    tr.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), d["persons"])
    for k, (crop, (o1, o2), lm) in enumerate(log):
        c = cv2.cvtColor(crop, cv2.COLOR_RGB2BGR).copy()
        for (x, y, z) in lm: cv2.circle(c, (int(x), int(y)), 2, (0,255,0), -1)
        cv2.putText(c, f"o1={o1:.2f} o2={o2:.2f}", (3, 14), 0, 0.45, (0,255,255), 1)
        cv2.imwrite(f"{out}/f{i:04d}_c{k}.jpg", c); saved += 1
    for p in d["persons"]:
        for h in p.get("hands", {}).values():
            for q in h["keypoints"].values(): cv2.circle(bgr, (int(q["x"]), int(q["y"])), 2, (0,255,0), -1)
        for n in ("left_wrist","right_wrist","left_elbow","right_elbow"):
            q = p["keypoints"][n]; cv2.circle(bgr, (int(q["x"]), int(q["y"])), 5, (0,0,255), 2)
    cv2.imwrite(f"{out}/f{i:04d}.jpg", bgr)
    if i > 400: break
s.stop(); print("saved", saved)

import sys, cv2, numpy as np, collections
sys.path.insert(0, "/home/ubuntu/voyager-sdk")
from axelera.app import create_inference_stream
import pose_json_stream as P
from hand_landmarks import HandLandmarker, HandTracker, _crop_matrix, IN
src = sys.argv[1]
lmk = HandLandmarker("hand_models/handpose_estimation_mediapipe_2023feb.onnx", threads=2, min_score=0.5)
st = collections.Counter(); scores = collections.defaultdict(list)
orig = lmk.run; orig_arm = lmk.roi_from_arm; orig_lm = lmk.roi_from_landmarks
kind = {}
def arm(*a):
    r = orig_arm(*a)
    if r: kind[id(r)] = "arm"
    return r
def lmroi(*a):
    r = orig_lm(*a)
    if r: kind[id(r)] = "trk"
    return r
def run(rgb, roi):
    k = kind.get(id(roi), "?")
    center, up, side = roi; M = _crop_matrix(center, up, side)
    crop = cv2.warpAffine(rgb, M, (IN, IN), flags=cv2.WARP_INVERSE_MAP)
    o = lmk.sess.run(None, {lmk.input: crop.astype(np.float32)[None] / 255.})
    scores[k].append(float(o[1].reshape(-1)[0]))
    return orig(rgb, roi)
lmk.run = run; lmk.roi_from_arm = arm; lmk.roi_from_landmarks = lmroi
tr = HandTracker(lmk)
s = create_inference_stream(network="yolo26spose-coco-onnx", sources=[src], aipu_cores=4, low_latency=True)
wconf = []
for i, fr in enumerate(s):
    d = P.frame_to_dict(fr, [src], 0.0)
    for p in d["persons"]:
        for sd in ("left", "right"):
            wconf.append((p["keypoints"][f"{sd}_wrist"]["conf"], p["keypoints"][f"{sd}_elbow"]["conf"]))
    bgr = P.to_bgr(fr.image.asarray().copy(), str(fr.image.color_format), fr.image.width, fr.image.height)
    tr.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), d["persons"])
    st["hands"] += sum(len(p.get("hands", {})) for p in d["persons"]); st["frames"] += 1
    if i > 900: break
s.stop()
w = np.array(wconf)
print(st, "wrists>=.3:", (w[:,0]>=.3).mean().round(2), "elbows>=.3:", (w[:,1]>=.3).mean().round(2))
for k, v in scores.items():
    v = np.array(v); print(k, len(v), "pass>=.5:", (v>=.5).mean().round(2), "median", np.median(v).round(2))

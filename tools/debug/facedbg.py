import sys, os, cv2, numpy as np
sys.path.insert(0, "/home/ubuntu/voyager-sdk")
from axelera.app import create_inference_stream
import pose_json_stream as P
from face_smile import SmileDetector, face_roi
from npu_helper import NpuHelper
src, out, every, maxn = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
os.makedirs(out, exist_ok=True)
npu = NpuHelper("hand_models", core=0, models=["smile"])
det = SmileDetector(None, npu=npu)
s = create_inference_stream(network="yolo26spose-coco-onnx", sources=[src], aipu_cores=4, low_latency=True)
k = 0
for i, fr in enumerate(s):
    if i % every: continue
    d = P.frame_to_dict(fr, [src], 0.0)
    gray = cv2.cvtColor(P.to_bgr(fr.image.asarray().copy(), str(fr.image.color_format), fr.image.width, fr.image.height), cv2.COLOR_BGR2GRAY)
    for p in d["persons"]:
        roi = face_roi(p["keypoints"])
        if roi is None: continue
        crop, _ = det.crop(gray, roi)
        z = det._logits(crop); e = np.exp(z - z.max()); pr = e / e.sum()
        big = cv2.resize(crop, (128, 128), interpolation=cv2.INTER_NEAREST)
        cv2.putText(big, f"{pr[1]:.2f}", (3, 14), 0, 0.5, 255, 1)
        cv2.imwrite(f"{out}/{i:05d}_{k}.png", big); k += 1
    if k >= maxn: break
s.stop(); npu.close(); print("crops", k)

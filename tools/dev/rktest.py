import sys, os, time, ctypes, glob
import numpy as np, cv2
H = "/home/ubuntu/voyager-sdk/hand_models"
ctypes.CDLL(os.path.join(H, "lib/librknnrt.so"), mode=ctypes.RTLD_GLOBAL)
sys.path.insert(0, os.path.join(H, "pylib"))
from rknnlite.api import RKNNLite
import rknnlite.api.rknn_runtime as _rt
_rt.RKNNRuntime._get_rknn_api_lib_path = lambda self, *a, **k: os.path.join(H, "lib/librknnrt.so")
import onnxruntime as ort

r = RKNNLite(verbose=False)
assert r.load_rknn(os.path.join(H, "hand_fp16.rknn")) == 0
assert r.init_runtime(core_mask=RKNNLite.NPU_CORE_AUTO) == 0
s = ort.InferenceSession(os.path.join(H, "handpose_estimation_mediapipe_2023feb.onnx"),
                         providers=["CPUExecutionProvider"])

# real hand crops saved by the debug run, else a synthetic image
crops = sorted(glob.glob("/tmp/hd/f*_c*.jpg"))[:12]
imgs = [cv2.cvtColor(cv2.imread(c), cv2.COLOR_BGR2RGB) for c in crops] or \
       [cv2.GaussianBlur((np.random.rand(224, 224, 3) * 255).astype(np.uint8), (41, 41), 0)]

x = imgs[0]
o = r.inference(inputs=[x[None]], data_format=["nhwc"])
print("rknn outputs", [a.shape for a in o])
t = time.perf_counter()
for _ in range(100):
    r.inference(inputs=[x[None]], data_format=["nhwc"])
print("rknn latency %.2f ms/hand" % ((time.perf_counter() - t) / 100 * 1000))

lm_err, sc = [], []
for x in imgs:
    a = r.inference(inputs=[x[None]], data_format=["nhwc"])
    b = s.run(None, {s.get_inputs()[0].name: x[None].astype(np.float32) / 255})
    lm_err.append(np.abs(a[0].reshape(-1) - b[0].reshape(-1)).max())
    sc.append((float(a[1].reshape(-1)[0]), float(b[1].reshape(-1)[0])))
print("images", len(imgs), "max landmark diff (px in 224 crop): %.2f" % max(lm_err))
print("score npu vs cpu:", " ".join("%.2f/%.2f" % p for p in sc))

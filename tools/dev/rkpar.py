import sys, os, time, numpy as np, warnings
H = "/home/ubuntu/voyager-sdk/hand_models"; sys.path.insert(0, H + "/pylib")
with warnings.catch_warnings():
    warnings.simplefilter("ignore")
    from rknnlite.api import RKNNLite
    import rknnlite.api.rknn_runtime as rt
rt.RKNNRuntime._get_rknn_api_lib_path = lambda self, *a, **k: H + "/lib/librknnrt.so"
core = int(sys.argv[1]); masks = [RKNNLite.NPU_CORE_0, RKNNLite.NPU_CORE_1, RKNNLite.NPU_CORE_2]
r = RKNNLite(verbose=False); r.load_rknn(H + "/hand_fp16.rknn"); r.init_runtime(core_mask=masks[core])
x = (np.random.rand(1, 224, 224, 3) * 255).astype(np.uint8)
for _ in range(5): r.inference(inputs=[x], data_format=["nhwc"])
t = time.perf_counter(); n = 100
for _ in range(n): r.inference(inputs=[x], data_format=["nhwc"])
t_full = (time.perf_counter() - t) / n * 1000
# also: sleep between calls (bursty, like real use)
ts = []
for _ in range(30):
    time.sleep(0.03); t = time.perf_counter(); r.inference(inputs=[x], data_format=["nhwc"]); ts.append(time.perf_counter() - t)
print(f"core {core}: back-to-back {t_full:.1f} ms, bursty {1000*np.median(ts):.1f} ms", flush=True)

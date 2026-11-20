from rknn.api import RKNN
r = RKNN(verbose=False)
r.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform="rk3588")
assert r.load_onnx(model="hand_nchw.onnx") == 0
assert r.build(do_quantization=False) == 0
assert r.export_rknn("hand_fp16.rknn") == 0
print("OK")

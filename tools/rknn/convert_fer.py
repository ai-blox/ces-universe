import onnx, numpy as np, onnxruntime as ort
from rknn.api import RKNN
m = onnx.load("fer.onnx")
inits = {i.name for i in m.graph.initializer}
keep = [i for i in m.graph.input if i.name not in inits]
del m.graph.input[:]; m.graph.input.extend(keep)
onnx.save(m, "fer_clean.onnx"); print("inputs:", [i.name for i in keep])
r = RKNN(verbose=False)
r.config(mean_values=[[0]], std_values=[[1]], target_platform="rk3588")
assert r.load_onnx(model="fer_clean.onnx") == 0
assert r.build(do_quantization=False) == 0
assert r.export_rknn("smile_fp16.rknn") == 0
# sanity: simulator vs onnxruntime on a random face-like input
x = (np.random.rand(1, 1, 64, 64) * 255).astype(np.float32)
s = ort.InferenceSession("fer_clean.onnx", providers=["CPUExecutionProvider"])
ref = s.run(None, {"Input3": x})[0]
assert r.init_runtime() == 0
sim = r.inference(inputs=[x.astype(np.uint8).reshape(1, 64, 64, 1)], data_format=["nhwc"])[0]
print("onnx", np.round(ref, 2), "\nsim ", np.round(sim, 2))
print("OK")

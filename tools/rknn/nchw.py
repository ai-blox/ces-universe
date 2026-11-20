import onnx
from onnx import helper, TensorProto
m = onnx.load("hand.onnx"); g = m.graph
old = g.input[0]; name = old.name
new_in = helper.make_tensor_value_info("input_nchw", TensorProto.FLOAT, [1, 3, 224, 224])
tr = helper.make_node("Transpose", ["input_nchw"], [name + "_nhwc"], perm=[0, 2, 3, 1])
for n in g.node:
    for i, x in enumerate(n.input):
        if x == name: n.input[i] = name + "_nhwc"
g.node.insert(0, tr); g.input.remove(old); g.input.insert(0, new_in)
onnx.checker.check_model(m); onnx.save(m, "hand_nchw.onnx"); print("saved")

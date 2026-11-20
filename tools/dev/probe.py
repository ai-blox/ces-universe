import sys; sys.path.append("/home/ubuntu/voyager-sdk")
from axelera.app import create_inference_stream
s = create_inference_stream(network="yolo26spose-coco-onnx", sources=["usb:0:640x480@30"], aipu_cores=4)
for i, fr in enumerate(s):
    if i == 5:
        img = fr.image
        print("TYPE", type(img), [a for a in dir(img) if not a.startswith("__")])
        a = img.asarray()
        print("ARR", a.shape, a.dtype, getattr(img, "color_format", None))
        break
s.stop()

import sys, time; sys.path.append("/home/ubuntu/voyager-sdk")
from axelera.app import create_inference_stream
s = create_inference_stream(network="yolo26spose-coco-onnx", sources=["usb:2:640x480@30","usb:0:640x480@30","usb:4:640x480@30"], aipu_cores=4)
for i, fr in enumerate(s):
    if i > 300 and i % 30 == 0:
        print("T", fr.stream_id, fr.src_timestamp, fr.sink_timestamp, time.time_ns(), time.monotonic_ns(), time.clock_gettime_ns(time.CLOCK_REALTIME), flush=True)
    if i > 600: break
s.stop()

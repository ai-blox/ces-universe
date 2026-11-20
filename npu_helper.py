"""RK3588 NPU helper process (rknn-toolkit-lite2), one per camera, hosting several models.

Why a separate process: inside the busy main process (inference loop, GIL) an rknnlite call took
~46 ms; in its own process the same call takes ~5-9 ms.

Expected layout of model_dir (hand_models/ on the device):
    hand_fp16.rknn, smile_fp16.rknn       models (built with tools/rknn)
    lib/librknnrt.so                       Rockchip runtime (rknnlite only looks in /usr/lib otherwise)
    pylib/rknnlite, pylib/ruamel           rknn-toolkit-lite2 + deps (pip install --target pylib)

Protocol on stdin/stdout: request = 1 byte model index + uint8 input bytes; response = float32 outputs
concatenated. The helper ignores SIGINT and exits when stdin closes.
"""
import os
import subprocess
import sys
import threading
import time

import numpy as np

# name -> (rknn file, input shape HWC uint8, number of float32 outputs)
MODELS = {
    "hand": ("hand_fp16.rknn", (224, 224, 3), 128),   # landmarks 63, score 1, handedness 1, world 63
    "smile": ("smile_fp16.rknn", (64, 64, 1), 8),      # FER+ logits
}
ORDER = list(MODELS)


def _read_exact(f, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = f.read(n - len(buf))
        if not chunk:
            raise EOFError("NPU helper exited")
        buf += chunk
    return bytes(buf)


class NpuHelper:
    def __init__(self, model_dir, core=None, models=("hand",)):
        self.models = [m for m in models]
        self.lock = threading.Lock()
        self.stats = {m: [0, 0.0] for m in self.models}  # calls, seconds (round trip)
        self.proc = subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), os.path.abspath(model_dir),
             str(-1 if core is None else core), ",".join(self.models)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        if self.proc.stdout.read(2) != b"OK":
            self.proc.kill()
            raise RuntimeError("NPU helper failed to start (see stderr)")

    def infer(self, name, x_u8):
        _file, shape, nout = MODELS[name]
        x = np.ascontiguousarray(x_u8, np.uint8)
        assert x.size == shape[0] * shape[1] * shape[2], (name, x.shape)
        t = time.perf_counter()
        with self.lock:
            self.proc.stdin.write(bytes([ORDER.index(name)]) + x.tobytes())
            buf = _read_exact(self.proc.stdout, nout * 4)
        st = self.stats[name]
        st[0] += 1
        st[1] += time.perf_counter() - t
        return np.frombuffer(buf, np.float32)

    def close(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            try:
                self.proc.wait(timeout=3)
            except Exception:
                self.proc.kill()


def _serve(model_dir, core, names):
    import signal
    import warnings
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    out = os.fdopen(os.dup(1), "wb", buffering=0)
    os.dup2(2, 1)  # the RKNN runtime logs to stdout; keep the protocol channel clean
    inp = sys.stdin.buffer
    sys.path.insert(0, os.path.join(model_dir, "pylib"))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # pkg_resources deprecation inside rknnlite
        from rknnlite.api import RKNNLite
        import rknnlite.api.rknn_runtime as rt
    lib = os.path.join(model_dir, "lib", "librknnrt.so")
    rt.RKNNRuntime._get_rknn_api_lib_path = lambda self, *a, **k: lib
    masks = [RKNNLite.NPU_CORE_0, RKNNLite.NPU_CORE_1, RKNNLite.NPU_CORE_2]
    mask = RKNNLite.NPU_CORE_AUTO if core < 0 else masks[core % 3]
    runners = {}
    for name in names:
        r = RKNNLite(verbose=False)
        if r.load_rknn(os.path.join(model_dir, MODELS[name][0])) != 0 or r.init_runtime(core_mask=mask) != 0:
            sys.exit(1)
        runners[name] = r
    out.write(b"OK")
    while True:
        try:
            name = ORDER[_read_exact(inp, 1)[0]]
            h, w, c = MODELS[name][1]
            x = np.frombuffer(_read_exact(inp, h * w * c), np.uint8).reshape(1, h, w, c)
        except EOFError:
            break
        o = runners[name].inference(inputs=[x], data_format=["nhwc"])
        out.write(np.concatenate([np.asarray(a, np.float32).reshape(-1) for a in o]).tobytes())
    for r in runners.values():
        r.release()


if __name__ == "__main__":
    _serve(sys.argv[1], int(sys.argv[2]), sys.argv[3].split(","))

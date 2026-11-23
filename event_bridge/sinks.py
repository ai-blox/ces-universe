"""Where the motor positions go.

    simulator   motor-simulator server (POST /api/state)    <- used for now
    print       one line per tick on stdout (dry run)
    motors      real motors over CAN: not implemented yet (will use ../motor/limited_motor.py)
"""
import json
import urllib.request


def _post(url, body, timeout=2.0):
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.load(r)


def load_layout(path=None, simulator_url=None):
    """Motor list: from a motors.json file, or from the simulator's /api/config."""
    if path:
        with open(path) as f:
            cfg = json.load(f)
    else:
        with urllib.request.urlopen(simulator_url.rstrip("/") + "/api/config", timeout=5) as r:
            cfg = json.load(r)
    return cfg["motors"]


class SimulatorSink:
    def __init__(self, url):
        self.url = url.rstrip("/")
        self.errors = 0

    def send(self, positions):
        try:
            res = _post(self.url + "/api/state", {"positions": positions})
            self.errors = 0
            if res.get("errors"):
                print(f"[simulator] {res['errors'][:3]}", flush=True)
        except OSError as e:
            self.errors += 1
            if self.errors in (1, 50) or self.errors % 500 == 0:
                print(f"[simulator unreachable at {self.url}: {e}]", flush=True)


class PrintSink:
    def send(self, positions):
        print(" ".join(f"{k}={v:.0f}" for k, v in positions.items()), flush=True)


class MotorSink:
    def __init__(self, *_a, **_k):
        raise NotImplementedError("real motors are not wired yet: use sink 'simulator' or 'print'")


def make_sink(cfg):
    s = cfg["sink"]
    if s["type"] == "simulator":
        return SimulatorSink(s.get("url", "http://127.0.0.1:8000"))
    if s["type"] == "print":
        return PrintSink()
    if s["type"] == "motors":
        return MotorSink(s)
    raise ValueError(f"unknown sink {s['type']!r}")

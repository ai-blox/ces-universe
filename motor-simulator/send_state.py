#!/usr/bin/env python3
"""Send motor positions to the simulator (standard library only). Also usable as a module.

    python3 send_state.py L0@45=120 L1@22.5=50 can1:3=200     # set some motors (mm)
    python3 send_state.py --all 150                            # every motor
    python3 send_state.py --layer 1=250                        # every motor of layer 1
    python3 send_state.py --wave 10                            # demo: 10 s travelling wave at 20 Hz
    python3 send_state.py --get                                # print the current state

    from send_state import Simulator
    sim = Simulator("http://127.0.0.1:8000")
    sim.set({"L0@45": 120})
"""
import argparse
import json
import math
import time
import urllib.request


class Simulator:
    def __init__(self, url="http://127.0.0.1:8000"):
        self.url = url.rstrip("/")

    def _req(self, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:   # 400 still carries a JSON reply
            return json.load(e)

    def config(self):
        return self._req("/api/config")

    def state(self):
        return self._req("/api/state")

    def set(self, positions=None, all=None, layers=None):
        body = {}
        if positions:
            body["positions"] = positions
        if all is not None:
            body["all"] = all
        if layers:
            body["layers"] = layers
        return self._req("/api/state", body)

    def reset(self):
        return self._req("/api/reset", {})


def wave(sim, seconds, rate=20.0):
    motors = sim.config()["motors"]
    t0 = time.time()
    while (t := time.time() - t0) < seconds:
        pos = {}
        for m in motors:
            lo, hi = m["min_length_mm"], m["max_length_mm"]
            pos[m["id"]] = (lo + hi) / 2 + (hi - lo) / 2 * 0.95 * math.sin(
                t * 1.6 - m["radius_mm"] / 90 + math.radians(m["angle_deg"]))
        sim.set(pos)
        time.sleep(1 / rate)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("assign", nargs="*", help="address=mm, address = L<layer>@<angle> or <bus>:<can_id>")
    ap.add_argument("--url", default="http://127.0.0.1:8000")
    ap.add_argument("--all", type=float)
    ap.add_argument("--layer", action="append", default=[], help="layer=mm")
    ap.add_argument("--wave", type=float, metavar="SECONDS")
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--get", action="store_true")
    args = ap.parse_args()
    sim = Simulator(args.url)
    if args.get:
        print(json.dumps(sim.state(), indent=1))
        return
    if args.reset:
        print(sim.reset())
        return
    if args.wave:
        wave(sim, args.wave)
        return
    positions = dict(a.rsplit("=", 1) for a in args.assign)
    layers = dict(a.split("=", 1) for a in args.layer)
    print(json.dumps(sim.set(positions or None, args.all, layers or None)))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Hand open/close monitor for the PC. Reads the device's /meta event stream and prints, for each
detected hand, how open it is (0% = fist, 100% = flat open hand) plus per-finger values.

    python3 hand_open.py                      # device at 192.168.7.137:8080
    python3 hand_open.py --url http://HOST:8080 --rate 5 --cams 0,1

Only the Python standard library is used.

Openness per finger comes from how much it bends: the angles between consecutive bones
(wrist/MCP -> PIP -> DIP -> tip), using the 3D landmarks. A straight finger bends ~0 deg, a finger
curled into a fist ~200+ deg. The hand value is the average of index..pinky (thumb shown, but
not counted: it stays fairly straight in many fists).
"""
import argparse
import json
import math
import sys
import time
import urllib.request

FINGERS = {
    "thumb": ["thumb_cmc", "thumb_mcp", "thumb_ip", "thumb_tip"],
    "index": ["index_finger_mcp", "index_finger_pip", "index_finger_dip", "index_finger_tip"],
    "middle": ["middle_finger_mcp", "middle_finger_pip", "middle_finger_dip", "middle_finger_tip"],
    "ring": ["ring_finger_mcp", "ring_finger_pip", "ring_finger_dip", "ring_finger_tip"],
    "pinky": ["pinky_mcp", "pinky_pip", "pinky_dip", "pinky_tip"],
}
# total bend (deg) that counts as fully closed, per finger
CLOSED_BEND = {"thumb": 90.0, "index": 200.0, "middle": 200.0, "ring": 200.0, "pinky": 200.0}
WEIGHTS = {"thumb": 0.0, "index": 1.0, "middle": 1.0, "ring": 1.0, "pinky": 1.0}


def _vec(a, b):
    return (b["x"] - a["x"], b["y"] - a["y"], b.get("z", 0.0) - a.get("z", 0.0))


def _angle(u, v):
    nu, nv = math.sqrt(sum(c * c for c in u)), math.sqrt(sum(c * c for c in v))
    if nu < 1e-6 or nv < 1e-6:
        return 0.0
    cos = sum(a * b for a, b in zip(u, v)) / (nu * nv)
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def openness(kp):
    """kp: hand keypoints dict -> (overall 0..1, {finger: 0..1})."""
    per = {}
    for name, chain in FINGERS.items():
        pts = [kp["wrist"]] + [kp[n] for n in chain]
        if name == "thumb":
            pts = pts[1:]  # cmc -> mcp -> ip -> tip
        bones = [_vec(a, b) for a, b in zip(pts, pts[1:])]
        bend = sum(_angle(u, v) for u, v in zip(bones, bones[1:]))
        per[name] = max(0.0, min(1.0, 1.0 - bend / CLOSED_BEND[name]))
    total = sum(WEIGHTS[f] * v for f, v in per.items()) / sum(WEIGHTS.values())
    return total, per


def facing(kp, min_spread, max_spread, min_palm):
    """Is the palm (or back of the hand) turned toward the camera, so the fingers can be told apart?

    2D measure: knuckle width (index MCP -> pinky MCP) / palm length (wrist -> middle MCP).
    Facing the camera, open or closed: ~0.55-0.9. Side-on (edge of the hand toward the camera):
    ~0.15-0.3, fingers overlap. Pointing at the camera: palm length collapses -> ratio large.
    (The model's z values are too flat to use the 3D palm normal.)
    Returns (ok, reason, ratio, palm_px)."""
    w, i, mi, pi = kp["wrist"], kp["index_finger_mcp"], kp["middle_finger_mcp"], kp["pinky_mcp"]
    spread = math.hypot(i["x"] - pi["x"], i["y"] - pi["y"])
    palm = math.hypot(w["x"] - mi["x"], w["y"] - mi["y"])
    ratio = spread / max(palm, 1e-6)
    if palm < min_palm:
        return False, "too small", ratio, palm
    if ratio < min_spread:
        return False, "side-on", ratio, palm
    if ratio > max_spread:
        return False, "pointing at camera", ratio, palm
    return True, "facing", ratio, palm


def events(url):
    while True:
        try:
            with urllib.request.urlopen(url + "/meta", timeout=10) as r:
                for line in r:
                    if line.startswith(b"data: "):
                        yield json.loads(line[6:])
        except (OSError, ValueError) as e:
            print(f"[connection: {e}; retrying]", file=sys.stderr)
            time.sleep(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://192.168.7.137:8080")
    ap.add_argument("--rate", type=float, default=5.0, help="max lines per second per hand")
    ap.add_argument("--cams", default="", help="comma list of stream ids (default all)")
    ap.add_argument("--open", type=float, default=0.6, help="above -> OPEN")
    ap.add_argument("--closed", type=float, default=0.3, help="below -> CLOSED")
    ap.add_argument("--min-spread", type=float, default=0.45, help="knuckle width / palm length below -> side-on")
    ap.add_argument("--max-spread", type=float, default=1.4, help="... above -> pointing at the camera")
    ap.add_argument("--min-palm", type=float, default=15, help="min palm length in pixels")
    ap.add_argument("--min-score", type=float, default=0.5, help="min hand-model score")
    ap.add_argument("--show-all", action="store_true", help="also print values for hands not facing the camera")
    ap.add_argument("--smooth", type=float, default=0.3, help="EMA factor 0..1 (0 = none)")
    args = ap.parse_args()
    cams = {int(c) for c in args.cams.split(",") if c != ""}

    ema, last_print, state = {}, {}, {}
    seen_hand = {}  # stream_id -> bool, to print "no hand" once
    for m in events(args.url):
        sid = m["stream_id"]
        if cams and sid not in cams:
            continue
        now = time.time()
        found = False
        for p in m.get("persons", []):
            for side, h in (p.get("hands") or {}).items():
                found = True
                key = (sid, p.get("id"), side)
                was_ok = state.get(key) not in (None, "IGNORED")
                hyst = 0.07 if was_ok else 0.0   # leave the "facing" state only below min_spread - 0.07
                ok, why, ratio, palm = facing(h["keypoints"], args.min_spread - hyst, args.max_spread + hyst,
                                              args.min_palm)
                if ok and h.get("score", 1.0) < args.min_score:
                    ok, why = False, "low score"
                if not ok and not args.show_all:
                    ema.pop(key, None)
                    st = "IGNORED"
                    if st != state.get(key) or now - last_print.get(key, 0) >= 1.0:
                        last_print[key] = now
                        print(f"cam{sid} person{p.get('id')} {side:5s} -- {why} (spread {ratio:.2f}, "
                              f"palm {palm:.0f}px), not evaluated", flush=True)
                    state[key] = st
                    continue
                val, per = openness(h["keypoints"])
                v = ema[key] = val if key not in ema else args.smooth * ema[key] + (1 - args.smooth) * val
                st = "OPEN" if v >= args.open else "CLOSED" if v <= args.closed else "PARTIAL"
                changed = st != state.get(key)
                state[key] = st
                if changed or now - last_print.get(key, 0) >= 1.0 / args.rate:
                    last_print[key] = now
                    bar = "#" * round(v * 20)
                    fingers = " ".join(f"{f[:2]}{round(x * 100):3d}" for f, x in per.items())
                    print(f"cam{sid} person{p.get('id')} {side:5s} [{bar:<20s}] {v * 100:3.0f}% "
                          f"{st:7s} | {fingers} | spread {ratio:.2f}{'' if ok else ' (' + why + ')'}", flush=True)
        if found != seen_hand.get(sid):
            seen_hand[sid] = found
            if not found:
                print(f"cam{sid}: no hand", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

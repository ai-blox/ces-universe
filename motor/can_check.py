#!/usr/bin/env python3
"""can_check: measure CAN reply loss per motor (read-only, nothing moves, nothing written).

Sends N addressed 0x9A status reads to each motor, ONE try each (no retry), and reports:
  - lost replies (%), the longest run of consecutive losses (= outage length)
  - reply latency (median / max)
  - frames on the bus from anything else (other IDs, broadcasts, late replies)

Use it to compare setups: one motor connected vs several, motors idle vs another
program moving one, different termination. A healthy bus shows 0 lost.

Usage:  python3 can_check.py --ids 2 26 [--port can0] [-n 1000] [--timeout 0.05] [--gap 10]
"""
import argparse
import select
import socket
import struct
import time

FMT = "=IB3x8s"


def measure(port, ids, n=1000, timeout=0.05, gap_ms=0.0):
    """Run the check and return {"stats": {id: {...}}, "other": {can_id: count}, "duration": s}.
    Per motor: lost, max_run, lat (list of s), outages (lengths of loss runs). Read-only."""
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((port,))             # no filter: we want to see every frame on the bus

    stats = {i: {"lost": 0, "run": 0, "max_run": 0, "lat": [], "outages": []} for i in ids}
    other = {}                  # can_id -> count of unexpected frames
    t_start = time.time()
    try:
        for k in range(n):
            for mid in ids:
                st = stats[mid]
                while select.select([s], [], [], 0)[0]:          # drain, count leftovers
                    cid = struct.unpack(FMT, s.recv(16))[0] & socket.CAN_SFF_MASK
                    other[cid] = other.get(cid, 0) + 1
                t0 = time.time()
                s.send(struct.pack(FMT, 0x140 + mid, 8, bytes([0x9A]) + bytes(7)))
                got = False
                while (left := t0 + timeout - time.time()) > 0:
                    if not select.select([s], [], [], left)[0]:
                        break
                    cid, _, data = struct.unpack(FMT, s.recv(16))
                    cid &= socket.CAN_SFF_MASK
                    if cid == 0x240 + mid and data[0] == 0x9A:
                        got = True
                        break
                    if cid != 0x140 + mid:                          # own TX echo is not "other"
                        other[cid] = other.get(cid, 0) + 1
                if got:
                    st["lat"].append(time.time() - t0)
                    if st["run"]:
                        st["outages"].append(st["run"])
                    st["run"] = 0
                else:
                    st["lost"] += 1
                    st["run"] += 1
                    st["max_run"] = max(st["max_run"], st["run"])
                if gap_ms:
                    time.sleep(gap_ms / 1000)
    finally:
        s.close()
    for st in stats.values():
        if st["run"]:
            st["outages"].append(st["run"])
            st["run"] = 0
    return {"stats": stats, "other": other, "duration": time.time() - t_start}


def report(res, n, timeout=0.05, gap_ms=0.0, indent=""):
    """Print the result of measure()."""
    print(f"{indent}{n} reads per motor in {res['duration']:.1f} s, timeout {timeout * 1000:.0f} ms, "
          f"gap {gap_ms:g} ms, one try each")
    for mid, st in res["stats"].items():
        lat = sorted(st["lat"])
        med = f"{lat[len(lat) // 2] * 1000:.2f}" if lat else "-"
        mx = f"{lat[-1] * 1000:.2f}" if lat else "-"
        bursts = sum(1 for r in st["outages"] if r > 1)
        print(f"{indent}motor {mid:2d}: lost {st['lost']}/{n} ({100 * st['lost'] / n:.2f} %), "
              f"longest outage {st['max_run']} in a row, {bursts} bursts of 2+, "
              f"latency median {med} ms max {mx} ms")
    other = res["other"]
    if other:
        print(f"{indent}other frames seen: " + ", ".join(f"0x{c:03X} x{k}" for c, k in sorted(other.items())))
    else:
        print(f"{indent}other frames seen: none")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0")
    ap.add_argument("--ids", type=int, nargs="+", required=True, metavar="ID")
    ap.add_argument("-n", type=int, default=1000, help="reads per motor (default 1000)")
    ap.add_argument("--timeout", type=float, default=0.05, help="reply timeout in s (default 0.05)")
    ap.add_argument("--gap", type=float, default=0.0,
                    help="pause in ms between reads (default 0): if loss drops with a gap, "
                         "the adapter/host is overloaded rather than the wiring")
    a = ap.parse_args()
    res = measure(a.port, a.ids, a.n, a.timeout, a.gap)
    report(res, a.n, a.timeout, a.gap)


if __name__ == "__main__":
    main()

import json, time, threading, statistics as st, urllib.request, sys
H = "http://192.168.7.137:8080"
def offset():
    best = None
    for _ in range(20):
        t0 = time.time(); d = json.load(urllib.request.urlopen(H + "/time")); t1 = time.time()
        rtt = t1 - t0; off = d["t"] - (t0 + t1) / 2
        if best is None or rtt < best[0]: best = (rtt, off)
    return best
rtt, off = offset(); print(f"clock offset dev-pc {off*1000:.1f} ms (rtt {rtt*1000:.1f} ms)")
res = {}
def run(sid, dur):
    r = urllib.request.urlopen(f"{H}/stream/{sid}", timeout=10); buf = b""; out = []; end = time.time() + dur
    for line in r:
        if not line.startswith(b"data: "): continue
        now = time.time() + off  # device clock
        j = json.loads(line[6:]); t = j["t"]
        out.append((t["sink"]-t["src"], t["loop"]-t["sink"], t["enc_start"]-t["loop"], t["enc"]-t["enc_start"], t["sent"]-t["enc"], now-t["sent"], now-t["src"], len(line)))
        if time.time() > end: break
    res[sid] = out
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 15
n = int(sys.argv[2]) if len(sys.argv) > 2 else 3
th = [threading.Thread(target=run, args=(i, dur)) for i in range(n)]
[t.start() for t in th]; [t.join() for t in th]
names = ["pipeline src->sink", "py queue sink->loop", "wake encoder", "convert+jpeg", "wait->send", "network+recv", "TOTAL src->pc", "msg bytes"]
for sid, out in res.items():
    out = out[30:]
    print(f"stream {sid}: {len(out)} frames, {len(out)/dur:.1f} fps")
    for k, nm in enumerate(names):
        col = [o[k] for o in out]
        if k == 7: print(f"   {nm:22s} {st.median(col)/1024:.0f} KiB"); continue
        print(f"   {nm:22s} median {st.median(col)*1000:6.1f} ms  p90 {sorted(col)[int(len(col)*.9)]*1000:6.1f} ms")

"""Where the motor positions go.

    simulator   motor-simulator server (POST /api/state)    <- used for now
    print       one line per tick on stdout (dry run)
    motors      real RMD motors over CAN (../motor/rmd.py), limits from ../motor/motor_limits.json
    both        simulator (full layout) + the real motors (their own layout, matched by motor id)
"""
import json
import os
import sys
import time
import urllib.request

MOTOR_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "motor")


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
    """Real motors. A layout motor's height min..max_length_mm maps linearly onto its
    lower..upper limit (deg) from motor_limits.json. Each send() is one 0xA4 position command per
    motor (no waiting).

    Smooth tracking: the motors' position acceleration is 60000 dps/s, so sending "where it should
    be now" at full speed every tick makes the motor jump there and stop -> 20 Hz stop-and-go
    (shaking). Instead each command aims `lead_s` AHEAD along the current velocity, at a speed equal
    to that velocity corrected by the tracking error (closed in `lead_s`). The motor's position is
    estimated from the commands sent (it follows them nearly instantly). So the motor moves
    continuously and only really stops when the target stops. Speed capped at max_speed_mm_s.

    Safety: a motor without limits, or whose angle is outside its limits at start, is not driven.
    Every `check_s` the angle is read; a motor found past a limit by more than GUARD_DEG is stopped
    and dropped. close() stops every motor (safe_stop)."""

    GUARD_DEG = 5.0

    def __init__(self, s, motors):
        sys.path.insert(0, MOTOR_DIR)
        from rmd import RMDMotor
        self.RMDMotor = RMDMotor
        limits_path = s.get("limits") or os.path.join(MOTOR_DIR, "motor_limits.json")
        with open(limits_path) as f:
            limits = json.load(f)["motors"]
        self.max_speed_mm_s = float(s.get("max_speed_mm_s", 250))
        self.check_s = float(s.get("check_s", 1.0))
        self.lead_s = float(s.get("lead_s", 0.15))
        self.min_dps = float(s.get("min_dps", 5))
        self.smooth_s = float(s.get("smooth_s", 0.15))        # target low-pass (detection jitter)
        self.deadband_mm = float(s.get("deadband_mm", 1.0))
        self.buses = {}
        self.drive = {}          # layout id -> dict(m, lower, upper, mm0, mm1, dps, last, errors)
        for m in motors:
            bus, cid = m.get("bus", "can0"), int(m["can_id"])
            lim = limits.get(str(cid))
            if not lim:
                print(f"[motors] {m['id']} (CAN {bus}/{cid}): NO LIMITS in {limits_path} -> not driven "
                      f"(run motor/init_motor.py --id {cid} --auto first)", flush=True)
                continue
            if bus not in self.buses:
                self.buses[bus] = RMDMotor(bus, timeout=float(s.get("timeout_s", 0.02)))
            mot = RMDMotor.__new__(RMDMotor)        # one socket per bus, shared by its motors
            mot.id, mot.can, mot.ser = cid, self.buses[bus].can, None
            lower, upper = float(lim["lower_deg"]), float(lim["upper_deg"])
            try:
                a = mot.read_multi_turn_angle()
            except (TimeoutError, IOError) as e:
                print(f"[motors] {m['id']} (CAN {cid}): no answer ({e}) -> not driven", flush=True)
                continue
            if not lower - self.GUARD_DEG <= a <= upper + self.GUARD_DEG:
                print(f"[motors] {m['id']} (CAN {cid}): angle {a:.2f} outside limits {lower:.2f}..{upper:.2f} "
                      f"-> not driven (re-home it)", flush=True)
                continue
            mm0, mm1 = float(m["min_length_mm"]), float(m["max_length_mm"])
            deg_per_mm = (upper - lower) / (mm1 - mm0)
            d = dict(m=mot, lower=lower, upper=upper, mm0=mm0, mm1=mm1, deg_per_mm=deg_per_mm,
                     dps=max(1, min(65535, round(self.max_speed_mm_s * deg_per_mm))),
                     last=None, errors=0, angle=a, checked=time.time(),
                     want=a, est=a, cmd=a, spd=0.0, t=None, db=self.deadband_mm * deg_per_mm)
            self.drive[m["id"]] = d
            print(f"[motors] {m['id']} = CAN {bus}/{cid}: {lower:.2f}..{upper:.2f} deg, now {a:.2f} deg "
                  f"({self._mm(d, a):.0f} mm), max {d['dps']} dps", flush=True)
        if not self.drive:
            raise SystemExit("[motors] no motor can be driven")

    def _mm(self, d, deg):
        return d["mm0"] + (deg - d["lower"]) / d["deg_per_mm"]

    def initial_positions(self):
        """Current heights (mm), so the bridge starts from where the motors really are."""
        return {mid: min(max(self._mm(d, d["angle"]), d["mm0"]), d["mm1"]) for mid, d in self.drive.items()}

    def _drop(self, mid, why):
        d = self.drive.pop(mid)
        ok = d["m"].safe_stop()
        print(f"[motors] {mid} (CAN {d['m'].id}): {why} -> stopped{'' if ok else ' (NOT confirmed!)'}, "
              f"no longer driven", flush=True)

    def send(self, positions):
        now = time.time()
        for mid, mm in positions.items():
            d = self.drive.get(mid)
            if d is None:
                continue
            deg = d["lower"] + (min(max(mm, d["mm0"]), d["mm1"]) - d["mm0"]) * d["deg_per_mm"]
            deg = min(max(deg, d["lower"]), d["upper"])
            dt = now - d["t"] if d["t"] else 0.0
            d["t"] = now
            # where the motor should be now (est): it ran toward the last cmd at the last speed
            if dt > 0:
                step = d["spd"] * dt
                d["est"] += min(max(d["cmd"] - d["est"], -step), step)
            if 0 < dt < 0.3:
                k = dt / (self.smooth_s + dt) if self.smooth_s > 0 else 1.0
                deg = d["want"] + k * (deg - d["want"])               # smoothed target
                v = (deg - d["want"]) / dt                            # its velocity, deg/s
            else:
                v = 0.0
            d["want"] = deg
            err = deg - d["est"]
            db = d["db"]
            if abs(v) * self.lead_s < db and abs(err) < db and abs(d["cmd"] - deg) < db:
                continue                                              # (almost) still and close: no tiny moves
            cmd = round(min(max(deg + v * self.lead_s, d["lower"]), d["upper"]), 2)
            spd = abs(v + err / self.lead_s)       # behind -> faster, ahead -> slower (signed!)
            spd = int(min(max(spd, self.min_dps), d["dps"]))
            try:
                if (cmd, spd) != d["last"]:
                    d["m"].move_absolute(cmd, spd)
                    d["last"] = (cmd, spd)
                d["cmd"], d["spd"] = cmd, spd
                if now - d["checked"] >= self.check_s:
                    d["angle"], d["checked"] = d["m"].read_multi_turn_angle(), now
                    if not d["lower"] - self.GUARD_DEG <= d["angle"] <= d["upper"] + self.GUARD_DEG:
                        self._drop(mid, f"angle {d['angle']:.2f} outside limits")
                        continue
                d["errors"] = 0
            except (TimeoutError, IOError) as e:
                d["errors"] += 1
                d["last"] = None                       # resend next tick
                if d["errors"] in (1, 10) or d["errors"] % 100 == 0:
                    print(f"[motors] {mid} (CAN {d['m'].id}): {e} (x{d['errors']})", flush=True)

    def close(self):
        for mid, d in list(self.drive.items()):
            ok = d["m"].safe_stop()
            print(f"[motors] {mid} (CAN {d['m'].id}) stop {'ok' if ok else 'NOT confirmed!'}", flush=True)
        for b in self.buses.values():
            b.close()


class TeeSink:
    def __init__(self, sinks):
        self.sinks = sinks

    def initial_positions(self):
        out = {}
        for s in self.sinks:
            if hasattr(s, "initial_positions"):
                out.update(s.initial_positions())
        return out

    def send(self, positions):
        for s in self.sinks:
            s.send(positions)

    def close(self):
        for s in self.sinks:
            if hasattr(s, "close"):
                s.close()


def make_sink(cfg, motors=None):
    s = cfg["sink"]
    if s["type"] == "both":
        # the bridge runs the simulator's full layout; the real motors use their own layout file,
        # whose ids (e.g. L0@0) say which simulated sphere each real motor follows
        m = dict(s["motors"], type="motors")
        lay = m.get("layout")
        if not lay:
            raise SystemExit("sink both: config 'motors' needs a 'layout'")
        if not os.path.isabs(lay):
            lay = os.path.join(os.path.dirname(os.path.abspath(__file__)), lay)
        real = load_layout(lay)
        ids = {x["id"] for x in motors}
        missing = [x["id"] for x in real if x["id"] not in ids]
        if missing:
            raise SystemExit(f"sink both: {missing} from {lay} are not in the simulator layout")
        return TeeSink([SimulatorSink(s.get("url", "http://127.0.0.1:8000")), MotorSink(m, real)])
    if s["type"] == "simulator":
        return SimulatorSink(s.get("url", "http://127.0.0.1:8000"))
    if s["type"] == "print":
        return PrintSink()
    if s["type"] == "motors":
        return MotorSink(s, motors)
    raise ValueError(f"unknown sink {s['type']!r}")

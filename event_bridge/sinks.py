"""Where the motor positions go.

    simulator   motor-simulator server (POST /api/state)    <- used for now
    print       one line per tick on stdout (dry run)
    motors      real RMD motors over CAN (../motor/rmd.py), limits from ../motor/motor_limits.json
    both        simulator (full layout) + the real motors (their own layout, matched by motor id)
"""
import collections
import json
import math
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


def apply_layer_lengths(motors, lengths):
    """Travel of each ring (config "layer_length_mm", {"<layer>": mm}): max_length_mm = min_length_mm
    + that length, so no effect, rule or sink can ask a motor to go further. Layers not listed keep
    the layout's value. Returns the motors (changed in place)."""
    for m in motors:
        L = (lengths or {}).get(str(m["layer"]))
        if L is not None:
            m["max_length_mm"] = float(m.get("min_length_mm", 0.0)) + float(L)
    return motors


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
    """Real motors. Height mm above min_length_mm -> lower_deg (from motor_limits.json) + mm x
    deg_per_mm (360 / (cm_per_turn x 10), default 4 cm per turn = 9 deg/mm), capped at
    max_length_mm (= the ring length, see apply_layer_lengths) and at upper_deg. So a motor never
    travels more than its ring length. Each send() is one 0xA4 position command per motor, all
    sent at once on every bus (rmd.can_batch).

    Smooth tracking: the motors' position acceleration is 60000 dps/s, so sending "where it should
    be now" at full speed every tick makes the motor jump there and stop -> 20 Hz stop-and-go
    (shaking). Instead each command aims `lead_s` AHEAD along the current velocity, at a speed equal
    to that velocity corrected by the tracking error (closed in `lead_s`). The motor's position is
    estimated from the commands sent (it follows them nearly instantly). So the motor moves
    continuously and only really stops when the target stops. Speed capped at max_speed_mm_s.

    Safety (every move goes through ../motor/limited_motor.py LimitedMotor):
    - Only motors whose bus is in `buses` (config, default ["can0"]) AND whose CAN id has complete
      limits in THAT bus's limits file are touched (../motor/init_motor.limits_file: can0 ->
      motor_limits.json, canN -> motor_limits_canN.json; IDs repeat from bus to bus; config
      "limits" overrides the can0 file only). For any other place no CAN frame is ever sent (no
      motor object is even created). A (bus, id) listed on two places is not driven.
    - Each driven motor gets a LimitedMotor with lower = lower_deg and upper = min(upper_deg,
      lower + ring length): every command is clamped to that range by LimitedMotor.clamp before it
      is sent, so an order above the limit aims for the limit only.
    - A motor that does not answer at start is not driven. Every `check_s` the angle is read.
      A motor found past a limit by more than GUARD_DEG (overshoot at high speed, a push) but by
      at most `recover_deg` (config, default 360) is RECOVERED: it is sent back to the nearest limit
      at `recover_dps` (default 360), its angle is read every tick until it is inside again, then
      normal tracking resumes (same at start). Further out than recover_deg (multi-turn counter
      jump, wrong limits) the position can't be trusted: the motor is stopped and dropped, as is
      one that is not back inside after the time the recovery should take + 5 s.
      close() stops every motor (safe_stop).
    - Clamping the TARGET is not enough: the motor follows its own speed profile and, when a new
      target arrives while it runs fast, it can only brake at its position deceleration (DEC_POS,
      read at start: 5000 dps/s on some motors, and a loaded motor can't really follow 60000).
      At 4500 dps that is 170..2000 deg of braking: far more than the bottom margin, so it ran
      past the lower limit. So the commanded speed is capped at sqrt(2 x brake x distance left to
      the end it is heading for), brake = min(config brake_dps_s (default 8000), DEC_POS / 2):
      the motor can always stop before the limit, it slows down near both ends.
      The estimated position is NOT reset from the angle reads (that made the speed jump 4x/s:
      wobble); it only follows the commands.
    - Deadband (deadband_mm): no command while the target is (almost) still (slower than still_mm_s,
      default 3, for still_hold_s, default 1) and within deadband_mm. A slow steady move (breathe)
      is tracked every tick: before, it waited for deadband_mm of travel and then caught up =
      stop-and-go; and without still_hold_s the slow top / bottom of each breath (the outer ring's
      whole breath is ~ +-10 mm) stopped the motor there, then it caught up with a jerk.
    - Non-finite targets (NaN / inf from an effect) are ignored."""

    GUARD_DEG = 5.0

    def __init__(self, s, motors):
        sys.path.insert(0, MOTOR_DIR)
        from rmd import RMDMotor, can_batch
        from limited_motor import LimitedMotor
        from init_motor import limits_file
        self.RMDMotor, self.can_batch = RMDMotor, can_batch
        limit_buses = list(s.get("buses", ["can0"]))
        limits = {}              # bus -> {str(id): entry}, from that bus's own file
        for bus in limit_buses:
            path = s.get("limits") if s.get("limits") and bus == "can0" else limits_file(bus)
            try:
                with open(path) as f:
                    limits[bus] = json.load(f)["motors"]
            except (OSError, ValueError, KeyError) as e:
                limits[bus] = {}
                print(f"[motors] bus {bus}: no limits read from {path} ({e}) -> its motors are not driven",
                      flush=True)
        cm_per_turn = float(s.get("cm_per_turn", 4.0))
        # what may be driven: in the limits file, on a limits bus, listed once
        uses = collections.Counter((m.get("bus", "can0"), int(m["can_id"])) for m in motors)
        no_lim, other_bus = [], []
        self.max_speed_mm_s = float(s.get("max_speed_mm_s", 250))
        self.check_s = float(s.get("check_s", 1.0))
        self.lead_s = float(s.get("lead_s", 0.15))
        self.min_dps = float(s.get("min_dps", 5))
        self.smooth_s = float(s.get("smooth_s", 0.15))        # target low-pass (detection jitter)
        self.deadband_mm = float(s.get("deadband_mm", 1.0))
        self.still_mm_s = float(s.get("still_mm_s", 3.0))     # slower target = "still" (deadband applies)
        self.still_hold_s = float(s.get("still_hold_s", 1.0))  # ... once it has been that slow this long
        self.recover_deg = float(s.get("recover_deg", 360.0))
        self.recover_dps = int(s.get("recover_dps", 360))
        self.brake_dps_s = float(s.get("brake_dps_s", 8000))
        self.timeout_s = float(s.get("timeout_s", 0.02))
        deg_per_mm = 360.0 / (cm_per_turn * 10.0)
        self.buses = {}
        self.drive = {}          # layout id -> dict(lm, m, lower, upper, top, mm0, mm1, dps, last, errors)
        bad_buses = set()
        for m in motors:
            bus, cid = m.get("bus", "can0"), int(m["can_id"])
            if bus not in limit_buses:
                other_bus.append(f"{m['id']}={bus}/{cid}")
                continue
            lim = limits[bus].get(str(cid))
            if not lim or "lower_deg" not in lim or "upper_deg" not in lim:
                no_lim.append(f"{m['id']}={bus}/{cid}")
                continue
            if uses[(bus, cid)] > 1:
                print(f"[motors] {m['id']}: {bus}/{cid} is on {uses[(bus, cid)]} places in the layout "
                      f"-> not driven (fix the layout with mapper.py)", flush=True)
                continue
            if bus in bad_buses:
                continue
            if bus not in self.buses:
                try:
                    self.buses[bus] = RMDMotor(bus, timeout=self.timeout_s)
                except OSError as e:
                    bad_buses.add(bus)
                    print(f"[motors] bus {bus}: cannot open ({e}) -> its motors are not driven", flush=True)
                    continue
            mot = RMDMotor.__new__(RMDMotor)        # one socket per bus, shared by its motors
            mot.id, mot.can, mot.ser = cid, self.buses[bus].can, None
            lower, upper = float(lim["lower_deg"]), float(lim["upper_deg"])
            try:
                a = mot.read_multi_turn_angle()
            except (TimeoutError, IOError) as e:
                print(f"[motors] {m['id']} (CAN {cid}): no answer ({e}) -> not driven", flush=True)
                continue
            out = self._outside(lower, upper, a)
            if out > self.recover_deg:
                print(f"[motors] {m['id']} (CAN {cid}): angle {a:.2f} is {out:.0f} deg outside limits "
                      f"{lower:.2f}..{upper:.2f} (> recover_deg {self.recover_deg:g}) -> not driven "
                      f"(re-home it)", flush=True)
                continue
            try:
                dec = float(mot.read_acceleration(RMDMotor.DEC_POS))
            except (TimeoutError, IOError) as e:
                print(f"[motors] {m['id']} (CAN {cid}): cannot read its deceleration ({e}) -> not driven",
                      flush=True)
                continue
            brake = max(100.0, min(self.brake_dps_s, dec / 2.0))
            mm0, mm1 = float(m["min_length_mm"]), float(m["max_length_mm"])
            if lower + (mm1 - mm0) * deg_per_mm > upper:
                cap = mm0 + (upper - lower) / deg_per_mm
                print(f"[motors] {m['id']} (CAN {cid}): {mm1 - mm0:.0f} mm needs "
                      f"{(mm1 - mm0) * deg_per_mm:.0f} deg but its limits give {upper - lower:.0f} deg "
                      f"-> capped at {cap - mm0:.0f} mm", flush=True)
                mm1 = cap
            # top = highest commanded angle (ring length); upper stays the safety guard, so a motor
            # that starts above its ring length is still driven (it is brought down into range)
            top = min(upper, lower + (mm1 - mm0) * deg_per_mm)
            # on the 0.01 deg grid of the motor command, inside the limits (so rounding never crosses them)
            lower, top = math.ceil(lower * 100) / 100, math.floor(top * 100) / 100
            lm = LimitedMotor(mot, lower, top, cm_per_turn)       # clamps every command to lower..top
            d = dict(lm=lm, m=mot, lower=lower, upper=upper, top=top, mm0=mm0, mm1=mm1, deg_per_mm=deg_per_mm,
                     dps=max(1, min(65535, round(self.max_speed_mm_s * deg_per_mm))),
                     last=None, errors=0, angle=a, checked=time.time(),
                     want=a, est=a, cmd=a, spd=0.0, t=None, db=self.deadband_mm * deg_per_mm,
                     still=self.still_mm_s * deg_per_mm, slow_t=None,
                     recover=None, brake=brake)
            self.drive[m["id"]] = d
            if out > self.GUARD_DEG:
                try:
                    self._start_recovery(m["id"], d, a, time.time())
                except (TimeoutError, IOError) as e:
                    print(f"[motors] {m['id']} (CAN {cid}): recovery command lost ({e}), retried on the "
                          f"next send", flush=True)
            print(f"[motors] {m['id']} = CAN {bus}/{cid}: 0..{mm1 - mm0:.0f} mm = {lower:.2f}..{top:.2f} deg "
                  f"(limits {lower:.2f}..{upper:.2f}), "
                  f"now {a:.2f} deg "
                  f"({self._mm(d, a):.0f} mm), max {d['dps']} dps, brakes at {brake:.0f} dps/s "
                  f"(motor dec {dec:.0f})", flush=True)
        if no_lim:
            print(f"[motors] {len(no_lim)} places without complete limits in their bus's limits file: "
                  f"never contacted (no CAN frame): {' '.join(no_lim)}", flush=True)
        if other_bus:
            print(f"[motors] {len(other_bus)} places on a bus other than {'/'.join(limit_buses)} "
                  f"(config motors.buses): never contacted: {' '.join(other_bus)}", flush=True)
        if not self.drive:
            raise SystemExit("[motors] no motor can be driven")

    @staticmethod
    def _outside(lower, upper, a):
        """How many deg the angle a is past the limits (0 inside)."""
        return max(lower - a, a - upper, 0.0)

    def _start_recovery(self, mid, d, a, now):
        """Send a motor that is past a limit (by <= recover_deg) back to the nearest end of its
        driven range, slowly. send() then reads it every tick until it is inside again."""
        tgt = round(min(max(a, d["lower"]), d["top"]), 2)
        d["lm"].go_abs(tgt, self.recover_dps, wait=False)          # clamped to lower..top
        d["recover"] = now + abs(tgt - a) / self.recover_dps * 1.5 + 5.0   # deadline
        d.update(angle=a, est=a, cmd=tgt, spd=float(self.recover_dps), want=tgt, last=None)
        print(f"[motors] {mid} (CAN {d['m'].id}): angle {a:.2f} past the limits "
              f"{d['lower']:.2f}..{d['upper']:.2f} -> recovering to {tgt:.2f} at {self.recover_dps} dps",
              flush=True)

    def _recovering(self, mid, d, now, a):
        """One tick of a recovery, a = the angle just read. True while it is still going on (no
        normal command then)."""
        d["angle"], d["checked"], d["est"] = a, now, a
        if self._outside(d["lower"], d["upper"], a) <= self.GUARD_DEG:
            d["recover"] = None
            d.update(want=a, cmd=a, spd=0.0, last=None, t=None)
            print(f"[motors] {mid} (CAN {d['m'].id}): recovered, at {a:.2f} deg, tracking again", flush=True)
            return False
        if now > d["recover"]:
            self._drop(mid, f"still outside the limits ({a:.2f} deg) after the recovery time")
        return True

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

    def _error(self, mid, d, e):
        d["errors"] += 1
        if d["errors"] in (1, 10) or d["errors"] % 100 == 0:
            print(f"[motors] {mid} (CAN {d['m'].id}): {e} (x{d['errors']})", flush=True)

    def send(self, positions):
        """One tick, batched (rmd.can_batch): all angle reads of every bus at once, then all
        commands at once. Waiting for each reply in turn took ~2.5 ms per motor: with 47 motors
        on two buses a tick took ~120 ms instead of 25 (the whole bridge then lagged)."""
        now = time.time()
        todo = {mid: (d, mm) for mid, mm in positions.items()
                if (d := self.drive.get(mid)) is not None and math.isfinite(mm)}
        # 1. safety reads: motors recovering (every tick) or due for their check_s check
        reads = [mid for mid, (d, _) in todo.items()
                 if d["recover"] is not None or now - d["checked"] >= self.check_s]
        got = self._batch([(todo[mid][0], self.RMDMotor.READ_MULTI_TURN) for mid in reads])
        for mid in reads:
            d = todo[mid][0]
            r = got[(d["m"].can, d["m"].id)]
            if r is None:
                self._error(mid, d, "no reply to the angle read")
                del todo[mid]
                continue
            a = self.RMDMotor.multi_turn_of(r)
            try:
                if d["recover"] is not None:
                    if self._recovering(mid, d, now, a):
                        del todo[mid]                         # still coming back (or dropped)
                    continue
                d["angle"], d["checked"] = a, now          # safety check only: est is NOT reset
                out = self._outside(d["lower"], d["upper"], a)
                if out > self.recover_deg:
                    self._drop(mid, f"angle {a:.2f} is {out:.0f} deg outside the limits "
                                    f"(> recover_deg {self.recover_deg:g}: position not trusted)")
                    del todo[mid]
                elif out > self.GUARD_DEG:
                    self._start_recovery(mid, d, a, now)
                    del todo[mid]
            except (TimeoutError, IOError) as e:
                self._error(mid, d, e)
                del todo[mid]
        # 2. position commands
        cmds = []                                            # (mid, d, cmd, spd) to send
        for mid, (d, mm) in todo.items():
            deg = d["lower"] + (min(max(mm, d["mm0"]), d["mm1"]) - d["mm0"]) * d["deg_per_mm"]
            deg = min(max(deg, d["lower"]), d["top"])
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
            if abs(v) < d["still"]:
                d["slow_t"] = d["slow_t"] or now
            else:
                d["slow_t"] = None
            if d["slow_t"] and now - d["slow_t"] >= self.still_hold_s \
                    and abs(err) < db and abs(d["cmd"] - deg) < db:
                continue          # target still for still_hold_s and close: no tiny moves. A smooth
                                  # move (breathe) is slow only for a moment at its top / bottom: it
                                  # is tracked every tick (else it stopped there, then caught up: jerks)
            cmd = round(min(max(deg + v * self.lead_s, d["lower"]), d["top"]), 2)
            spd = abs(v + err / self.lead_s)       # behind -> faster, ahead -> slower (signed!)
            # never faster than what lets the motor stop before the end it is heading for
            left = (d["est"] - d["lower"]) if cmd < d["est"] else (d["top"] - d["est"])
            spd = min(spd, math.sqrt(2.0 * d["brake"] * max(left, 0.0)))
            spd = int(min(max(spd, self.min_dps), d["dps"]))
            if (cmd, spd) == d["last"]:
                d["cmd"], d["spd"] = cmd, spd
                continue
            # through LimitedMotor: clamped to lower..top (prints if it ever has to clamp)
            cmds.append((mid, d, d["lm"].clamp(cmd), spd))
        got = self._batch([(d, self.RMDMotor.move_absolute_payload(cmd, spd)) for _, d, cmd, spd in cmds])
        for mid, d, cmd, spd in cmds:
            if got[(d["m"].can, d["m"].id)] is None:
                d["last"] = None                       # resend next tick
                self._error(mid, d, "no reply to the position command")
            else:
                d["last"] = (cmd, spd)
                d["cmd"], d["spd"] = cmd, spd
                d["errors"] = 0

    def _batch(self, reqs):
        """[(drive entry, payload)] -> {(bus, motor id): reply or None}, all buses at once."""
        if not reqs:
            return {}
        return self.can_batch([(d["m"].can, d["m"].id, p) for d, p in reqs], timeout=self.timeout_s)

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
        real = apply_layer_lengths(load_layout(lay), cfg.get("layer_length_mm"))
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

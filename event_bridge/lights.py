"""Lights: the LED strip ring around the base and the RGB bulb on every ball, next to the motors.

Light rules (config "lights"), one list per target; the FIRST rule of a list whose condition is on
plays, none = that target is black:

    "lights": {
      "rate_hz": 20,
      "strip": [{"name": "person: blue round", "when": "person", "effect": "spin",
                 "params": {"color": [0, 0, 255], "period_s": 2.0, "tail_deg": 150, "direction": "ccw"}}],
      "bulbs": [{"name": "hand aim", "when": "hand_up", "effect": "hand_aim",
                 "params": {"color": [255, 255, 255], "low": 0.35, "high": 0.9}}]
    }

A rule may use "during": "<motor rule name>" instead of "when": it plays while that motor rule plays,
with the motor rule's clock and params (effect motor_color: the motion as a colour wave);
"during": "idle" plays while no motor rule does (the idle effect, e.g. glow_breathe with breathe).

Strip effects give a colour per LED (from its angle, ../led_strip/led_strip.json: count, zero_index,
direction). Bulb effects give {place: colour}. A place lights only if layout_target.json gives it a
DMX address ("dmx", "dmx_channels", written by mapper.py, re-read when it changes); a place without
one stays dark.

Outputs (by the bridge's sink): simulator / both -> the simulator (POST /api/state "leds" and
"dmx_universe", the same 512 channels the adapter sends); motors / both -> the real strip
(/dev/led_strip, if present) and the DMX adapter (/dev/dmx, if present, refreshed ~30 Hz).
Everything is sent from background threads: the motor loop never waits for a light.
Don't run the mapper (DMX Blink) or the control page's LED buttons while the bridge drives them.
"""
import json
import math
import os
import sys
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
LED_DIR = os.path.join(ROOT, "led_strip")
DMX_DIR = os.path.join(ROOT, "light_bulbs")
BLACK = (0, 0, 0)


def _rgb(c, k=1.0):
    return tuple(max(0, min(255, int(round(v * k)))) for v in c)


# --- strip effects: (led angle deg, t, ctx, params) -> (r, g, b) ---------------------------------
def spin(a, t, ctx, p):
    """A bright head going round the ring with a fading tail, one LED step at a time (the colours
    only change when the head moves to the next LED: few commands for the strip).
    p: color, period_s, tail_deg, direction (ccw / cw, seen from above), base (glow of the rest)."""
    s = 1 if p.get("direction", "ccw") == "ccw" else -1
    step = p.get("_step_deg") or 15.0                    # LED spacing (set by Lights)
    head = s * step * math.floor(360.0 * t / p.get("period_s", 4.0) / step)
    behind = round((s * (head - a)) % 360.0 / step) * step % 360.0   # whole LEDs behind the head
    tail = max(p.get("tail_deg", 150.0), 1.0)
    k = max(1.0 - behind / tail, 0.0) ** 2
    return _rgb(p.get("color", (0, 0, 255)), max(k, p.get("base", 0.0)))


def solid(a, t, ctx, p):
    """Every LED the same colour. p: color."""
    return _rgb(p.get("color", (255, 255, 255)))


STRIP_EFFECTS = {f.__name__: f for f in (spin, solid)}


# --- bulb effects: (places, ctx, active, p) -> ({place: (r, g, b)}, info) ----------------------
def aim_place(places, hand, p):
    """The ball a raised hand aims at: direction = the hand's angle, ring = its height (low ->
    inner ring, high -> outer ring), as the arrows on the debug page."""
    rings = sorted({m["radius_mm"] for m in places})
    lo, hi = p.get("low", 0.35), p.get("high", 0.9)
    u = min(max((hand["height"] - lo) / max(hi - lo, 1e-6), 0.0), 1.0)
    r = rings[round(u * (len(rings) - 1))]
    ring = [m for m in places if m["radius_mm"] == r]
    return min(ring, key=lambda m: abs((m["angle_deg"] - hand["angle"] + 180) % 360 - 180))["id"]


def hand_aim(places, ctx, active, p):
    """The bulb of the ball each hand aims at (none if that ball has no bulb mapped: the caller
    drops places without a DMX address). p: color, low, high,
    only_raised (default true: only a hand whose <side>_hand_up is on; false: every visible hand,
    a low hand aims at the inner ring), background (colour of all the other bulbs, default black)."""
    bg = p.get("background")
    out, aims = ({m["id"]: _rgb(bg) for m in places} if bg else {}), {}
    for side, hand in (ctx.get("hands") or {}).items():
        if hand is None or (p.get("only_raised", True) and f"{side}_hand_up" not in active):
            continue
        pl = aim_place(places, hand, p)
        aims[side] = pl
        out[pl] = _rgb(p.get("color", (255, 255, 255)))
    return out, {"aims": aims}


def _gradient(stops, u):
    """Colour at u (0..1) along evenly spaced colour stops."""
    u = min(max(u, 0.0), 1.0) * (len(stops) - 1)
    i = min(int(u), len(stops) - 2)
    f = u - i
    return _rgb([a + (b - a) * f for a, b in zip(stops[i], stops[i + 1])])


def motor_color(places, ctx, active, p):
    """Every bulb shows its ball's height in the motor effect that is playing (a rule with
    "during": <motor rule name>, same clock and params as the motors): a colour wave in step with
    the motion. p: colors (stops from bottom to top, default dim blue -> blue -> magenta)."""
    import effects                                   # the motor effects (same folder)
    mr = p["_motor_rule"]
    fn, mp = effects.EFFECTS[mr["effect"]], mr.get("params", {})
    stops = p.get("colors") or [[0, 0, 60], [0, 120, 255], [255, 0, 200]]
    if len(stops) == 1:
        stops = [BLACK, stops[0]]
    return {m["id"]: _gradient(stops, fn(m, p["_t"], ctx, mp)) for m in places}, {}


LIGHT_BLUE = [[0, 70, 170], [30, 140, 255], [100, 195, 255], [170, 225, 255]]   # sky -> light blue -> ice


def glow_breathe(places, ctx, active, p):
    """Breathing glow, for the idle breathe ("during": "idle", its clock): every bulb brightens
    as the balls rise and dims as they sink (period_s, same as the motors), plus a slow swell going
    round the rings, and the shade drifts along `colors` (default light blues), one turn per
    drift_s, each ring a bit behind the inner one: the colours move.
    p: period_s (6), drift_s (20), low / high (brightness 0..1, 0.15 / 1.0), colors (stops)."""
    t = p.get("_t", time.time())
    period, drift = p.get("period_s", 6.0), p.get("drift_s", 20.0)
    low, high = p.get("low", 0.15), p.get("high", 1.0)
    stops = p.get("colors") or LIGHT_BLUE
    breath = 0.5 + 0.5 * math.sin(2 * math.pi * t / period)         # in step with the breathe effect
    out = {}
    for m in places:
        a = math.radians(m.get("angle_deg", 0.0))
        lag = m.get("layer", 0) * 0.9
        swell = 0.5 + 0.5 * math.sin(2 * math.pi * t / (period * 1.7) - a - lag)   # travels round
        shade = 0.5 + 0.5 * math.sin(2 * math.pi * t / drift - a - lag)
        k = low + (high - low) * (0.65 * breath + 0.35 * swell)
        out[m["id"]] = _rgb(_gradient(stops, shade), k)
    return out, {}


_cone = {"a": None, "t": 0.0}            # smoothed direction of the cone


def follow_cone(places, ctx, active, p):
    """A cone of light from the middle outward, pointing at the person (ctx person_angle): a wedge
    of half-width ~width_deg (soft edge), so it takes 1-2 bulbs of the inner ring and more and more
    toward the outer ring, like a beam opening up. Pulses run along it from the middle outward
    (one every pulse_s), the direction follows the person smoothly (smooth_s, shortest way round).
    p: width_deg (28), color (core, light blue-white), edge (colour at the cone's edge),
    background (the other bulbs, dim blue; [0,0,0] = off), pulse_s (1.6), pulse (depth 0..1, 0.3),
    smooth_s (0.25)."""
    now = time.time()
    t = p.get("_t", now)
    a0 = ctx.get("person_angle")
    bg = _rgb(p.get("background", [0, 8, 35]))
    if a0 is None:
        _cone["a"] = None
        return {m["id"]: bg for m in places}, {}
    if _cone["a"] is None or now - _cone["t"] > 1.0:
        _cone["a"] = a0
    else:
        dt = now - _cone["t"]
        k = dt / (p.get("smooth_s", 0.25) + dt)
        _cone["a"] = (_cone["a"] + k * (((a0 - _cone["a"] + 180) % 360) - 180)) % 360
    _cone["t"] = now
    a = _cone["a"]
    width, pulse_s, depth = p.get("width_deg", 28.0), p.get("pulse_s", 1.6), p.get("pulse", 0.3)
    core, edge = p.get("color", [170, 225, 255]), p.get("edge", [20, 90, 255])
    layers = max([m.get("layer", 0) for m in places] or [0]) or 1
    out = {}
    for m in places:
        da = abs(((m.get("angle_deg", 0.0) - a + 180) % 360) - 180)
        w = math.exp(-(da / width) ** 2)                          # 1 on the axis, ~0.37 at width_deg
        if w < 0.04:
            out[m["id"]] = bg
            continue
        u = m.get("layer", 0) / layers                            # 0 middle .. 1 outside
        wave = 0.5 + 0.5 * math.sin(2 * math.pi * (t / pulse_s - u * 0.8))   # runs outward
        k = w * (1.0 - depth + depth * wave)
        c = [e + (cc - e) * w for cc, e in zip(core, edge)]      # white-blue core, blue edge
        out[m["id"]] = tuple(max(int(b + (x - b) * k), 0) for x, b in zip(_rgb(c), bg))
    return out, {"cone_deg": round(a, 1)}


from hunt import hunt_bulbs              # noqa: E402  (the game's colours, see hunt.py)
from hand_play import hand_play_bulbs    # noqa: E402  (see hand_play.py)

BULB_EFFECTS = {"hand_aim": hand_aim, "motor_color": motor_color, "hunt": hunt_bulbs,
                "hand_play": hand_play_bulbs, "glow_breathe": glow_breathe, "follow_cone": follow_cone}


# --- DMX map from layout_target.json -------------------------------------------------------------
class DmxMap:
    def __init__(self, path):
        self.path, self.mtime, self.map = path, None, {}

    def get(self):
        try:
            mt = os.path.getmtime(self.path)
        except OSError:
            mt = None
        if mt != self.mtime:
            self.mtime, out = mt, {}
            try:
                with open(self.path) as f:
                    for m in json.load(f).get("motors", []):
                        if m.get("dmx") is not None:
                            out[m["id"]] = (int(m["dmx"]), m.get("dmx_channels") or "rgb")
            except (OSError, ValueError) as e:
                print(f"[lights] DMX map not read ({self.path}: {e})", flush=True)
            self.map = out
            print(f"[lights] DMX map: {len(out)} bulbs with an address ({self.path})", flush=True)
        return self.map


def universe(bulbs, dmap):
    """512 DMX channel values for {place: rgb}: channel letters r g b, w = min(r,g,b), d = 255."""
    u = bytearray(512)
    for place, (addr, ch) in dmap.items():
        r, g, b = bulbs.get(place, BLACK)
        vals = {"r": r, "g": g, "b": b, "w": min(r, g, b), "d": 255, "x": 0}
        for i, c in enumerate(ch):
            if 1 <= addr + i <= 512:
                u[addr + i - 1] = vals.get(c, 0)
    return u


# --- the lights -----------------------------------------------------------------------------------
class Lights:
    def __init__(self, cfg, places, sink_type, layout_path, log=print):
        lc = cfg.get("lights") or {}
        self.log = log
        self.places = places
        self.rules = {"strip": lc.get("strip", []), "bulbs": lc.get("bulbs", [])}
        for tgt, effects in (("strip", STRIP_EFFECTS), ("bulbs", BULB_EFFECTS)):
            for r in self.rules[tgt]:
                if r.get("effect") not in effects:
                    raise SystemExit(f"lights.{tgt} rule {r.get('name')}: unknown effect {r.get('effect')!r} "
                                     f"(have {sorted(effects)})")
                if r.get("effect") == "motor_color" and "during" not in r:
                    raise SystemExit(f"lights.{tgt} rule {r.get('name')}: motor_color needs \"during\": "
                                     "<motor rule name>")
                if "during" in r and r["during"] not in {m["name"] for m in cfg.get("rules", [])} | {"idle"}:
                    raise SystemExit(f"lights.{tgt} rule {r.get('name')}: \"during\" {r['during']!r} "
                                     "is not a motor rule name")
        self.playing = {"strip": None, "bulbs": None}        # (rule name, t start)
        self.info = {}
        sys.path.insert(0, LED_DIR)
        import led_strip
        self.led_mod = led_strip
        lcfg = led_strip.load_config(os.path.join(LED_DIR, "led_strip.json"))
        try:
            self.led_angles = led_strip.led_angles(lcfg)
        except ValueError as e:
            self.led_angles = []
            log(f"[lights] no LED strip ({e})")
        self.dmap = DmxMap(layout_path)
        self.dmap.get()
        # wanted state (written by tick, read by the sender threads)
        self.strip = [BLACK] * len(self.led_angles)
        self.bulbs = {}
        self.lock = threading.Lock()
        self.seq = 0
        self.done = threading.Event()
        # outputs
        self.sim_url = None
        if sink_type in ("simulator", "both") and lc.get("simulator", True):
            self.sim_url = cfg["sink"].get("url", "http://127.0.0.1:8000").rstrip("/") + "/api/state"
        self.strip_port = self.dmx_dev = None
        if sink_type in ("motors", "both"):
            sp = lc.get("strip_port", lcfg.get("port", "/dev/led_strip"))
            if self.led_angles and sp and os.path.exists(sp):
                self.strip_port = sp
            dd = lc.get("dmx_port", "/dev/dmx")
            if dd and os.path.exists(dd):
                self.dmx_dev = dd
        log(f"[lights] strip: {len(self.led_angles)} LEDs -> "
            f"{', '.join(x for x in ('simulator' if self.sim_url else '', self.strip_port or '') if x) or 'nowhere'}; "
            f"bulbs -> {', '.join(x for x in ('simulator' if self.sim_url else '', self.dmx_dev or '') if x) or 'nowhere'}")
        self.rate = float(lc.get("rate_hz", 20))
        self.strip_stats = {}
        self._threads = [threading.Thread(target=self._send_loop, daemon=True)]
        if self.strip_port:
            self._threads.append(threading.Thread(target=self._strip_loop, daemon=True))
        for th in self._threads:
            th.start()
        if self.dmx_dev:
            threading.Thread(target=self._dmx_loop, daemon=True).start()

    # ---- compute (bridge loop) ----------------------------------------------------------------
    def _pick(self, tgt, active, now, motor_name=None):
        """First rule of the list that plays: "during" = that motor rule is playing, else "when"
        = that condition is on."""
        r = next((r for r in self.rules[tgt]
                  if (r["during"] == motor_name if "during" in r else r.get("when") in active)), None)
        name = r["name"] if r else None
        if (self.playing[tgt] or (None,))[0] != name:
            self.playing[tgt] = (name, now) if name else None
            self.log(f"LIGHTS {tgt}: {name or 'off'}")
        return r, (now - self.playing[tgt][1]) if r else 0.0

    def tick(self, ctx, active, now=None, motor_rule=None, motor_t=0.0):
        """motor_rule / motor_t: the motor rule playing now and its time (for "during" rules)."""
        now = now or time.time()
        mname = motor_rule["name"] if motor_rule else None
        r, t = self._pick("strip", active, now)
        if r:
            fn = STRIP_EFFECTS[r["effect"]]
            p = dict(r.get("params", {}), _step_deg=360.0 / len(self.led_angles))
            strip = [fn(a, t, ctx, p) for a in self.led_angles]
        else:
            strip = [BLACK] * len(self.led_angles)
        r, _ = self._pick("bulbs", active, now, mname)
        dmap = self.dmap.get()
        info = {}
        if r:
            p = r.get("params", {})
            if "during" in r:
                p = dict(p, _motor_rule=motor_rule, _t=motor_t)
            want, info = BULB_EFFECTS[r["effect"]](self.places, ctx, active, p)
            bulbs = {pl: c for pl, c in want.items() if pl in dmap}       # no address = no bulb: dark
        else:
            bulbs = {}
        aimed = set((info.get("aims") or {}).values())
        info["lit"] = sorted(pl for pl in bulbs if pl in aimed) if "aims" in info else sorted(bulbs)
        with self.lock:
            if strip != self.strip or bulbs != self.bulbs:
                self.strip, self.bulbs = strip, bulbs
                self.seq += 1
            self.info = info

    def snapshot(self):
        with self.lock:
            return {"strip": self.playing["strip"][0] if self.playing["strip"] else None,
                    "bulbs": self.playing["bulbs"][0] if self.playing["bulbs"] else None,
                    "strip_on": sum(1 for c in self.strip if c != BLACK),
                    "strip_port": self.strip_stats, **self.info}

    # ---- outputs (threads) ----------------------------------------------------------------------
    def _strip_loop(self):
        """The real strip, in its own thread (a slow simulator never delays it). Only what changed
        is sent; whatever the strip answers is read and dropped, so its replies never fill up the
        port (a firmware blocked on its replies stops taking commands)."""
        sent_strip, strip, seen = None, None, -1
        n_upd, t_sum, t_max, t_rep = 0, 0.0, 0.0, time.time()
        while not self.done.is_set():
            with self.lock:
                seq, leds = self.seq, list(self.strip)
            if seq != seen:
                try:
                    if strip is None:
                        strip = self.led_mod.LedStrip(self.strip_port, len(leds))
                    t0 = time.time()
                    before = strip.sent
                    sent_strip = self._strip_diff(strip, sent_strip, leds)
                    if strip.sent != before:
                        strip.show()                       # one refresh for the frame
                    strip.read_reply(0)                    # drain replies
                    if strip.sent != before:
                        dt = time.time() - t0
                        n_upd, t_sum, t_max = n_upd + 1, t_sum + dt, max(t_max, dt)
                    seen = seq
                except OSError as e:
                    self.log(f"[lights] LED strip {self.strip_port}: {e} (retrying)")
                    if strip:
                        strip.close()
                    strip, sent_strip = None, None
                    self.done.wait(2.0)
            if time.time() - t_rep >= 2.0:                 # timing, for the debug page
                with self.lock:
                    self.strip_stats = {"updates_s": round(n_upd / (time.time() - t_rep), 1),
                                        "lines": strip.sent if strip else 0,
                                        "ms_avg": round(1000 * t_sum / n_upd, 1) if n_upd else None,
                                        "ms_max": round(1000 * t_max, 1) if n_upd else None}
                n_upd, t_sum, t_max, t_rep = 0, 0.0, 0.0, time.time()
            self.done.wait(1.0 / self.rate)
        if strip:
            try:
                strip.set(0, len(self.strip), *BLACK)
                strip.show()
            finally:
                strip.close()

    def _send_loop(self):
        """The simulator (LED ring + bulbs as DMX channels)."""
        seen, last_sim = -1, 0.0
        while not self.done.is_set():
            with self.lock:
                seq, leds, bulbs = self.seq, list(self.strip), dict(self.bulbs)
            dmap = self.dmap.get()
            if self.sim_url and (seq != seen or time.time() - last_sim > 2.0):
                body = {"leds": [list(c) for c in leds], "dmx_universe": list(universe(bulbs, dmap))}
                try:
                    req = urllib.request.Request(self.sim_url, json.dumps(body).encode(),
                                                 {"Content-Type": "application/json"})
                    urllib.request.urlopen(req, timeout=0.5).close()
                except OSError:
                    pass                                   # simulator not running: no light there
                last_sim = time.time()
            seen = seq
            self.done.wait(1.0 / self.rate)

    @staticmethod
    def _strip_diff(strip, sent, leds):
        """Send only what changed, as ranges of equal colour (fewer lines)."""
        i, n = 0, len(leds)
        while i < n:
            if sent is not None and sent[i] == leds[i]:
                i += 1
                continue
            j = i + 1
            while j < n and leds[j] == leds[i] and (sent is None or sent[j] != leds[j]):
                j += 1
            strip.set(i, j, *leds[i])
            i = j
        return list(leds)

    def _dmx_loop(self):
        sys.path.insert(0, DMX_DIR)
        from dmx import DMXPort
        port = None
        while not self.done.is_set():
            try:
                if port is None:
                    port = DMXPort(self.dmx_dev)
                with self.lock:
                    bulbs = dict(self.bulbs)
                port.data[:] = universe(bulbs, self.dmap.get())
                port.send()
            except OSError as e:
                self.log(f"[lights] DMX {self.dmx_dev}: {e} (retrying)")
                if port:
                    port.close()
                port = None
                self.done.wait(2.0)
            self.done.wait(1.0 / 30)
        if port:
            port.data[:] = bytes(512)
            for _ in range(5):
                port.send()
            port.close()

    def close(self):
        with self.lock:
            self.strip = [BLACK] * len(self.strip)
            self.bulbs = {}
            self.seq += 1
        time.sleep(2.5 / self.rate)            # let the threads send black once
        self.done.set()
        for th in self._threads:
            th.join(timeout=1.5)

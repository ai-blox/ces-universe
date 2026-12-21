#!/usr/bin/env python3
"""event_bridge: Axelera detections -> events -> motor motion (simulator for now).

Reads the /meta stream of pose_json_stream.py (persons, hands, smile, objects, depth), turns it into
debounced conditions (detectors.py), picks the motion pattern of the highest-priority active rule
(config.json), computes a height for every motor (effects.py), limits the speed, and sends the
positions to the sink (sinks.py: the motor simulator for now).
Lights (lights.py, config "lights"): the LED strip and the bulbs on the balls have their own rules,
played at the same time as the motor rule (e.g. blue round on the strip while a person is there,
the bulb a raised hand aims at).

Debug page (tracking overlay, conditions, rules, motors, event log; conditions and rules can be
switched off live): http://127.0.0.1:8090/
Rules listed in config "disabled" start switched off (opt in on the page): someone arrives, smile,
middle finger, phone shown.
Recording (recorder.py, Recording panel of the page): camera video + the AI's per-frame output +
what every motor did, in <config recording.dir>/<date-time>[-name]/, to build new animations from.

    python3 bridge.py                                   # config.json: device -> simulator
    python3 bridge.py --record /tmp/session.jsonl       # also save the raw /meta frames
    python3 bridge.py --replay /tmp/session.jsonl       # replay a recording instead of the device
    python3 bridge.py --replay ../recordings/<rec>/frames.jsonl --sink print   # a page recording
    python3 bridge.py --sink print                      # dry run on the console
    python3 bridge.py --sink motors                     # real motors over CAN (on the target, config "motors")
    python3 bridge.py --sink both                       # simulator + real motors (they follow their spheres)
    python3 bridge.py --ui-host 0.0.0.0 --ui-port 8090  # debug page reachable from other machines

Standard library only.
"""
import argparse
import collections
import json
import os
import signal
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from hand_open import events as device_frames  # noqa: E402
from detectors import Detector                 # noqa: E402
from effects import AUTO, EFFECTS, GAMES       # noqa: E402
from lights import Lights                      # noqa: E402
from sinks import apply_layer_lengths, load_layout, make_sink       # noqa: E402

LOG = collections.deque(maxlen=200)            # (unix time, text) for the debug page
RECORDER = None                                # recorder.Recorder: gets every log line too


def log(msg):
    now = time.time()
    LOG.append((now, msg))
    if RECORDER:
        RECORDER.note(now, msg)
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


def replay_frames(path, loop):
    """Frames of a --record file (one /meta frame per line) or of a recording's frames.jsonl
    ({"i", "t", "meta"} per line, recorder.py)."""
    while True:
        prev = None
        with open(path) as f:
            for line in f:
                d = json.loads(line)
                if "meta" in d and "stream_id" not in d:
                    d = d["meta"]
                if prev is not None and "ts" in d:
                    time.sleep(min(max(d["ts"] - prev, 0.0), 1.0))
                prev = d.get("ts")
                yield d
        if not loop:
            return


class Bridge:
    def __init__(self, cfg, motors, sink, lights=None):
        self.cfg, self.sink, self.lights = cfg, sink, lights
        self.motors = motors
        rmax = max(m["radius_mm"] for m in motors) or 1.0
        for m in motors:
            m["r_norm"] = m["radius_mm"] / rmax
        self.pos = {m["id"]: float(m.get("current_position_mm", m["min_length_mm"])) for m in motors}
        if hasattr(sink, "initial_positions"):          # real motors: start from where they are
            self.pos.update(sink.initial_positions())
        self.det = Detector(cfg)
        self.lock = threading.Lock()
        self.cond_since = {}       # condition -> time it became active
        self.oneshots = []         # [rule, t_start, t_end]
        self.current = None        # (rule name, t_start)
        self.cands = []            # rule names that could play now (enabled + condition active)
        self.last_frame = 0.0
        self.frame = None          # last /meta frame of the tracked camera
        self.n_frames, self.fps, self._fps_t = 0, 0.0, time.time()
        self.done = False
        self.recorder = None       # recorder.Recorder (debug page: Recording panel)
        self.game, self.game_key = None, None   # the game a rule with a GAMES effect is playing
        names = [r.get("name") for r in cfg["rules"]]
        if None in names or len(set(names)) != len(names):
            raise SystemExit("every rule needs a unique 'name'")
        for r in cfg["rules"]:
            if r["effect"] not in EFFECTS:
                raise SystemExit(f"rule {r['name']}: unknown effect {r['effect']!r} (have {sorted(EFFECTS)})")
        dis = cfg.get("disabled", {})
        self.det.disabled = set(dis.get("conditions", []))
        self.disabled_rules = set(dis.get("rules", []))

    # ---- input --------------------------------------------------------------------------------
    def feed(self, d):
        now = time.time()
        with self.lock:
            if d.get("stream_id", 0) == self.det.camera:
                self.last_frame, self.frame = now, d
                self.n_frames += 1
            for cond, edge in self.det.update(d):
                self._edge(cond, edge, now)

    def _edge(self, cond, edge, now):
        log(f"EVENT {cond} {edge}")
        if edge == "start":
            self.cond_since[cond] = now
            for r in self.cfg["rules"]:
                if r["when"] == cond and r.get("mode", "while") == "once":
                    dur = r.get("duration_s", 3.0)
                    if r["effect"] in AUTO:
                        # fix the period now (from this gesture), so a later gesture can't change it mid-wave
                        dur_fn, period_fn = AUTO[r["effect"]]
                        params = r.get("params", {})
                        period = period_fn(self.det.ctx, params)
                        r = dict(r, params=dict(params, _period=period))
                        if dur == "auto":
                            dur = dur_fn(self.det.ctx, params)
                        log(f"  {r['name']}: period {period:.2f} s, lasts {dur:.2f} s")
                    self.oneshots.append([r, now, now + dur])
        else:
            self.cond_since.pop(cond, None)

    def reader(self, frames, record):
        out = open(record, "a") if record else None
        try:
            for d in frames:
                if out:
                    out.write(json.dumps(d) + "\n")
                self.feed(d)
        finally:
            if out:
                out.close()
            self.done = True

    # ---- debug controls (called from the UI thread) -------------------------------------------
    def set_enabled(self, kind, name, enabled):
        with self.lock:
            if kind == "condition":
                if name not in self.det.conds:
                    raise KeyError(name)
                (self.det.disabled.discard if enabled else self.det.disabled.add)(name)
            elif kind == "rule":
                if name not in {r["name"] for r in self.cfg["rules"]}:
                    raise KeyError(name)
                (self.disabled_rules.discard if enabled else self.disabled_rules.add)(name)
            else:
                raise KeyError(kind)
        log(f"UI {kind} {name} {'enabled' if enabled else 'DISABLED'}")

    # ---- output -------------------------------------------------------------------------------
    def choose(self, now):
        """Highest priority active, enabled rule (ties: most recently started), else the idle effect."""
        self.oneshots = [o for o in self.oneshots if o[2] > now]
        cands = [(r.get("priority", 0), t0, r) for r, t0, _ in self.oneshots
                 if r["name"] not in self.disabled_rules]
        for r in self.cfg["rules"]:
            if (r.get("mode", "while") == "while" and r["when"] in self.cond_since
                    and r["name"] not in self.disabled_rules):
                cands.append((r.get("priority", 0), self.cond_since[r["when"]], r))
        self.cands = [c[2]["name"] for c in cands]
        if not cands:
            return dict(self.cfg["idle"], name="idle"), None
        _, t0, r = max(cands, key=lambda c: (c[0], c[1]))
        return r, t0

    def tick(self, dt):
        now = time.time()
        with self.lock:
            if now - self.last_frame > self.cfg.get("stale_s", 1.5):     # device silent: nobody there
                for cond, edge in self.det.update({"stream_id": self.det.camera, "persons": []}):
                    self._edge(cond, edge, now)
            rule, t0 = self.choose(now)
            ctx = dict(self.det.ctx, active=self.det.active)
            if now - self._fps_t >= 1.0:
                self.fps, self.n_frames, self._fps_t = self.n_frames / (now - self._fps_t), 0, now
        name = rule["name"]
        start = t0 if t0 is not None else now
        if self.current is None or self.current[0] != name or (t0 is not None and self.current[1] != t0):
            if self.current is None or self.current[0] != name:
                log(f"EFFECT {rule['effect']} ({name})")
            else:
                log(f"EFFECT {rule['effect']} ({name}) restarted")
            self.current = (name, start)
        t = now - self.current[1]
        if rule["effect"] in GAMES:      # a game: one per play of the rule, its state goes in ctx
            if self.game_key != self.current:
                self.game = GAMES[rule["effect"]](self.motors, rule.get("params", {}), log)
                self.game.start(now, ctx)
                self.game_key = self.current
            ctx[rule["effect"]] = self.game.update(now, ctx)
        elif self.game is not None:
            log(f"GAME over ({self.game_key[0]})" + (f": {self.game.state['score']} hits"
                                                    if "score" in self.game.state else ""))
            self.game, self.game_key = None, None
        if self.lights:                  # bulb rules with "during" follow this motor rule, same t
            self.lights.tick(ctx, ctx["active"], now, rule, t)
        fn, params = EFFECTS[rule["effect"]], rule.get("params", {})
        step = rule.get("max_speed_mm_s", self.cfg.get("max_speed_mm_s", 250.0)) * dt
        changed, out = False, {}
        for m in self.motors:
            lo, hi = m["min_length_mm"], m["max_length_mm"]
            target = lo + min(max(fn(m, t, ctx, params), 0.0), 1.0) * (hi - lo)
            cur = self.pos[m["id"]]
            new = cur + min(max(target - cur, -step), step)
            if abs(new - cur) > 0.05:
                changed = True
            self.pos[m["id"]] = new
            out[m["id"]] = round(new, 1)
        if self.recorder:
            self.recorder.tick(now, rule, t, ctx, out)
        return out, changed

    def run(self, rate):
        dt, last_send, nxt = 1.0 / rate, 0.0, time.time()
        while not self.done:
            out, changed = self.tick(dt)
            if changed or time.time() - last_send > 1.0:
                self.sink.send(out)
                last_send = time.time()
            nxt += dt
            time.sleep(max(0.0, nxt - time.time()))
            if nxt < time.time() - 1.0:  # fell behind (e.g. suspended): resync
                nxt = time.time()

    # ---- debug snapshot -----------------------------------------------------------------------
    def snapshot(self):
        now = time.time()
        with self.lock:
            det = self.det
            conds = [{"name": n, "raw": bool(det.raw.get(n)), "on": d.state, "enabled": n not in det.disabled,
                      "since": round(now - self.cond_since[n], 1) if n in self.cond_since else None}
                     for n, d in det.conds.items()]
            once_left = {r["name"]: round(t1 - now, 1) for r, _t0, t1 in self.oneshots if t1 > now}
            current = self.current[0] if self.current else None
            rules = []
            for r in self.cfg["rules"]:
                n = r["name"]
                if n not in self.disabled_rules:
                    status = "playing" if n == current else "waiting" if n in self.cands else ""
                else:
                    status = "disabled"
                rules.append({"name": n, "when": r["when"], "mode": r.get("mode", "while"),
                              "priority": r.get("priority", 0), "effect": r["effect"], "params": r.get("params", {}),
                              "duration_s": r.get("duration_s"), "enabled": n not in self.disabled_rules,
                              "status": status, "left_s": once_left.get(n)})
            return {
                "t": now, "fps": round(self.fps, 1),
                "frame_age_s": round(now - self.last_frame, 2) if self.last_frame else None,
                "axelera_url": self.cfg.get("axelera_url"), "camera": det.camera,
                "frame": self.frame, "debug": det.debug, "ctx": det.ctx,
                "conditions": conds, "rules": rules,
                "idle": self.cfg["idle"], "current": current,
                "current_effect": next((r["effect"] for r in self.cfg["rules"] if r["name"] == current),
                                       self.cfg["idle"]["effect"]),
                "motors": [{"id": m["id"], "layer": m["layer"], "angle_deg": m["angle_deg"],
                            "radius_mm": m["radius_mm"], "min": m["min_length_mm"], "max": m["max_length_mm"],
                            "pos": round(self.pos[m["id"]], 1)} for m in self.motors],
                "log": [[round(t, 2), msg] for t, msg in list(LOG)[-60:]],
                "watch_objects": self.cfg["detection"].get("watch_objects", []),
                "min_person_score": self.cfg["detection"].get("min_person_score", 0.5),
                "hand_up_at": self.cfg["detection"].get("hand_up_at", 0.35),
                "direction": det.direction,
                "camera_angle_range": self.cfg["detection"].get("camera_angle_range", [180.0, 0.0]),
                "lights": self.lights.snapshot() if self.lights else None,
                "recording": self.recorder.status() if self.recorder else None,
                "game": ({k: v for k, v in self.game.state.items() if k not in ("heights", "colors")}
                         if self.game else None),
            }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.json"))
    ap.add_argument("--axelera", help="pose_json_stream URL (overrides config)")
    ap.add_argument("--sink", choices=["simulator", "print", "motors", "both"],
                    help="override the config sink (motors: real motors, settings from config 'motors'; "
                         "both: simulator + real motors)")
    ap.add_argument("--simulator", help="simulator URL (overrides config)")
    ap.add_argument("--layout", help="motors.json to use instead of the simulator's /api/config")
    ap.add_argument("--record", help="append the raw /meta frames to this JSONL file")
    ap.add_argument("--replay", help="read frames from a JSONL recording instead of the device")
    ap.add_argument("--loop", action="store_true", help="with --replay: loop forever")
    ap.add_argument("--ui-host", default="127.0.0.1", help="debug page bind address (0.0.0.0 = all)")
    ap.add_argument("--ui-port", type=int, default=8090, help="debug page port (0 = off)")
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = json.load(f)
    if args.axelera:
        cfg["axelera_url"] = args.axelera
    if args.sink == "motors":
        cfg["sink"] = dict(cfg.get("motors", {}), type="motors")
    elif args.sink == "both":
        cfg["sink"] = {"type": "both", "url": cfg["sink"].get("url", "http://127.0.0.1:8000"),
                       "motors": cfg.get("motors", {})}
    elif args.sink:
        cfg["sink"]["type"] = args.sink
    if args.simulator:
        cfg["sink"]["url"] = args.simulator
    layout = args.layout or cfg["sink"].get("layout") or cfg.get("layout")
    if layout and not os.path.isabs(layout):
        layout = os.path.join(HERE, layout)
    motors = apply_layer_lengths(load_layout(layout, cfg["sink"].get("url", "http://127.0.0.1:8000")),
                                 cfg.get("layer_length_mm"))
    sink = make_sink(cfg, motors)
    lights = None
    if cfg.get("lights"):
        lay = cfg.get("motors", {}).get("layout", "layout_target.json")
        lights = Lights(cfg, motors, cfg["sink"]["type"],
                        lay if os.path.isabs(lay) else os.path.join(HERE, lay), log)
    bridge = Bridge(cfg, motors, sink, lights)
    global RECORDER
    from recorder import Recorder
    RECORDER = bridge.recorder = Recorder(cfg, motors, log, HERE)

    def on_term(*_):
        raise KeyboardInterrupt          # kill / systemctl stop: same clean exit (motors stopped)
    signal.signal(signal.SIGTERM, on_term)

    frames = replay_frames(args.replay, args.loop) if args.replay else device_frames(cfg["axelera_url"])
    log(f"{len(motors)} motors, input {'replay ' + args.replay if args.replay else cfg['axelera_url'] + '/meta'}, "
        f"sink {cfg['sink']['type']} {cfg['sink'].get('url', '')}")
    if args.ui_port:
        from ui_server import start_ui
        start_ui(bridge, args.ui_host, args.ui_port)
        log(f"debug page: http://{args.ui_host}:{args.ui_port}/")
    threading.Thread(target=bridge.reader, args=(frames, args.record), daemon=True).start()
    try:
        bridge.run(cfg.get("rate_hz", 20))
    except KeyboardInterrupt:
        pass
    finally:
        if RECORDER.cur:
            RECORDER.stop("stopped (bridge exit)")     # files closed; the mp4 encode may not finish
        if lights:
            lights.close()               # strip + bulbs black
        if hasattr(sink, "close"):
            sink.close()


if __name__ == "__main__":
    main()

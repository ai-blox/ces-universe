#!/usr/bin/env python3
"""control: one web page to run the whole installation (on the target).

    python3 control.py                      # http://192.168.7.137:8070/  (binds 0.0.0.0)
    python3 control.py --port 8070 --host 0.0.0.0

The page:
  - Services: start / stop / status / log of
      ai         pose_json_stream.py in the Voyager container (systemd unit axelera-autostart)  :8080
      simulator  ../motor-simulator/server.py --bind 0.0.0.0                                 :8000
      bridge     ../event_bridge/bridge.py --sink <motors|both|simulator> --ui-host 0.0.0.0 :8090
      mapper     ../event_bridge/mapper.py --host 0.0.0.0                                      :8091
    with links to their pages. Copies started by hand are found too (by script + working dir, from
    /proc) and can be stopped (SIGTERM, by PID; the bridge then stops its motors).
  - Health check: ../motor/health.py (read-only), output on the page.
  - Init: ../motor/init_motor.py --auto --id <ids...> (all motors down by hand, then one after the
    other up to their top; lower limit = bottom + margin); the page has the Enter / q / Ctrl+C
    buttons the script asks for. Acceleration / deceleration of the selected motors: read or write
    (init_motor.py --show-accel / --accel --decel), optionally written during the init.
  - All to bottom: health.py --action lowest.
  - LED strip (../led_strip, USB 303a:a1b2 at /dev/led_strip): set a range <start> <stop> to a
    colour, all on / off. The port is opened on the first command and kept open (reopened after an
    unplug). Animations come later.

CAN is used by one thing at a time: health / init / all-to-bottom (jobs) and the bridge
exclude each other (the page says why something is refused). The mapper is not checked
(it only moves on Wiggle): don't Wiggle while something else drives the motors.
Standard library only.
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
MOTOR_DIR = os.path.join(ROOT, "motor")
BRIDGE_DIR = os.path.join(ROOT, "event_bridge")
SIM_DIR = os.path.join(ROOT, "motor-simulator")
LED_DIR = os.path.join(ROOT, "led_strip")
LOG_DIR = "/tmp/control"
PY = sys.executable or "python3"

AI_UNIT = "axelera-autostart"

SERVICES = {
    "ai": {"title": "AI (pose, hands, smile)", "port": 8080, "systemd": AI_UNIT,
           "help": "pose_json_stream.py in the Voyager container (camera + Metis + NPU). The bridge reads it."},
    "simulator": {"title": "Simulator (3D view)", "port": 8000, "dir": SIM_DIR, "script": "server.py",
                  "args": ["--bind", "0.0.0.0", "--quiet"],
                  "help": "all 48 spheres in 3D; needed by the bridge with sink 'both' or 'simulator'"},
    "bridge": {"title": "Event bridge", "port": 8090, "dir": BRIDGE_DIR, "script": "bridge.py",
               "args": ["--ui-host", "0.0.0.0"], "can": True,
               "help": "AI events -> effects -> motors. Debug page: camera, conditions, rules, motors"},
    "mapper": {"title": "Mapper (motors + lights)", "port": 8091, "dir": BRIDGE_DIR, "script": "mapper.py",
               "args": ["--host", "0.0.0.0"],
               "help": "which CAN id / DMX light sits at which place. Don't run it with the bridge"},
}
SINKS = ("motors", "both", "simulator")


def load_json(path, default):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def run(cmd, timeout=20):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as e:
        return -1, str(e)


# --- processes ------------------------------------------------------------------------------
def find_pids(script, cwd):
    """PIDs of python processes running `script` with working dir `cwd` (also ones started by hand).
    Container processes have other cwds, so they never match."""
    out = []
    want = os.path.realpath(cwd)
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                argv = f.read().decode(errors="replace").split("\0")
            if not argv or "python" not in os.path.basename(argv[0]):
                continue
            if not any(a == script or a.endswith("/" + script) for a in argv[1:3]):
                continue
            if os.path.realpath(os.readlink(f"/proc/{pid}/cwd")) != want:
                continue
            out.append((int(pid), " ".join(a for a in argv if a)))
        except OSError:
            continue
    return out


def pid_alive(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().split(") ")[-1][:1] != "Z"
    except OSError:
        return False


class Services:
    def __init__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        self.procs = {}           # name -> Popen we started (to reap it)
        self.args = {}            # name -> extra args of the running copy we started
        self.lock = threading.Lock()
        self.ai_busy = None       # "starting" / "stopping" while systemctl runs

    def log_path(self, name):
        return os.path.join(LOG_DIR, f"{name}.log")

    def pids(self, name):
        s = SERVICES[name]
        for p in list(self.procs.values()):
            p.poll()                          # reap ours
        return find_pids(s["script"], s["dir"])

    def status(self):
        out = {}
        for name, s in SERVICES.items():
            if "systemd" in s:
                _, st = run(["systemctl", "is-active", s["systemd"]], 5)
                out[name] = {"running": st == "active", "state": self.ai_busy or st, "pids": []}
            else:
                pids = self.pids(name)
                ours = name in self.procs and self.procs[name].poll() is None
                out[name] = {"running": bool(pids), "state": "running" if pids else "stopped",
                             "pids": [p for p, _ in pids], "cmd": pids[0][1] if pids else "",
                             "external": bool(pids) and not ours}
        return out

    def start(self, name, sink=None):
        s = SERVICES[name]
        if "systemd" in s:
            return self._systemctl("start")
        with self.lock:
            if self.pids(name):
                raise RuntimeError(f"{name} is already running")
            args = list(s["args"])
            if name == "bridge":
                sink = sink or "motors"
                if sink not in SINKS:
                    raise ValueError(f"sink must be one of {SINKS}")
                args = ["--sink", sink] + args
            log = open(self.log_path(name), "w")
            log.write(f"# {time.strftime('%Y-%m-%d %H:%M:%S')}  {s['script']} {' '.join(args)}\n")
            log.flush()
            self.procs[name] = subprocess.Popen([PY, "-u", s["script"]] + args, cwd=s["dir"], stdout=log,
                                                stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                                start_new_session=True)
            log.close()
            self.args[name] = args
        time.sleep(1.0)
        if not self.pids(name):
            raise RuntimeError(f"{name} exited at once: see its log")
        return f"{name} started"

    def stop(self, name):
        s = SERVICES[name]
        if "systemd" in s:
            return self._systemctl("stop")
        pids = [p for p, _ in self.pids(name)]
        if not pids:
            return f"{name} was not running"
        for p in pids:
            try:
                os.kill(p, signal.SIGTERM)        # the bridge stops its motors on SIGTERM
            except ProcessLookupError:
                pass
        end = time.time() + 8
        while time.time() < end and any(pid_alive(p) for p in pids):
            time.sleep(0.2)
            for pr in self.procs.values():
                pr.poll()
        left = [p for p in pids if pid_alive(p)]
        for p in left:
            os.kill(p, signal.SIGKILL)
        return f"{name} stopped (PID {' '.join(map(str, pids))})" + (" (had to SIGKILL)" if left else "")

    def _systemctl(self, verb):
        if self.ai_busy:
            raise RuntimeError(f"AI is already {self.ai_busy}")
        self.ai_busy = "starting" if verb == "start" else "stopping"

        def work():
            try:
                run(["systemctl", verb, AI_UNIT], 90)
            finally:
                self.ai_busy = None
        threading.Thread(target=work, daemon=True).start()
        return f"systemctl {verb} {AI_UNIT} ... (takes a few s)"

    def log(self, name, n=200):
        if "systemd" in SERVICES[name]:
            return run(["journalctl", "-u", AI_UNIT, "-n", str(n), "--no-pager"], 10)[1]
        try:
            with open(self.log_path(name), errors="replace") as f:
                lines = f.read().splitlines()
            return "\n".join(lines[-n:])
        except OSError:
            return "(no log: not started from this page)"


# --- jobs: health / init / lowest (one at a time, interactive) -------------------------------
class Job:
    def __init__(self):
        self.p = None
        self.name = None
        self.out = ""
        self.started = None
        self.lock = threading.Lock()

    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self, name, argv, cwd):
        with self.lock:
            if self.running():
                raise RuntimeError(f"job '{self.name}' is still running")
            self.name, self.out, self.started = name, f"$ {' '.join(argv[2:])}\n", time.time()
            self.p = subprocess.Popen(argv, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, start_new_session=True)
            threading.Thread(target=self._read, args=(self.p,), daemon=True).start()

    def _read(self, p):
        while True:
            b = p.stdout.read1(4096) if hasattr(p.stdout, "read1") else p.stdout.read(1)
            if not b:
                break
            self.out = (self.out + b.decode(errors="replace"))[-200000:]
        p.wait()
        self.out += f"\n[exit code {p.returncode}]\n"

    def send(self, text):
        if not self.running():
            raise RuntimeError("no job running")
        self.p.stdin.write(text.encode())
        self.p.stdin.flush()

    def interrupt(self):
        if self.running():
            os.killpg(self.p.pid, signal.SIGINT)        # = Ctrl+C: the scripts stop the motors

    def state(self, since=0):
        return {"name": self.name, "running": self.running(),
                "exit": None if self.p is None or self.running() else self.p.returncode,
                "len": len(self.out), "out": self.out[since:] if since <= len(self.out) else self.out,
                "reset": since > len(self.out)}


# --- motors of motor_limits.json (for the init list) -------------------------------------
class Motors:
    def __init__(self, limits_path, cfg_path, layout_path, bus="can0"):
        self.limits_path, self.cfg_path, self.layout_path, self.bus = limits_path, cfg_path, layout_path, bus

    def deg_per_mm(self):
        cpt = float(load_json(self.cfg_path, {}).get("motors", {}).get("cm_per_turn", 4.0))
        return 360.0 / (cpt * 10.0)

    def motors(self):
        lims = load_json(self.limits_path, {"motors": {}}).get("motors", {})
        places = {int(m["can_id"]): m for m in load_json(self.layout_path, {"motors": []}).get("motors", [])
                  if m.get("bus", "can0") == self.bus}
        dpm = self.deg_per_mm()
        out = []
        for k, v in sorted(lims.items(), key=lambda kv: int(kv[0])):
            if "lower_deg" not in v or "upper_deg" not in v:
                continue
            p = places.get(int(k))
            out.append({"id": int(k), "lower": v["lower_deg"], "upper": v["upper_deg"],
                        "range_mm": round((v["upper_deg"] - v["lower_deg"]) / dpm, 1),
                        "place": p["id"] if p else None, "dmx": p.get("dmx") if p else None,
                        "written_at": v.get("written_at")})
        return out


# --- LED strip ----------------------------------------------------------------------------
class Leds:
    """The LED strip (../led_strip/led_strip.py), port kept open between commands."""

    def __init__(self):
        sys.path.insert(0, LED_DIR)
        import led_strip
        self.mod = led_strip
        self.strip = None
        self.lock = threading.Lock()
        self.last = None              # last command sent, for the page

    def cfg(self):
        return self.mod.load_config(os.path.join(LED_DIR, "led_strip.json"))

    def status(self):
        c = self.cfg()
        port = c.get("port", "/dev/led_strip")
        return {"port": port, "present": os.path.exists(port), "count": c.get("count"),
                "open": self.strip is not None, "last": self.last}

    def _close(self):
        if self.strip:
            try:
                self.strip.close()
            except OSError:
                pass
            self.strip = None

    def _to_simulator(self, start, stop, rgb):
        """Same command to the simulator's LED ring (if it runs). Returns an error text or None."""
        url = f"http://127.0.0.1:{SERVICES['simulator']['port']}/api/state"
        body = json.dumps({"led_ranges": [[start, stop, *rgb]]}).encode()
        try:
            req = urllib.request.Request(url, body, {"Content-Type": "application/json"})
            urllib.request.urlopen(req, timeout=0.5).close()
            return None
        except (OSError, ValueError) as e:
            return str(e)

    def set(self, start, stop, rgb):
        """To the real strip and to the simulator; fails only if neither got it."""
        c = self.cfg()
        strip_err, reply = None, ""
        with self.lock:
            for attempt in (1, 2):    # a stale fd (strip unplugged / replugged): reopen once
                try:
                    if self.strip is None:
                        self.strip = self.mod.LedStrip(c.get("port", "/dev/led_strip"), c.get("count"))
                    self.strip.count = c.get("count")
                    self.strip.set(start, stop, *rgb)
                    self.strip.show()
                    reply = self.strip.read_reply(0.03).strip()
                    strip_err = None
                    break
                except OSError as e:
                    self._close()
                    strip_err = str(e)
        sim_err = self._to_simulator(start, stop, rgb)
        if strip_err and sim_err:
            raise RuntimeError(f"LED strip: {strip_err}; simulator: {sim_err}")
        self.last = f"{start} {stop} {rgb[0]} {rgb[1]} {rgb[2]}"
        where = "strip + simulator" if not (strip_err or sim_err) else \
            ("simulator only (strip: " + strip_err + ")" if strip_err else "strip only (simulator not running)")
        return (f"LEDs {start}..{stop - 1} = {rgb[0]},{rgb[1]},{rgb[2]} -> {where}"
                + (f" (strip says: {reply})" if reply else ""))

    def close(self):
        with self.lock:
            self._close()


# --- web ----------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8070)
    ap.add_argument("--bus", default="can0")
    a = ap.parse_args()

    svc = Services()
    job = Job()
    limits_path = os.path.join(MOTOR_DIR, "motor_limits.json")
    motors = Motors(limits_path, os.path.join(BRIDGE_DIR, "config.json"),
                    os.path.join(BRIDGE_DIR, "layout_target.json"), a.bus)
    leds = Leds()

    def can_busy(for_job=False):
        """Why the motors can't be driven from here now (None = free)."""
        if svc.pids("bridge"):
            return "the bridge is running (it drives the motors): stop it first"
        if job.running():
            return f"job '{job.name}' is running"
        return None

    def start_job(name, argv):
        why = can_busy(True)
        if why:
            raise RuntimeError(why)
        job.start(name, [PY, "-u"] + argv, MOTOR_DIR)
        return f"{name} started"

    def api_post(path, b):
        if path == "/api/service/start":
            if SERVICES.get(b["name"], {}).get("can") and job.running():
                raise RuntimeError(f"job '{job.name}' is running: wait for it")
            if b["name"] == "bridge":
                leds.close()              # the bridge drives the LED strip: hand the port over
            return svc.start(b["name"], b.get("sink"))
        if path == "/api/service/stop":
            return svc.stop(b["name"])
        if path == "/api/health":
            argv = ["health.py", "--port", a.bus, "-n", str(int(b.get("n", 100)))]
            return start_job("health", argv)
        if path == "/api/init":
            ids = [int(i) for i in b["ids"]]
            if not ids:
                raise ValueError("select at least one motor")
            argv = ["init_motor.py", "--port", a.bus, "--auto", "--id"] + [str(i) for i in ids]
            if b.get("set_accel"):
                argv += ["--accel", str(float(b["accel"])), "--decel", str(float(b["decel"]))]
            for k in ("speed", "max_current", "backoff", "rollback", "bottom_margin"):
                if b.get(k) not in (None, ""):
                    argv += ["--" + k.replace("_", "-"), str(float(b[k]))]
            return start_job("init", argv)
        if path == "/api/accel":
            ids = [int(i) for i in b["ids"]]
            if not ids:
                raise ValueError("select at least one motor")
            argv = ["init_motor.py", "--port", a.bus, "--id"] + [str(i) for i in ids]
            if b.get("write"):
                for k in ("accel", "decel"):
                    v = float(b[k])
                    if not 100 <= v <= 60000:
                        raise ValueError(f"{k} must be 100..60000 dps/s")
                    argv += ["--" + k, str(v)]
                return start_job("set acceleration", argv)
            return start_job("read acceleration", argv + ["--show-accel"])
        if path == "/api/lowest":
            argv = ["health.py", "--port", a.bus, "--no-loss-check", "--action", "lowest", "--yes",
                    "--speed", str(float(b.get("speed", 5)))]
            return start_job("all to bottom", argv)
        if path == "/api/led":
            if svc.pids("bridge"):
                raise RuntimeError("the bridge is running (it drives the LED strip): stop it first")
            count = leds.status()["count"]
            if b.get("all"):
                if not count:
                    raise ValueError("LED count unknown: set \"count\" in led_strip/led_strip.json")
                start, stop = 0, int(count)
            else:
                start, stop = int(b["start"]), int(b["stop"])
            if not 0 <= start < stop:
                raise ValueError("need 0 <= start < stop (stop exclusive)")
            rgb = leds.mod.parse_color(str(b.get("color", "off")))
            return leds.set(start, stop, rgb)
        if path == "/api/job/input":
            job.send(b.get("text", "\n"))
            return "sent"
        if path == "/api/job/interrupt":
            job.interrupt()
            return "Ctrl+C sent"
        raise KeyError(path)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path, _, q = self.path.partition("?")
            qs = dict(kv.split("=", 1) for kv in q.split("&") if "=" in kv)
            if path in ("/", "/index.html"):
                with open(os.path.join(HERE, "web", "index.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if path == "/api/status":
                return self._send(200, {"services": svc.status(), "job": job.state(int(qs.get("since", 0))),
                                        "can_busy": can_busy(), "bus": a.bus,
                                        "meta": {k: {x: v[x] for x in ("title", "port", "help")}
                                                 for k, v in SERVICES.items()}, "sinks": SINKS,
                                        "bridge_args": svc.args.get("bridge"), "led": leds.status()})
            if path == "/api/motors":
                lay = load_json(os.path.join(BRIDGE_DIR, "layout_target.json"), {"motors": []})
                ids = sorted({int(m["can_id"]) for m in lay.get("motors", []) if m.get("bus", "can0") == a.bus})
                return self._send(200, {"motors": motors.motors(), "deg_per_mm": motors.deg_per_mm(),
                                        "layout_ids": ids})
            if path == "/api/log":
                return self._send(200, {"log": svc.log(qs.get("name", ""))})
            self._send(404, {"error": "not found"})

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
                b = json.loads(self.rfile.read(n) or b"{}")
                r = api_post(path, b)
                self._send(200, r if isinstance(r, dict) else {"ok": True, "msg": r})
            except KeyError as e:
                self._send(400, {"ok": False, "error": f"bad request: {e}"})
            except (ValueError, TypeError) as e:
                self._send(400, {"ok": False, "error": str(e)})
            except (RuntimeError, TimeoutError, OSError) as e:
                self._send(409, {"ok": False, "error": str(e)})

    srv = ThreadingHTTPServer((a.host, a.port), Handler)
    srv.daemon_threads = True
    print(f"control: http://{a.host}:{a.port}/", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

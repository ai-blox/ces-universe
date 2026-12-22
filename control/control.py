#!/usr/bin/env python3
"""control: one web page to run the whole installation (on the target).

    python3 control.py                      # http://192.168.7.137:8070/  (binds 0.0.0.0)
    python3 control.py --port 8070 --host 0.0.0.0
    python3 control.py --bus can0               # only one bus (default: --bus can0 can1)

CAN buses (--bus, default can0 can1, names fixed by /etc/udev/can-names.sh, see ../motor/can):
each bus has its own limits file (../motor/init_motor.limits_file: can0 -> motor_limits.json,
canN -> motor_limits_canN.json), because the motor IDs repeat from bus to bus. Motors are named
bus/id (can1/4). Health, scan, all to bottom and the mapper take every bus; init and the
acceleration run on one bus at a time (init_motor.py --port <bus>). The bridge drives the buses
of its config (motors.buses).

The page:
  - Services: start / stop / status / log of
      ai         pose_json_stream.py in the Voyager container (systemd unit axelera-autostart)  :8080
      simulator  ../motor-simulator/server.py --bind 0.0.0.0                                 :8000
      bridge     ../event_bridge/bridge.py --sink <motors|both|simulator> --ui-host 0.0.0.0 :8090
      mapper     ../event_bridge/mapper.py --host 0.0.0.0 --bus <buses>                        :8091
    with links to their pages. Copies started by hand are found too (by script + working dir, from
    /proc) and can be stopped (SIGTERM, by PID; the bridge then stops its motors).
  - Health check: ../motor/health.py --port <buses> --scan-max 30 (read-only, IDs 1..30 on every
    bus), output on the page.
  - Scan buses: on every bus, each ID 1..30 that answers (addressed 0x9A read, nothing moves) is
    added to that bus's limits file with an empty entry (no limits yet: nothing drives it until it
    is initialised); motors already in the file are kept as they are (the file is re-read and only
    added to). IDs that 2+ motors answer to (health.find_duplicates) are reported and not added.
    A missing interface is skipped. Also from the shell:
        python3 control.py --scan [--bus can0 can1]
  - Init: ../motor/init_motor.py --port <bus> --auto --id <ids...> (all motors down by hand, then one after the
    other up to their top; lower limit = bottom + margin); the page has the Enter / q / Ctrl+C
    buttons the script asks for. Acceleration / deceleration of the selected motors: read or write
    (init_motor.py --show-accel / --accel --decel), optionally written during the init.
  - All to bottom: health.py --port <buses> --action lowest (all buses together).
  - Direction (bridge): zero (deg added to the person / hand angles) and mirror (arm sweeps the
    other way round) in ../event_bridge/direction.json; a running bridge picks it up within ~1 s.
    "Zero from my hand": stand in front, raise a hand, give the angle it should point to: the zero
    is set so that it does. Left / right correction factors (gain_left / gain_right, 0.2 .. 5):
    stretch or shrink the angles on each half of the camera image (distortion, AI drift).
    Only that file is written (never config.json / layout / limits).
  - LED strip (../led_strip, USB 303a:a1b2 at /dev/led_strip): set a range <start> <stop> to a
    colour, all on / off. The port is opened on the first command and kept open (reopened after an
    unplug). Animations come later.

Screen (screen.py, unless --no-screen): the Waveshare ESP32-S3-LCD-3.16 on USB (firmware in
../esp32-s3-lcd) shows the IP and UP/DOWN of --ifaces at all times (default eth0 and the static
laptop port 10.42.0.100/24, found by its MAC: ../tools/network), plus what runs. Its
BOOT button answers the questions: short press = yes / go, hold 1.5 s = no / cancel.

Autostart (autostart.py; on by default, --no-autostart turns it off):
  1. CAN check on every bus (control.py --can-check: no lost replies, no duplicate IDs, every
     motor of the limits file answers); failed -> press = check again, hold = go on anyway
  2. "Calibrate all motors?" on the screen (press or no answer in 20 s = yes, hold = no): init_motor.py --auto
     on every bus in turn (outer ring = can0, two inner rings = can1), the screen says when to
     move the motors down and press, then shows progress bars (zeroing, then each motor going up)
  3. starts the bridge (--sink, default motors; the AI is started by systemd, not here); then the screen shows
     the status, and a press restarts the bridge if it stopped
        python3 control.py --can-check [--bus can0 can1] [-n 100]     # step 1 alone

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
SCAN_MAX_ID = 30          # health check and bus scan: IDs 1..SCAN_MAX_ID
LAN_STATIC_MAC = "00:07:32:cf:5e:b6"   # onboard port with static 10.42.0.100/24 (../tools/network)
BUSES = ["can0", "can1"]  # default --bus: fixed names from /etc/udev/can-names.sh (motor/can)
sys.path.insert(0, MOTOR_DIR)
from init_motor import limits_file   # noqa: E402  (one limits file per bus: can0 -> motor_limits.json)
from autostart import Autostart      # noqa: E402
DIRECTION_PATH = os.path.join(BRIDGE_DIR, "direction.json")     # read by event_bridge/detectors.py


# --- bridge direction (zero / mirror) -------------------------------------------------------
GAIN_RANGE = (0.2, 5.0)       # left / right correction factors (same clamp as the bridge)


def load_direction():
    d = load_json(DIRECTION_PATH, {})
    def gain(v):
        try:
            g = float(v)
        except (TypeError, ValueError):
            return 1.0
        return min(max(g, GAIN_RANGE[0]), GAIN_RANGE[1]) if g == g else 1.0
    try:
        return {"zero_deg": float(d.get("zero_deg", 0.0)) % 360.0, "mirror": bool(d.get("mirror", False)),
                "gain_left": gain(d.get("gain_left", 1.0)), "gain_right": gain(d.get("gain_right", 1.0))}
    except (TypeError, ValueError, AttributeError):
        return {"zero_deg": 0.0, "mirror": False, "gain_left": 1.0, "gain_right": 1.0}


def save_direction(zero_deg=None, mirror=None, gain_left=None, gain_right=None):
    """Change zero, mirror and / or the left / right correction factors in direction.json (other
    keys kept), atomically."""
    d = load_json(DIRECTION_PATH, {})
    d = d if isinstance(d, dict) else {}
    if zero_deg is not None:
        z = float(zero_deg)
        if z != z or z in (float("inf"), float("-inf")):
            raise ValueError("zero must be a number")
        d["zero_deg"] = round(z % 360.0, 1)
    if mirror is not None:
        d["mirror"] = bool(mirror)
    for key, v in (("gain_left", gain_left), ("gain_right", gain_right)):
        if v is not None:
            g = float(v)
            if not GAIN_RANGE[0] <= g <= GAIN_RANGE[1]:
                raise ValueError(f"{key.replace('gain_', '')} factor must be {GAIN_RANGE[0]} .. {GAIN_RANGE[1]}")
            d[key] = round(g, 3)
    tmp = DIRECTION_PATH + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=2)
    os.replace(tmp, DIRECTION_PATH)
    return load_direction()


def bridge_live():
    """What the running bridge sees now (None if it does not answer): hands, person, direction."""
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{SERVICES['bridge']['port']}/api/state", timeout=1) as r:
            s = json.load(r)
    except (OSError, ValueError):
        return None
    ctx = s.get("ctx") or {}
    on = {c["name"] for c in s.get("conditions", []) if c.get("on")}
    hands = {}
    for side, h in (ctx.get("hands") or {}).items():
        if h:
            hands[side] = {"angle": round(h["angle"], 1), "height": round(h["height"], 2),
                           "up": f"{side}_hand_up" in on}
    pa = ctx.get("person_angle")
    px = ctx.get("person_x")
    return {"hands": hands, "person_angle": None if pa is None else round(pa, 1),
            "person_x": None if px is None else round(px, 3),
            "direction": s.get("direction"), "camera_angle_range": s.get("camera_angle_range"),
            "frame_age_s": s.get("frame_age_s"),
            "motors": sorted({round(m["angle_deg"], 1) for m in s.get("motors", [])})}


def zero_from_hand(target_deg):
    """New zero so the raised hand (the higher one if both) points at target_deg now."""
    live = bridge_live()
    if live is None:
        raise RuntimeError("the bridge is not running (or not answering on its debug port)")
    if live.get("direction") is None:
        raise RuntimeError("this bridge has no direction support yet: restart it")
    up = [(h["height"], side, h) for side, h in live["hands"].items() if h["up"]]
    if not up:
        raise RuntimeError("no raised hand seen: stand in front of the camera and raise one hand")
    _, side, h = max(up)
    cur_zero = live["direction"]["zero_deg"]
    new = save_direction(zero_deg=cur_zero + float(target_deg) - h["angle"])
    return (f"{side} hand was at {h['angle']:.1f} deg, should be {float(target_deg) % 360:.1f}: "
            f"zero {cur_zero:.1f} -> {new['zero_deg']:.1f} deg")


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
        self.buf = (0, "")        # (chars dropped, the last OUT_MAX chars): offsets never shrink
        self.started = None
        self.lock = threading.Lock()

    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self, name, argv, cwd):
        with self.lock:
            if self.running():
                raise RuntimeError(f"job '{self.name}' is still running")
            self.name, self.started = name, time.time()
            self.buf = (0, f"$ {' '.join(argv[2:])}\n")
            self.p = subprocess.Popen(argv, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, start_new_session=True)
            threading.Thread(target=self._read, args=(self.p,), daemon=True).start()

    def _read(self, p):
        while True:
            b = p.stdout.read1(4096) if hasattr(p.stdout, "read1") else p.stdout.read(1)
            if not b:
                break
            self._add(b.decode(errors="replace"))
        p.wait()
        self._add(f"\n[exit code {p.returncode}]\n")

    OUT_MAX = 200000

    def _add(self, text):
        cut, out = self.buf
        out += text
        drop = max(0, len(out) - self.OUT_MAX)
        self.buf = (cut + drop, out[drop:])       # one assignment: state() never sees half of it

    def send(self, text):
        if not self.running():
            raise RuntimeError("no job running")
        self.p.stdin.write(text.encode())
        self.p.stdin.flush()

    def interrupt(self):
        if self.running():
            os.killpg(self.p.pid, signal.SIGINT)        # = Ctrl+C: the scripts stop the motors

    def state(self, since=0):
        cut, out = self.buf                     # one snapshot (the reader thread appends)
        ok = cut <= since <= cut + len(out)     # else the page missed text or has an old job: resend
        return {"name": self.name, "running": self.running(),
                "exit": None if self.p is None or self.running() else self.p.returncode,
                "len": cut + len(out), "out": out[since - cut:] if ok else out,
                "reset": not ok}


# --- motors of the limits files (for the init list) ----------------------------------------
class Motors:
    """Every bus has its own limits file (limits_file: can0 -> motor_limits.json, canN ->
    motor_limits_canN.json): the motor IDs repeat from bus to bus."""

    def __init__(self, cfg_path, layout_path, buses):
        self.cfg_path, self.layout_path, self.buses = cfg_path, layout_path, buses

    def deg_per_mm(self):
        cpt = float(load_json(self.cfg_path, {}).get("motors", {}).get("cm_per_turn", 4.0))
        return 360.0 / (cpt * 10.0)

    def motors(self):
        places = {(m.get("bus", "can0"), int(m["can_id"])): m
                  for m in load_json(self.layout_path, {"motors": []}).get("motors", [])}
        dpm = self.deg_per_mm()
        out = []
        for bus in self.buses:
            lims = load_json(limits_file(bus), {"motors": {}}).get("motors", {})
            for k, v in sorted(lims.items(), key=lambda kv: int(kv[0])):
                v = v or {}
                done = "lower_deg" in v and "upper_deg" in v      # False: scanned, not initialised
                p = places.get((bus, int(k)))
                out.append({"key": f"{bus}/{int(k)}", "bus": bus, "id": int(k),
                            "lower": v.get("lower_deg"), "upper": v.get("upper_deg"),
                            "range_mm": round((v["upper_deg"] - v["lower_deg"]) / dpm, 1) if done else None,
                            "place": p["id"] if p else None, "dmx": p.get("dmx") if p else None,
                            "written_at": v.get("written_at"), "has_limits": done})
        return out


def scan_buses(buses, max_id=SCAN_MAX_ID):
    """scan_bus on every bus; a missing interface is reported and skipped. Runs as a job."""
    code = 0
    for bus in buses:
        print(f"\n== {bus} -> {os.path.basename(limits_file(bus))}")
        if not os.path.isdir(f"/sys/class/net/{bus}"):
            print(f"{bus}: no such interface (adapter unplugged?): skipped")
            code = 1
            continue
        try:
            code = max(code, scan_bus(bus, max_id))
        except OSError as e:
            print(f"{bus}: cannot scan ({e}): skipped")
            code = 1
    return code


def scan_bus(bus, max_id=SCAN_MAX_ID, limits_path=None):
    """Scan IDs 1..max_id of ONE bus (addressed 0x9A reads, never a broadcast, nothing moves) and
    add every motor that answers and is not in that bus's limits file yet, with an empty entry."""
    from rmd import RMDMotor
    from init_motor import load_all_limits
    from health import find_duplicates

    limits_path = limits_path or limits_file(bus)
    ids = list(range(1, max_id + 1))
    print(f"scanning {bus}, IDs 1..{max_id} (status reads, nothing moves)")
    probe = RMDMotor(bus, ids[0])
    try:
        found = probe.scan_ids(ids)
    finally:
        probe.close()
    print(f"answered: {found or 'none'}")
    dups = find_duplicates(bus, found) if found else {}
    for i, (most, multi, sent) in sorted(dups.items()):
        print(f"DUPLICATE ID {bus}/{i}: {most} motors answer (2+ replies on {multi}/{sent} reads): "
              f"give one of them another ID (init_motor.py --port {bus} --id {i} --set-id N, "
              "one motor powered at a time)")
    allm = load_all_limits(limits_path)               # read after the scan: nothing written meanwhile is lost
    for i in sorted(set(dups) & set(allm)):
        print(f"motor {i}: already in {os.path.basename(limits_path)}, its limits fit only one of the motors on it")
    new = [i for i in found if i not in allm and i not in dups]
    for i in sorted(set(allm) - set(found)):
        print(f"motor {i}: in {os.path.basename(limits_path)} but did not answer (kept)")
    if not new:
        print(f"no new motor: {os.path.basename(limits_path)} unchanged"
              + (f" (duplicate IDs {sorted(dups)} are not added)" if dups else ""))
        return 1 if dups else 0
    for i in new:
        allm[i] = {}
    tmp = limits_path + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"motors": {str(k): allm[k] for k in sorted(allm)}}, f, indent=2)
    os.replace(tmp, limits_path)
    print(f"added to {os.path.basename(limits_path)}: {new} (no limits yet: run Init on them)"
          + (f"; duplicate IDs {sorted(dups)} not added" if dups else ""))
    return 1 if dups else 0


def can_check_buses(buses, reads=100, max_id=SCAN_MAX_ID):
    """Autostart CAN check (read-only, nothing moves, nothing written), every bus in turn:
    interface up, scan IDs 1..max_id, duplicate IDs (health.find_duplicates), `reads` single-try
    reads per motor without a lost reply and without foreign frames (can_check.measure), and
    every motor of the bus's limits file answers. Prints a report, then one line
    'CANCHECK {json}' for autostart.py. Exit code 0 = every bus OK."""
    import can_check
    from rmd import RMDMotor
    from init_motor import load_all_limits
    from health import find_duplicates

    res = {"ok": True, "buses": {}}
    for bus in buses:
        r = {"ok": False, "found": [], "dups": [], "lost": {}, "missing": [], "other": {}, "problems": []}
        res["buses"][bus] = r
        print(f"\n== {bus}", flush=True)
        try:
            with open(f"/sys/class/net/{bus}/flags") as f:
                up = int(f.read(), 16) & 0x1
        except OSError:
            up = None
        if not up:
            r["problems"].append("no interface" if up is None else "interface down")
            print(f"{bus}: {r['problems'][-1]}")
            res["ok"] = False
            continue
        try:
            ids = list(range(1, max_id + 1))
            probe = RMDMotor(bus, ids[0])
            try:
                found = probe.scan_ids(ids)
            finally:
                probe.close()
            print(f"answered: {found or 'none'}", flush=True)
            dups = find_duplicates(bus, found) if found else {}
            single = [i for i in found if i not in dups]
            m = can_check.measure(bus, single, reads) if single and reads > 0 else None
        except OSError as e:
            r["problems"].append(f"error: {e}")
            print(f"{bus}: {e}")
            res["ok"] = False
            continue
        r["found"], r["dups"] = single, sorted(dups)
        if m:
            can_check.report(m, reads)
            r["lost"] = {str(i): st["lost"] for i, st in m["stats"].items() if st["lost"]}
            r["other"] = {f"0x{c:03X}": k for c, k in m["other"].items()}
        r["missing"] = sorted(set(load_all_limits(limits_file(bus))) - set(found))
        if not found:
            r["problems"].append("no motor answers")
        if r["dups"]:
            r["problems"].append("duplicate ID " + " ".join(map(str, r["dups"])))
        if r["lost"]:
            r["problems"].append("lost " + ", ".join(f"id{i} {k}/{reads}" for i, k in r["lost"].items()))
        if r["other"]:
            r["problems"].append("foreign frames " + " ".join(r["other"]))
        if r["missing"]:
            r["problems"].append("missing " + " ".join(map(str, r["missing"])))
        r["ok"] = not r["problems"]
        res["ok"] = res["ok"] and r["ok"]
        print(f"{bus}: " + ("OK" if r["ok"] else "; ".join(r["problems"])), flush=True)
    print("CANCHECK " + json.dumps(res), flush=True)
    return 0 if res["ok"] else 1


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
    ap.add_argument("--bus", nargs="+", default=BUSES, metavar="BUS",
                    help=f"CAN buses (default {' '.join(BUSES)}): health, scan, all to bottom, mapper "
                         "use all of them; init / acceleration one bus at a time")
    ap.add_argument("--scan", action="store_true",
                    help=f"scan IDs 1..{SCAN_MAX_ID} on every --bus, add new motors to that bus's "
                         "limits file, exit")
    ap.add_argument("--can-check", action="store_true",
                    help="autostart CAN check on every --bus (losses, duplicate IDs, missing motors), exit")
    ap.add_argument("-n", "--check-reads", type=int, default=100,
                    help="CAN check: single-try reads per motor (default 100)")
    ap.add_argument("--autostart", action="store_true", default=True,
                    help="(default) at start: CAN check, ask on the screen whether to calibrate all "
                         "motors, then start the bridge (see autostart.py; the AI is started by systemd)")
    ap.add_argument("--no-autostart", dest="autostart", action="store_false",
                    help="no autostart: the screen only shows the status, nothing is started")
    ap.add_argument("--sink", default="motors", choices=SINKS, help="--autostart: bridge sink (default motors)")
    ap.add_argument("--ask-timeout", type=float, default=20.0,
                    help="--autostart: seconds to answer 'calibrate?' before it counts as YES (default 20)")
    ap.add_argument("--no-screen", action="store_true", help="don't drive the ESP32-S3 screen")
    ap.add_argument("--ifaces", nargs=2, default=["eth0", "mac:" + LAN_STATIC_MAC], metavar="IF",
                    help="the two interfaces the screen shows (IP + UP/DOWN): a name or mac:xx:..:xx "
                         f"(default eth0 and the static laptop port mac:{LAN_STATIC_MAC}, 10.42.0.100)")
    a = ap.parse_args()
    a.bus = list(dict.fromkeys(a.bus))
    if a.scan:
        sys.exit(scan_buses(a.bus))
    if a.can_check:
        sys.exit(can_check_buses(a.bus, a.check_reads))

    svc = Services()
    job = Job()
    SERVICES["mapper"]["args"] = SERVICES["mapper"]["args"] + ["--bus"] + a.bus
    motors = Motors(os.path.join(BRIDGE_DIR, "config.json"), os.path.join(BRIDGE_DIR, "layout_target.json"),
                    a.bus)
    leds = Leds()

    def one_bus(b):
        """(bus, [ids]) of the selected motors ("can1/4" keys): init_motor.py drives one bus."""
        sel = {}
        for key in b.get("motors") or []:
            bus, _, mid = str(key).partition("/")
            if bus not in a.bus or not mid.isdigit():
                raise ValueError(f"bad motor {key!r} (bus/id, buses {' '.join(a.bus)})")
            sel.setdefault(bus, []).append(int(mid))
        if not sel:
            raise ValueError("select at least one motor")
        if len(sel) > 1:
            raise ValueError(f"motors of {' and '.join(sel)} selected: init / acceleration run on one "
                             "bus at a time")
        (bus, ids), = sel.items()
        return bus, sorted(set(ids))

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

    def start_bridge(sink):
        if job.running():
            raise RuntimeError(f"job '{job.name}' is running: wait for it")
        leds.close()                      # the bridge drives the LED strip: hand the port over
        return svc.start("bridge", sink)

    screen = None
    if not a.no_screen:
        from screen import Screen
        screen = Screen(a.ifaces)
        screen.start()
    auto = Autostart(screen, svc, job, start_job, start_bridge, a.bus, reads=a.check_reads,
                     ask_timeout=a.ask_timeout, sink=a.sink, auto=a.autostart,
                     bridge_port=SERVICES["bridge"]["port"], ai_port=SERVICES["ai"]["port"])
    if screen or a.autostart:
        auto.start()

    def api_post(path, b):
        if path == "/api/service/start":
            if b["name"] == "bridge":
                return start_bridge(b.get("sink"))
            if SERVICES.get(b["name"], {}).get("can") and job.running():
                raise RuntimeError(f"job '{job.name}' is running: wait for it")
            return svc.start(b["name"], b.get("sink"))
        if path == "/api/service/stop":
            return svc.stop(b["name"])
        if path == "/api/health":
            argv = ["health.py", "--port", *a.bus, "--scan-max", str(SCAN_MAX_ID), "-n", str(int(b.get("n", 100)))]
            return start_job("health", argv)
        if path == "/api/scan":
            return start_job("scan bus", [os.path.join(HERE, "control.py"), "--scan", "--bus", *a.bus])
        if path == "/api/init":
            bus, ids = one_bus(b)
            argv = ["init_motor.py", "--port", bus, "--auto", "--id"] + [str(i) for i in ids]
            if b.get("set_accel"):
                argv += ["--accel", str(float(b["accel"])), "--decel", str(float(b["decel"]))]
            for k in ("speed", "max_current", "backoff", "rollback", "bottom_margin"):
                if b.get(k) not in (None, ""):
                    argv += ["--" + k.replace("_", "-"), str(float(b[k]))]
            return start_job("init", argv)
        if path == "/api/accel":
            bus, ids = one_bus(b)
            argv = ["init_motor.py", "--port", bus, "--id"] + [str(i) for i in ids]
            if b.get("write"):
                for k in ("accel", "decel"):
                    v = float(b[k])
                    if not 100 <= v <= 60000:
                        raise ValueError(f"{k} must be 100..60000 dps/s")
                    argv += ["--" + k, str(v)]
                return start_job("set acceleration", argv)
            return start_job("read acceleration", argv + ["--show-accel"])
        if path == "/api/lowest":
            argv = ["health.py", "--port", *a.bus, "--no-loss-check", "--action", "lowest", "--yes",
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
        if path == "/api/direction":
            d = save_direction(b.get("zero_deg"), b.get("mirror"), b.get("gain_left"), b.get("gain_right"))
            return (f"direction: zero {d['zero_deg']:.1f} deg, mirror {'on' if d['mirror'] else 'off'}, "
                    f"left x{d['gain_left']:.2f}, right x{d['gain_right']:.2f}")
        if path == "/api/direction/from_hand":
            return zero_from_hand(b["target_deg"])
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
                                        "can_busy": can_busy(), "buses": a.bus,
                                        "present": [x for x in a.bus if os.path.isdir(f"/sys/class/net/{x}")],
                                        "meta": {k: {x: v[x] for x in ("title", "port", "help")}
                                                 for k, v in SERVICES.items()}, "sinks": SINKS,
                                        "bridge_args": svc.args.get("bridge"), "led": leds.status(),
                                        "autostart": auto.state(),
                                        "screen": bool(screen and screen.connected)})
            if path == "/api/motors":
                lay = load_json(os.path.join(BRIDGE_DIR, "layout_target.json"), {"motors": []})
                keys = sorted({f"{m.get('bus', 'can0')}/{int(m['can_id'])}" for m in lay.get("motors", [])
                               if m.get("bus", "can0") in a.bus})
                return self._send(200, {"motors": motors.motors(), "deg_per_mm": motors.deg_per_mm(),
                                        "layout_keys": keys, "buses": a.bus})
            if path == "/api/direction":
                return self._send(200, {"direction": load_direction(), "file": os.path.exists(DIRECTION_PATH),
                                        "live": bridge_live() if svc.pids("bridge") else None})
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

#!/usr/bin/env python3
"""mapper: web page to map the real motors (bus + CAN id) onto their places on the rings.

The physical motors are not wired in ring order, so this tells the bridge which CAN id sits at
which place. The available motors are the ids in each bus's limits file (../motor: can0 ->
motor_limits.json, canN -> motor_limits_canN.json: IDs repeat from bus to bus); every place is
prefilled with an id (the file, else the simulator's default numbering). Click a place, type the id
of the motor really there (an id used elsewhere is swapped), Wiggle to check, Save. It writes the layout the bridge uses with --sink motors / both (layout_target.json); the
old file is backed up next to it first (layout_target.json.bak-YYYYmmdd-HHMMSS).

DMX lights: every place with a motor can also get the DMX start address of the RGB light on it
("dmx" in layout_target.json, 3 channels r g b; "dmx_channels" for another layout). The address
belongs to the place: it stays there when ids are swapped. "Blink" shows red, green, blue, then
white at that address through the DMX adapter (--dmx, default /dev/dmx, see ../light_bulbs): which
light it is, and whether address and channel order are right (wrong colour = wrong address/order);
every other DMX channel is black meanwhile. Overlapping addresses are refused.

Do NOT run it while bridge.py drives the motors (both would command them). Nothing moves except
on "Wiggle". Wiggle reads the angle first and refuses if the motor has no limits in its bus's
limits file or is outside them; it moves `--jog-mm` (default 10 mm, toward the
middle of the range), comes back, and always ends with stop. Only addressed frames, no broadcast.

    python3 mapper.py                         # on the target, http://127.0.0.1:8091/
    python3 mapper.py --host 0.0.0.0          # reachable from the PC: http://192.168.7.137:8091/
    python3 mapper.py --bus can0 can1         # scan several buses
    python3 mapper.py --no-can                # edit the file only (PC, no motors): type the ids
    python3 mapper.py --no-dmx                # no DMX adapter: addresses can be typed, no Blink

Standard library only.
"""
import argparse
import json
import os
import shutil
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
MOTOR_DIR = os.path.join(ROOT, "motor")
LIGHT_DIR = os.path.join(ROOT, "light_bulbs")
WEB = os.path.join(HERE, "web")
DMX_LETTERS = set("rgbwdx")          # see ../light_bulbs/lights.py

GUARD_DEG = 2.0           # refuse / stop if the motor is this far outside its limits
JOG_MAX_MM = 30.0
JOG_SPEED_MM_S = 20.0


def load_json(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except FileNotFoundError:
        if default is not None:
            return default
        raise


class Motors:
    """CAN access for scan / wiggle / stop. One lock: one CAN operation at a time."""

    def __init__(self, limits_for, deg_per_mm, timeout=0.05):
        sys.path.insert(0, MOTOR_DIR)
        from rmd import RMDMotor
        self.RMDMotor = RMDMotor
        self.limits_for, self.deg_per_mm, self.timeout = limits_for, deg_per_mm, timeout
        self.buses = {}
        self.lock = threading.Lock()

    def limits(self, bus):
        """{str(id): entry} of that bus's own limits file (IDs repeat from bus to bus)."""
        return load_json(self.limits_for(bus), {"motors": {}}).get("motors", {})

    def _motor(self, bus, cid):
        if bus not in self.buses:
            self.buses[bus] = self.RMDMotor(bus, timeout=self.timeout)
        m = self.RMDMotor.__new__(self.RMDMotor)        # shares the bus socket
        m.id, m.can, m.ser = int(cid), self.buses[bus].can, None
        return m

    def scan(self, bus):
        with self.lock:
            found = self._motor(bus, 1).scan_ids()
            lims = self.limits(bus)
            out = []
            for cid in found:
                m = self._motor(bus, cid)
                lim = lims.get(str(cid))
                item = {"bus": bus, "can_id": cid, "angle": None, "lower": None, "upper": None, "status": "ok"}
                try:
                    item["angle"] = round(m.read_multi_turn_angle(), 2)
                except (TimeoutError, IOError) as e:
                    item["status"] = f"no angle ({e})"
                if not lim or "lower_deg" not in lim or "upper_deg" not in lim:
                    item["status"] = f"no limits (run motor/init_motor.py --port {bus} --auto)"
                else:
                    item["lower"], item["upper"] = float(lim["lower_deg"]), float(lim["upper_deg"])
                    if item["angle"] is not None and not (item["lower"] - GUARD_DEG <= item["angle"]
                                                          <= item["upper"] + GUARD_DEG):
                        item["status"] = "outside limits (re-home)"
                out.append(item)
            return out

    def _go(self, m, target, lower, upper, dps, timeout):
        """Move and watch: True once within 1 deg of target. Stops if it leaves the limits."""
        m.move_absolute(target, dps)
        t0 = time.time()
        while time.time() - t0 < timeout:
            time.sleep(0.03)
            try:
                a = m.read_multi_turn_angle()
            except (TimeoutError, IOError):
                continue
            if not lower - GUARD_DEG <= a <= upper + GUARD_DEG:
                raise RuntimeError(f"angle {a:.2f} left the limits {lower:.2f}..{upper:.2f}")
            if abs(a - target) <= 1.0:
                return True
        raise RuntimeError(f"did not reach {target:.2f} deg in {timeout:.1f} s")

    def wiggle(self, bus, cid, mm):
        mm = min(max(float(mm), 1.0), JOG_MAX_MM)
        with self.lock:
            lim = self.limits(bus).get(str(cid))
            if not lim or "lower_deg" not in lim or "upper_deg" not in lim:
                raise RuntimeError(f"motor {bus}/{cid}: no limits in {self.limits_for(bus)}")
            lower, upper = float(lim["lower_deg"]), float(lim["upper_deg"])
            m = self._motor(bus, cid)
            a = m.read_multi_turn_angle()
            if not lower - GUARD_DEG <= a <= upper + GUARD_DEG:
                raise RuntimeError(f"motor {cid}: angle {a:.2f} outside limits {lower:.2f}..{upper:.2f} "
                                   f"-> not moved (re-home it)")
            d = mm * self.deg_per_mm
            # go toward the middle of the range, so it never runs into an end
            target = a + d if a + d <= upper and (a - lower) <= (upper - a) else a - d
            if not lower <= target <= upper:
                target = a + d if a + d <= upper else a - d
            if not lower <= target <= upper:
                raise RuntimeError(f"motor {cid}: range too small for a {mm:g} mm wiggle")
            back = min(max(a, lower), upper)
            dps = max(1, round(JOG_SPEED_MM_S * self.deg_per_mm))
            timeout = 2.0 + 2 * d / dps
            try:
                self._go(m, target, lower, upper, dps, timeout)
                time.sleep(0.15)
                self._go(m, back, lower, upper, dps, timeout)
            finally:
                ok = m.safe_stop()
            if not ok:
                raise RuntimeError(f"motor {cid}: stop NOT confirmed")
            return f"motor {bus}/{cid} wiggled {mm:g} mm ({a:.1f} -> {target:.1f} -> {back:.1f} deg)"

    def stop(self, bus, cid):
        with self.lock:
            return self._motor(bus, cid).safe_stop()

    def close(self):
        for b in self.buses.values():
            b.close()


class Lights:
    """DMX adapter for Blink. One lock: one blink at a time. The port is opened per blink."""

    def __init__(self, dev):
        sys.path.insert(0, LIGHT_DIR)
        from dmx import DMXPort
        self.DMXPort, self.dev = DMXPort, dev
        self.lock = threading.Lock()

    def blink(self, address, channels="rgb", on_s=0.7, off_s=0.3):
        """Red alone, green alone, blue alone, then all (white): a wrong start address or channel
        order shows at once (e.g. 'green' lighting red). The dimmer (d) stays full meanwhile,
        w lights only in the white step, x stays 0. Every other DMX channel is black."""
        check_dmx(address, channels)
        steps = [(name, [255 if c == letter or c == "d" else 0 for c in channels])
                 for name, letter in (("red", "r"), ("green", "g"), ("blue", "b")) if letter in channels]
        steps.append(("white", [255 if c in "rgbwd" else 0 for c in channels]))
        with self.lock, self.DMXPort(self.dev) as p:
            for _, vals in steps:
                p.data[:] = bytes(512)
                p.set(address, vals)
                p.hold(on_s)
                p.data[:] = bytes(512)
                p.hold(off_s)
        return (f"DMX {address}..{address + len(channels) - 1} ({channels}): "
                + " -> ".join(n for n, _ in steps))


def check_dmx(address, channels):
    if not channels or set(channels) - DMX_LETTERS:
        raise ValueError(f"dmx_channels {channels!r}: use the letters r g b w d x")
    if not 1 <= address <= 513 - len(channels):
        raise ValueError(f"DMX address {address} ({len(channels)} channels) not in 1..{513 - len(channels)}")


def build_layout(slots, assign, layer_len, old):
    """layout_target.json content: one entry per assigned slot, geometry from the slots file.
    An assign item may carry "dmx" (start address) and "dmx_channels" (default "rgb")."""
    by_id = {s["id"]: s for s in slots}
    seen_slot, seen_motor, motors = set(), set(), []
    dmx_used = {}                      # channel -> place
    for a in assign:
        s = by_id.get(a["id"])
        if s is None:
            raise ValueError(f"unknown place {a['id']!r}")
        key = (a["bus"], int(a["can_id"]))
        if a["id"] in seen_slot:
            raise ValueError(f"place {a['id']} used twice")
        if key in seen_motor:
            raise ValueError(f"motor {key[0]}/{key[1]} used twice")
        if not 1 <= key[1] <= 32:
            raise ValueError(f"CAN id {key[1]} not in 1..32")
        seen_slot.add(a["id"])
        seen_motor.add(key)
        mn = float(s.get("min_length_mm", 0.0))
        L = layer_len.get(str(s["layer"]))
        entry = {"id": s["id"], "bus": key[0], "can_id": key[1], "layer": s["layer"],
                 "angle_deg": s["angle_deg"], "radius_mm": s["radius_mm"], "min_length_mm": mn,
                 "max_length_mm": mn + float(L) if L is not None else s["max_length_mm"],
                 "current_position_mm": mn}
        if a.get("dmx") is not None:
            addr, chans = int(a["dmx"]), a.get("dmx_channels") or "rgb"
            check_dmx(addr, chans)
            for ch in range(addr, addr + len(chans)):
                if ch in dmx_used:
                    raise ValueError(f"DMX channel {ch} used by {dmx_used[ch]} and {s['id']}")
                dmx_used[ch] = s["id"]
            entry["dmx"] = addr
            if chans != "rgb":
                entry["dmx_channels"] = chans
        motors.append(entry)
    motors.sort(key=lambda m: (m["layer"], m["angle_deg"]))
    out = {k: v for k, v in old.items() if k != "motors"}
    out.setdefault("units", "mm, degrees")
    out["note"] = ("written by mapper.py. 'id' = the place (simulated sphere L<layer>@<angle>) the motor "
                   "follows; 'bus'/'can_id' = the real motor; 'dmx' = DMX start address of the RGB light "
                   "at that place ('dmx_channels', default rgb).")
    out["motors"] = motors
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layout", default=os.path.join(HERE, "layout_target.json"), help="file to edit")
    ap.add_argument("--slots", default=os.path.join(ROOT, "motor-simulator", "motors.json"),
                    help="all places (rings / angles), default the simulator's motors.json")
    ap.add_argument("--config", default=os.path.join(HERE, "config.json"),
                    help="bridge config: layer_length_mm, motors.cm_per_turn")
    ap.add_argument("--limits", default=None,
                    help="can0 limits file (default motor_limits.json; every other bus canN always "
                         "uses motor_limits_canN.json)")
    ap.add_argument("--bus", nargs="+", default=["can0"], help="CAN buses to scan (default can0)")
    ap.add_argument("--jog-mm", type=float, default=10.0, help=f"wiggle size (max {JOG_MAX_MM:g})")
    ap.add_argument("--no-can", action="store_true", help="no motors: edit the file only")
    ap.add_argument("--dmx", default="/dev/dmx", help="DMX adapter for Blink (default /dev/dmx)")
    ap.add_argument("--no-dmx", action="store_true", help="no DMX adapter: no Blink")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8091)
    a = ap.parse_args()

    cfg = load_json(a.config, {})
    layer_len = cfg.get("layer_length_mm", {})
    deg_per_mm = 360.0 / (float(cfg.get("motors", {}).get("cm_per_turn", 4.0)) * 10.0)
    slots = load_json(a.slots)["motors"]
    sys.path.insert(0, MOTOR_DIR)
    from init_motor import limits_file

    def limits_for(bus):
        return a.limits if a.limits and bus == "can0" else limits_file(bus)

    def bus_limits(bus):
        return load_json(limits_for(bus), {"motors": {}}).get("motors", {})

    motors = None if a.no_can else Motors(limits_for, deg_per_mm)
    lights = None
    if not a.no_dmx:
        if os.path.exists(a.dmx):
            lights = Lights(a.dmx)
        else:
            print(f"no DMX adapter at {a.dmx}: addresses can be edited, Blink is off", flush=True)
    write_lock = threading.Lock()

    def data():
        old = load_json(a.layout, {"motors": []})
        lims = {bus: bus_limits(bus) for bus in a.bus}            # bus -> {str(id): entry}
        # default = the simulator's numbering (bus / can_id per place), used to prefill free places
        return {"slots": [{k: s[k] for k in ("id", "layer", "angle_deg", "radius_mm")}
                          | {"def_bus": s.get("bus", "can0"), "def_id": s.get("can_id")} for s in slots],
                "layout": [{"id": m["id"], "bus": m.get("bus", "can0"), "can_id": m["can_id"],
                            "dmx": m.get("dmx"), "dmx_channels": m.get("dmx_channels", "rgb")}
                           for m in old.get("motors", [])],
                "file_exists": os.path.exists(a.layout),
                "limits": lims, "layer_length_mm": layer_len, "buses": a.bus, "can": motors is not None,
                "dmx": lights is not None, "dmx_port": a.dmx,
                "layout_path": os.path.relpath(a.layout, HERE), "jog_mm": a.jog_mm}

    def save(assign):
        with write_lock:
            old = load_json(a.layout, {})
            out = build_layout(slots, assign, layer_len, old)
            bak = None
            if os.path.exists(a.layout):
                bak = f"{a.layout}.bak-{time.strftime('%Y%m%d-%H%M%S')}"
                shutil.copy2(a.layout, bak)
            tmp = a.layout + ".tmp"
            with open(tmp, "w") as f:
                json.dump(out, f, indent=2)
                f.write("\n")
            os.replace(tmp, a.layout)
            print(f"saved {len(out['motors'])} motors to {a.layout}" + (f" (backup {bak})" if bak else ""),
                  flush=True)
            return {"ok": True, "n": len(out["motors"]), "backup": os.path.basename(bak) if bak else None}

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
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                with open(os.path.join(WEB, "mapper.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if path == "/api/data":
                return self._send(200, data())
            self._send(404, {"error": "not found"})

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
                b = json.loads(self.rfile.read(n) or b"{}")
                if path == "/api/save":
                    return self._send(200, save(b["assign"]))
                if path == "/api/blink":
                    if lights is None:
                        return self._send(400, {"ok": False, "error": f"no DMX adapter ({a.dmx})"})
                    msg = lights.blink(int(b["address"]), b.get("channels") or "rgb")
                    print(msg, flush=True)
                    return self._send(200, {"ok": True, "msg": msg})
                if path in ("/api/scan", "/api/wiggle", "/api/stop") and motors is None:
                    return self._send(400, {"ok": False, "error": "started with --no-can"})
                if path == "/api/scan":
                    res = []
                    for bus in b.get("buses") or a.bus:
                        res += motors.scan(bus)
                    return self._send(200, {"ok": True, "found": res})
                if path == "/api/wiggle":
                    msg = motors.wiggle(b["bus"], int(b["can_id"]), b.get("mm", a.jog_mm))
                    print(msg, flush=True)
                    return self._send(200, {"ok": True, "msg": msg})
                if path == "/api/stop":
                    ok = motors.stop(b["bus"], int(b["can_id"]))
                    return self._send(200, {"ok": ok, "msg": "stopped" if ok else "stop NOT confirmed"})
                self._send(404, {"error": "not found"})
            except (KeyError, ValueError, TypeError) as e:
                self._send(400, {"ok": False, "error": f"bad request: {e}"})
            except (RuntimeError, TimeoutError, OSError) as e:
                print(f"error: {e}", flush=True)
                self._send(500, {"ok": False, "error": str(e)})

    srv = ThreadingHTTPServer((a.host, a.port), Handler)
    srv.daemon_threads = True
    print(f"mapper: http://{a.host}:{a.port}/  editing {a.layout}"
          + ("  (no CAN)" if motors is None else f"  buses {' '.join(a.bus)}"), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if motors:
            motors.close()


if __name__ == "__main__":
    main()

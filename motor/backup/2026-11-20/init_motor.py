#!/usr/bin/env python3
"""init_motor: interactive setup tool for the RMD-L-4015 (RS485).

  - shows / changes the motor ID
  - jogs the motor in small steps with the arrow keys
  - stores the current position as the UPPER or LOWER position limit
    (0x20 index 0x06 / 0x07, saved in the motor's flash)

Limits are also saved to motor_limits.json (the motor can't report them back),
which limited_motor.py uses.

--auto: automatic setup without the curses UI
  1. motor off (shaft free): move it by hand to the bottom, press Enter
  2. that point is written to ROM as the motor zero (0x64 + reset) = LOWER limit 0 deg
  3. slow speed upward until the torque current exceeds --max-current (or the shaft
     stalls) = it hit something; stop, back off --backoff deg, that is the UPPER limit

Usage:  python3 init_motor.py [--port /dev/ttyUSB0 | can0] [--id N] [--baud 115200]
        python3 init_motor.py --port can0 --auto [--max-current 0.5] [--speed 30]
"""
import argparse
import curses
import json
import os
import time

from rmd import RMDMotor

LIMITS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_limits.json")
STEPS = [0.1, 0.5, 1.0, 2.0, 5.0, 10.0, 45.0, 90.0]
JOG_SPEED_DPS = 60
NO_LIMIT_POS = 2**31 - 1     # raw int32 extremes used to "remove" the limits
NO_LIMIT_NEG = -(2**31)

HELP = [
    "UP / DOWN   jog + / - one step         LEFT / RIGHT  smaller / bigger step",
    "u  set UPPER limit at current angle     d  set LOWER limit at current angle",
    "r  remove both limits (to widen them)   i  change motor ID",
    "s  stop (hold position)                 o  motor off (free shaft)     q  quit",
]


def load_limits():
    try:
        with open(LIMITS_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_limits(data):
    with open(LIMITS_FILE, "w") as f:
        json.dump(data, f, indent=2)


class App:
    def __init__(self, scr, motor: RMDMotor):
        self.scr = scr
        self.m = motor
        self.step_i = STEPS.index(1.0)
        self.msg = "Ready."
        self.limits = load_limits()
        self.model = motor.read_model()

    # --- ui helpers ------------------------------------------------------
    def put(self, y, x, text, attr=0):
        h, w = self.scr.getmaxyx()
        if 0 <= y < h:
            self.scr.addnstr(y, x, text, max(0, w - x - 1), attr)

    def ask(self, question) -> str:
        """Blocking one-line prompt at the bottom. Returns the typed string."""
        h, _ = self.scr.getmaxyx()
        curses.echo()
        self.scr.timeout(-1)
        self.scr.move(h - 1, 0)
        self.scr.clrtoeol()
        self.put(h - 1, 0, question + " ", curses.A_BOLD)
        self.scr.refresh()
        try:
            ans = self.scr.getstr().decode(errors="ignore").strip()
        finally:
            curses.noecho()
            self.scr.timeout(100)
        return ans

    def confirm(self, question) -> bool:
        return self.ask(question + " (y/n)").lower().startswith("y")

    def fmt_limit(self, key):
        v = self.limits.get(key)
        return "not set" if v is None else f"{v:.2f} deg"

    def draw(self):
        self.scr.erase()
        try:
            st = self.m.read_state()
            multi = self.m.read_multi_turn_angle()
            single = self.m.read_single_turn_angle()
            stat = self.m.read_status()
            live = (f"angle {multi:11.2f} deg   (single-turn {single:6.2f})   "
                    f"speed {st.speed_dps:5d} dps   iq {st.current_a:5.2f} A")
            info = (f"model {self.model}   ID {self.m.id}   {stat.voltage_v:.1f} V   "
                    f"{stat.temperature_c} C   error 0x{stat.error_code:04X}")
        except Exception as e:  # keep the UI alive on a missed frame
            live, info = f"read error: {e}", ""
        self.put(0, 0, "init_motor - RMD-L-4015 setup", curses.A_BOLD)
        self.put(1, 0, info)
        self.put(3, 0, live, curses.A_BOLD)
        self.put(4, 0, f"step {STEPS[self.step_i]:g} deg   jog speed {JOG_SPEED_DPS} dps")
        self.put(6, 0, f"UPPER limit: {self.fmt_limit('upper_deg')}")
        self.put(7, 0, f"LOWER limit: {self.fmt_limit('lower_deg')}")
        for i, line in enumerate(HELP):
            self.put(9 + i, 0, line)
        self.put(14, 0, self.msg, curses.A_REVERSE)
        self.scr.refresh()

    # --- actions ---------------------------------------------------------
    def jog(self, sign):
        step = STEPS[self.step_i] * sign
        self.m.move_relative(step, JOG_SPEED_DPS)
        self.msg = f"jog {step:+g} deg"

    def set_limit(self, which):
        here = self.m.wait_until_still(timeout=3)
        key = "upper_deg" if which == "upper" else "lower_deg"
        other = self.limits.get("lower_deg" if which == "upper" else "upper_deg")
        if other is not None and ((which == "upper" and here <= other) or
                                  (which == "lower" and here >= other)):
            self.msg = f"refused: {which} limit {here:.2f} must be on the right side of {other:.2f}"
            return
        if not self.confirm(f"Write {which.upper()} limit = {here:.2f} deg to motor flash?"):
            self.msg = "cancelled"
            return
        if which == "upper":
            self.m.set_max_positive_angle(here)
        else:
            self.m.set_max_negative_angle(here)
        self.limits[key] = round(here, 2)
        self.limits["motor_id"] = self.m.id
        self.limits["written_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        save_limits(self.limits)
        self.msg = f"{which.upper()} limit set to {here:.2f} deg (saved to motor + {os.path.basename(LIMITS_FILE)})"

    def remove_limits(self):
        if not self.confirm("Remove both position limits (write max range to flash)?"):
            self.msg = "cancelled"
            return
        self.m.function_control(0x06, NO_LIMIT_POS)
        self.m.function_control(0x07, NO_LIMIT_NEG)
        self.limits.pop("upper_deg", None)
        self.limits.pop("lower_deg", None)
        save_limits(self.limits)
        self.msg = "limits removed"

    def change_id(self):
        ans = self.ask(f"Current ID {self.m.read_id()}. New ID (1-32, empty = cancel):")
        if not ans:
            self.msg = "cancelled"
            return
        try:
            new = int(ans)
            if not 1 <= new <= 32:
                raise ValueError
        except ValueError:
            self.msg = f"invalid ID '{ans}'"
            return
        if not self.confirm(f"Set motor ID {self.m.id} -> {new} (saved to flash)?"):
            self.msg = "cancelled"
            return
        self.m.set_id(new)
        time.sleep(0.2)
        self.msg = f"ID is now {self.m.read_id()} (use --id {new} next time)"

    def run(self):
        curses.curs_set(0)
        self.scr.timeout(100)   # refresh display ~10x/s
        actions = {
            curses.KEY_UP: lambda: self.jog(+1),
            curses.KEY_DOWN: lambda: self.jog(-1),
            ord("u"): lambda: self.set_limit("upper"),
            ord("d"): lambda: self.set_limit("lower"),
            ord("r"): self.remove_limits,
            ord("i"): self.change_id,
        }
        while True:
            self.draw()
            k = self.scr.getch()
            if k == -1:
                continue
            try:
                if k in (ord("q"), 27):
                    self.m.stop()
                    return
                elif k == curses.KEY_LEFT:
                    self.step_i = max(0, self.step_i - 1)
                elif k == curses.KEY_RIGHT:
                    self.step_i = min(len(STEPS) - 1, self.step_i + 1)
                elif k == ord("s"):
                    self.m.stop()
                    self.msg = "stopped (holding)"
                elif k == ord("o"):
                    self.m.off()
                    self.msg = "motor off (shaft free)"
                elif k in actions:
                    actions[k]()
            except Exception as e:
                self.msg = f"error: {e}"


def auto_setup(m: RMDMotor, a):
    """--auto: zero by hand at the bottom, then find the top by driving into it."""
    print(f"model {m.read_model()}  ID {m.id}  {m.read_status()}")
    m.off()
    input("Motor OFF, shaft is free. Move it by hand to the bottom (zero) position, then press Enter...")
    print("writing current position to ROM as motor zero (0x64) and resetting the motor...")
    m.set_zero()
    zero = m.read_multi_turn_angle()
    print(f"multi-turn angle after reset: {zero:.2f} deg")
    if abs(zero) > 1.0:
        raise SystemExit(f"zero did not take effect (angle {zero:.2f}); aborting, nothing moved")
    m.set_max_negative_angle(zero)
    limits = {"motor_id": m.id, "lower_deg": round(zero, 2)}

    print(f"moving up at {a.speed} dps until current > {a.max_current} A "
          f"(max travel {a.max_travel} deg, Ctrl+C stops)")
    hit, reason = None, ""
    t0 = time.time()
    slow_since = None
    try:
        while True:
            st = m.set_speed(a.speed)          # every speed command returns the live state
            pos = m.read_multi_turn_angle()
            t = time.time() - t0
            if t > a.grace:                    # ignore the start-up acceleration current
                if abs(st.current_a) >= a.max_current:
                    hit, reason = pos, f"current {st.current_a:.2f} A"
                    break
                if abs(st.speed_dps) < 0.2 * a.speed:
                    slow_since = slow_since or time.time()
                    if time.time() - slow_since > 0.3:
                        hit, reason = pos, f"stalled (speed {st.speed_dps} dps, {st.current_a:.2f} A)"
                        break
                else:
                    slow_since = None
            if pos - zero > a.max_travel:
                reason = f"no obstacle within {a.max_travel} deg"
                break
            print(f"\r  {pos - zero:9.2f} deg  {st.speed_dps:5d} dps  {st.current_a:5.2f} A", end="", flush=True)
            time.sleep(0.01)
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        m.stop()
    print()
    if hit is None:
        raise SystemExit(f"stopped: {reason}; upper limit NOT set (lower = zero is saved in the motor)")

    upper = round(hit - a.backoff, 2)
    print(f"hit at {hit - zero:.2f} deg ({reason}); backing off {a.backoff} deg")
    m.move_absolute(upper, max(1, int(a.speed)))
    m.wait_until_still(timeout=5)
    m.stop()
    if upper <= zero:
        raise SystemExit(f"upper limit {upper:.2f} is not above zero; limits NOT saved")
    m.set_max_positive_angle(upper)
    limits.update(upper_deg=upper, written_at=time.strftime("%Y-%m-%d %H:%M:%S"))
    save_limits(limits)
    print(f"limits: lower {zero:.2f}, upper {upper:.2f} deg (range {upper - zero:.2f}) "
          f"-> motor flash + {os.path.basename(LIMITS_FILE)}. Motor holding at the upper limit.")


def main():
    global LIMITS_FILE
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--id", type=int, help="motor ID (default: ask the motor via broadcast)")
    ap.add_argument("--limits", default=LIMITS_FILE,
                    help="limits JSON to write (default motor_limits.json; use one file per motor)")
    ap.add_argument("--auto", action="store_true", help="automatic zero + find-the-top setup")
    ap.add_argument("--max-current", type=float, default=0.5,
                    help="--auto: torque current (A) that means 'hit an object' (default 0.5)")
    ap.add_argument("--speed", type=float, default=30, help="--auto: upward speed in dps (default 30)")
    ap.add_argument("--max-travel", type=float, default=5000,
                    help="--auto: stop if nothing is hit within this many deg (default 5000)")
    ap.add_argument("--backoff", type=float, default=2.0,
                    help="--auto: deg to back off from the hit point = upper limit (default 2)")
    ap.add_argument("--grace", type=float, default=0.3,
                    help="--auto: s at start where current/stall are ignored (default 0.3)")
    a = ap.parse_args()
    LIMITS_FILE = a.limits

    m = RMDMotor(a.port, a.id or 1, a.baud)
    try:
        if a.id is None:
            m.id = m.read_id()
        if a.auto:
            try:
                auto_setup(m, a)
            finally:
                m.stop()
            return
        curses.wrapper(lambda scr: App(scr, m).run())
    finally:
        m.close()


if __name__ == "__main__":
    main()

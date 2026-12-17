#!/usr/bin/env python3
"""init_motor: interactive setup tool for the RMD-L-4015 (RS485).

  - shows / changes the motor ID
  - jogs the motor in small steps with the arrow keys
  - stores the current position as the UPPER or LOWER position limit
    (0x20 index 0x06 / 0x07, saved in the motor's flash)

Limits are also saved to motor_limits.json (the motor can't report them back),
which limited_motor.py uses. The file holds one entry per motor ID
({"motors": {"2": {...}, "3": {...}}}); a save only touches the entry of the motor
being set up, the other motors' limits are kept.

Several motors on one bus: the ID is changed with 0x20/0x05 addressed to this motor
only (power-cycle the motor afterwards), never with the 0x79 broadcast, which would
give EVERY motor on the bus the new ID. Without --id the bus is scanned; if more than
one motor answers, --id is required.

Broadcast off: at start the motor's CAN ID filter is enabled (0x20/0x02 = 1, flash, active
after a power cycle), so it ignores 0x300 broadcast frames. With 2+ motors such a frame
makes them answer each other forever and floods the bus (seen 2026-11-20).
Lost CAN replies (a few % with several motors) don't abort the --auto climb: the motor is
only stopped when it does not answer for --comm-timeout seconds.

--auto: automatic setup without the curses UI
  1. motor off (shaft free): move it by hand to the bottom, press Enter
  2. that point is written to ROM as the motor zero (0x64 + reset) = LOWER limit 0 deg
  3. slow speed upward until the torque current exceeds --max-current (or the shaft
     stalls) = it hit something; stop, back off --backoff deg (20), that is the UPPER limit;
     then roll back --rollback deg (360) so the motor does not rest at the top
  The LOWER limit saved in motor_limits.json is zero + --bottom-margin deg (default 20), so no
  move is ever sent within that distance of the hand-set bottom.
--auto --id 2 26 3: several motors. All are switched off, you move ALL of them by hand to
  the bottom and press Enter once; each is zeroed, then they climb ONE AFTER THE OTHER (in
  the given order). A motor that fails is reported (asks whether to go on with the next);
  a summary is printed at the end, exit code 1 if any motor failed.
--accel / --decel DPS_S: position acceleration / deceleration (0x43, RAM + flash, 100..60000),
  written to each motor before its --auto climb. Without --auto: written to every --id and exit.
  --show-accel: print them for every --id and exit. The event bridge brakes at half the motor's
  deceleration near the ends, so a low decel means slow approaches, a high one (60000) is more
  than a loaded motor can follow (it overshoots).
--set-id (alias --new-id): change the ID without the UI (addressed 0x20/0x05, other motors
untouched, refused if the new ID is already on the bus). Also enables the CAN ID filter
(broadcast ignore). The new ID is not read back: both changes only take effect after a power
cycle. The limits entry follows the motor to the new ID.

Usage:  python3 init_motor.py [--port /dev/ttyUSB0 | can0] [--id N] [--baud 115200]
        python3 init_motor.py --id 2 --set-id 4
        python3 init_motor.py --port can0 --id 2 --auto [--max-current 0.5] [--speed 150]
        python3 init_motor.py --id 2 26 3 --auto [--bottom-margin 20] [--accel 20000 --decel 20000]
        python3 init_motor.py --id 2 3 4 --accel 20000 --decel 20000
        python3 init_motor.py --id 2 3 4 --show-accel
"""
import argparse
import curses
import json
import os
import time

from rmd import RMDMotor

LIMITS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_limits.json")


def limits_file(bus="can0"):
    """The limits JSON of one CAN bus. Motor IDs repeat from bus to bus, so each bus has its own
    file: can0 (and RS485 ports) -> motor_limits.json, any other canN -> motor_limits_canN.json."""
    d = os.path.dirname(os.path.abspath(__file__))
    if bus and bus != "can0" and bus.startswith("can") and "/" not in bus:
        return os.path.join(d, f"motor_limits_{bus}.json")
    return os.path.join(d, "motor_limits.json")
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


def load_all_limits(path=None) -> dict:
    """{motor_id: {"lower_deg", "upper_deg", "written_at"}} from the limits file.
    Also reads the old single-motor format ({"motor_id": N, "lower_deg": ...})."""
    try:
        with open(path or LIMITS_FILE) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    if "motors" in data:
        return {int(k): v for k, v in data["motors"].items()}
    if "lower_deg" in data or "upper_deg" in data:      # old format: one motor
        entry = {k: v for k, v in data.items() if k != "motor_id"}
        return {int(data.get("motor_id", 1)): entry}
    return {}


def save_motor_limits(motor_id: int, entry, path=None):
    """Store (or with entry=None remove) the limits of ONE motor; other motors are kept.
    Re-reads the file right before writing so nothing written meanwhile is lost."""
    path = path or LIMITS_FILE
    allm = load_all_limits(path)
    if entry is None:
        allm.pop(motor_id, None)
    else:
        allm[motor_id] = entry
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"motors": {str(k): allm[k] for k in sorted(allm)}}, f, indent=2)
    os.replace(tmp, path)


def get_limits(motor_id=None, path=None):
    """(motor_id, entry) for the scripts that use the limits. motor_id=None picks the
    only motor in the file; raises ValueError if missing/ambiguous/incomplete."""
    path = path or LIMITS_FILE
    allm = load_all_limits(path)
    if motor_id is None:
        if len(allm) != 1:
            raise ValueError(f"{path} has limits for motor IDs {sorted(allm) or 'none'}; pass --id")
        motor_id = next(iter(allm))
    entry = allm.get(motor_id)
    if not entry or "lower_deg" not in entry or "upper_deg" not in entry:
        raise ValueError(f"{path} has no complete limits for motor ID {motor_id} "
                         f"(have: {sorted(allm) or 'none'}); run init_motor.py --id {motor_id}")
    return motor_id, entry


class App:
    def __init__(self, scr, motor: RMDMotor):
        self.scr = scr
        self.m = motor
        self.step_i = STEPS.index(1.0)
        self.msg = "Ready."
        self.limits = load_all_limits().get(motor.id, {})
        self.model = motor.read_model()
        self.exit_msg = None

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
        self.put(7, 0, f"LOWER limit: {self.fmt_limit('lower_deg')}   "
                       f"(limits file has IDs {sorted(load_all_limits())})")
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
        self.limits["written_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        save_motor_limits(self.m.id, self.limits)
        self.msg = f"{which.upper()} limit set to {here:.2f} deg (saved to motor + {os.path.basename(LIMITS_FILE)})"

    def remove_limits(self):
        if not self.confirm("Remove both position limits (write max range to flash)?"):
            self.msg = "cancelled"
            return
        self.m.function_control(0x06, NO_LIMIT_POS)
        self.m.function_control(0x07, NO_LIMIT_NEG)
        self.limits.pop("upper_deg", None)
        self.limits.pop("lower_deg", None)
        save_motor_limits(self.m.id, None)
        self.msg = "limits removed"

    def change_id(self):
        old = self.m.id
        ans = self.ask(f"Current ID {old}. New ID (1-32, empty = cancel):")
        if not ans:
            self.msg = "cancelled"
            return
        try:
            new = int(ans)
        except ValueError:
            self.msg = f"invalid ID '{ans}'"
            return
        err = check_new_id(self.m, new)
        if err:
            self.msg = err
            return
        if not self.confirm(f"Set ID of THIS motor {old} -> {new} (flash; other motors untouched)?"):
            self.msg = "cancelled"
            return
        try:
            self.exit_msg = write_new_id(self.m, new)
        except (TimeoutError, IOError) as e:
            self.msg = f"ID write failed ({e}); nothing changed, try again"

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
        while not self.exit_msg:
            self.draw()
            k = self.scr.getch()
            if k == -1:
                continue
            try:
                if k in (ord("q"), 27):
                    self.m.safe_stop()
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
        try:
            self.m.safe_stop()          # left the loop after an ID change: hold position
        except Exception:
            pass


class SetupError(Exception):
    """One motor's --auto setup failed (the motor is stopped)."""


def auto_setup(motors, a):
    """--auto for one or more motors: all off, the user moves ALL of them by hand to the
    bottom, then each is zeroed there and, one after the other, driven up to find its top.
    Returns {motor_id: "ok ..." | "FAILED: ..."}."""
    for m in motors:
        print(f"model {m.read_model()}  ID {m.id}  {m.read_status()}")
        m.off()
    ids = ", ".join(str(m.id) for m in motors)
    input(f"Motor(s) {ids} OFF, shafts are free. Move them ALL by hand to the bottom (zero) "
          f"position, then press Enter...")
    zeros = {}
    for m in motors:
        try:
            zeros[m.id] = zero_motor(m)
        except SetupError as e:
            zeros[m.id] = e
    results = {}
    for i, m in enumerate(motors):
        print(f"\n=== motor {m.id} ({i + 1}/{len(motors)}) ===")
        if isinstance(zeros[m.id], SetupError):
            results[m.id] = f"FAILED: {zeros[m.id]}"
        else:
            try:
                upper = climb(m, zeros[m.id], a)
                results[m.id] = f"ok: {zeros[m.id]:.2f} .. {upper:.2f} deg"
            except SetupError as e:
                results[m.id] = f"FAILED: {e}"
        print(f"motor {m.id}: {results[m.id]}")
        if results[m.id].startswith("FAILED") and i < len(motors) - 1:
            ans = input("Continue with the next motor? [Enter = yes, q = stop here] ")
            if ans.strip().lower().startswith("q"):
                for rest in motors[i + 1:]:
                    results[rest.id] = "skipped"
                break
    return results


def show_accel(m: RMDMotor) -> str:
    return (f"acc {m.read_acceleration(m.ACC_POS)} / dec {m.read_acceleration(m.DEC_POS)} dps/s")


def write_accel(m: RMDMotor, acc=None, dec=None):
    """Write the position acceleration / deceleration (None = keep), print before -> after."""
    before = show_accel(m)
    if acc is not None:
        m.set_acceleration(m.ACC_POS, acc)
    if dec is not None:
        m.set_acceleration(m.DEC_POS, dec)
    print(f"motor {m.id}: {before} -> {show_accel(m)}")


def accel_only(a):
    """--accel/--decel or --show-accel without --auto: every --id, then exit."""
    m = RMDMotor(a.port, a.id[0], a.baud)
    try:
        on_bus = m.scan_ids(a.id)
        failed = [i for i in a.id if i not in on_bus]
        for mid in a.id:
            if mid in failed:
                print(f"motor {mid}: does not answer, skipped")
                continue
            m.id = mid
            try:
                if a.show_accel:
                    print(f"motor {mid}: {show_accel(m)}")
                else:
                    m.stop()                       # hold: no change while it runs a move
                    write_accel(m, a.accel, a.decel)
            except (TimeoutError, IOError, ValueError) as e:
                print(f"motor {mid}: FAILED ({e})")
                failed.append(mid)
    finally:
        m.close()
    if failed:
        raise SystemExit(f"failed: {failed}")


def zero_motor(m: RMDMotor) -> float:
    """Write the current (hand-set bottom) position as motor zero = LOWER limit."""
    print(f"motor {m.id}: writing current position to ROM as motor zero (0x64) and resetting...")
    m.set_zero()
    zero = m.read_multi_turn_angle()
    print(f"motor {m.id}: multi-turn angle after reset: {zero:.2f} deg")
    if abs(zero) > 1.0:
        raise SetupError(f"zero did not take effect (angle {zero:.2f}); nothing moved")
    m.set_max_negative_angle(zero)
    return zero


def climb(m: RMDMotor, zero: float, a) -> float:
    """Drive up from the zero until it hits something; back off, store and return the upper limit."""
    lower = round(zero + a.bottom_margin, 2)       # never driven closer to the bottom than this
    limits = {"lower_deg": lower}
    if a.accel is not None or a.decel is not None:
        try:
            write_accel(m, a.accel, a.decel)
        except (TimeoutError, IOError) as e:
            raise SetupError(f"acceleration write failed ({e}); nothing moved")
    print(f"moving up at {a.speed} dps until current > {a.max_current} A "
          f"(max travel {a.max_travel} deg, Ctrl+C stops)")
    hit, reason = None, ""
    t0 = last_ok = time.time()
    slow_since = None
    lost = 0
    try:
        while True:
            try:
                st = m.set_speed(a.speed)      # every speed command returns the live state
                pos = m.read_multi_turn_angle()
                last_ok = time.time()
            except (TimeoutError, IOError) as e:
                # lost CAN reply (already retried in rmd): keep going unless the motor has
                # been silent too long - it keeps running at the last speed meanwhile
                lost += 1
                if time.time() - last_ok > a.comm_timeout:
                    reason = f"no answer from the motor for {a.comm_timeout} s ({e})"
                    break
                slow_since = None              # no stall verdict across a gap
                continue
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
        if not m.safe_stop():
            print("\nWARNING: stop NOT confirmed by the motor - cut its power if it still moves")
    print()
    if lost:
        print(f"({lost} lost CAN exchanges during the climb, tolerated)")
    if hit is None:
        raise SetupError(f"stopped: {reason}; upper limit NOT set (lower = zero is saved in the motor)")

    upper = round(hit - a.backoff, 2)
    print(f"motor {m.id}: hit at {hit - zero:.2f} deg ({reason}); backing off {a.backoff} deg")
    m.move_absolute(upper, max(1, int(a.speed)))
    m.wait_until_still(timeout=5)
    m.safe_stop()
    if upper <= lower:
        raise SetupError(f"upper limit {upper:.2f} is not above the lower limit {lower:.2f} "
                         f"(zero + {a.bottom_margin:g} deg margin); limits NOT saved")
    m.set_max_positive_angle(upper)
    limits.update(upper_deg=upper, written_at=time.strftime("%Y-%m-%d %H:%M:%S"))
    save_motor_limits(m.id, limits)
    print(f"motor {m.id} limits: lower {lower:.2f} (zero + {a.bottom_margin:g}), upper {upper:.2f} deg "
          f"(range {upper - lower:.2f}) "
          f"-> motor flash + {os.path.basename(LIMITS_FILE)}")
    rest = round(max(lower, upper - a.rollback), 2)     # inside [lower, upper] by construction
    if rest < upper:
        print(f"motor {m.id}: rolling back {upper - rest:.2f} deg to {rest:.2f} deg "
              f"(not resting at the top)")
        m.move_absolute(rest, max(1, int(a.speed)))
        m.wait_until_still(timeout=(upper - rest) / max(1.0, a.speed) * 2 + 5)
        m.safe_stop()
    print(f"motor {m.id}: holding at {m.read_multi_turn_angle():.2f} deg")
    return upper


def check_new_id(m: RMDMotor, new: int):
    """Reason why `new` can't be used as the ID of motor m, or None if it is OK."""
    if not 1 <= new <= 32:
        return f"invalid ID {new} (1-32)"
    if new == m.id:
        return "same ID, nothing to do"
    on_bus = m.scan_ids()
    if new in on_bus:
        return f"refused: ID {new} is already used by another motor on the bus {on_bus}"
    return None


def write_new_id(m: RMDMotor, new: int) -> str:
    """Enable the CAN ID filter (CAN only) and write the new ID to THIS motor (0x20/0x05,
    addressed; never the 0x79 broadcast), then move its limits entry to the new ID.
    The new ID is not verified (it only becomes active after a power cycle).
    Raises TimeoutError/IOError if a write fails."""
    old = m.id
    flt = ""
    if m.can:
        m.set_can_filter(True)         # before the ID write: the motor still answers on `old`
        flt = "CAN ID filter on (ignores 0x300 broadcasts); "
    m.set_id(new)
    entry = load_all_limits().get(old)
    moved = ""
    if entry:                          # the limits belong to the physical motor
        save_motor_limits(new, entry)
        save_motor_limits(old, None)
        moved = f"; limits entry moved to ID {new}"
    return (f"motor {old}: {flt}ID {old} -> {new} written{moved}. Next time: --id {new}\n"
            f"please restart the motor to test changes")


def auto_multi(a):
    """--auto with several --id: check all answer, CAN filter on, then auto_setup on all."""
    motors = []
    try:
        for mid in a.id:
            motors.append(RMDMotor(a.port, mid, a.baud))
        on_bus = motors[0].scan_ids(a.id)
        missing = [i for i in a.id if i not in on_bus]
        if missing:
            raise SystemExit(f"motor ID(s) {missing} do not answer on {a.port} (found {on_bus})")
        if motors[0].can and not a.no_can_filter:
            for m in motors:
                m.set_can_filter(True)
            print(f"motors {a.id}: CAN ID filter on (ignores 0x300 broadcasts; active after power cycle)")
        try:
            results = auto_setup(motors, a)
        finally:
            for m in motors:
                try:
                    m.safe_stop()
                except Exception as e:
                    print(f"WARNING: motor {m.id} stop failed ({e})")
        print("\nsummary:")
        for mid in a.id:
            print(f"  motor {mid:3d}: {results.get(mid, 'skipped')}")
        if any(not r.startswith("ok") for r in results.values()) or len(results) < len(a.id):
            raise SystemExit(1)
    finally:
        for m in motors:
            m.close()


def main():
    global LIMITS_FILE
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--id", type=int, nargs="+",
                    help="motor ID (default: scan the bus; required if several motors answer). "
                         "With --auto several IDs may be given: all are put down by hand, then "
                         "each climbs to its top one after the other")
    ap.add_argument("--set-id", "--new-id", dest="new_id", type=int,
                    help="change the ID of motor --id to this value, enable the CAN ID filter, "
                         "and exit (no UI; needs --id; power-cycle afterwards)")
    ap.add_argument("--limits", default=None,
                    help="limits JSON (default: the one of --port: can0 -> motor_limits.json, "
                         "canN -> motor_limits_canN.json; holds all motors of that bus, keyed by ID)")
    ap.add_argument("--auto", action="store_true", help="automatic zero + find-the-top setup")
    ap.add_argument("--max-current", type=float, default=0.5,
                    help="--auto: torque current (A) that means 'hit an object' (default 0.5)")
    ap.add_argument("--speed", type=float, default=150,
                    help="--auto: upward speed in dps (default 150)")
    ap.add_argument("--max-travel", type=float, default=5000,
                    help="--auto: stop if nothing is hit within this many deg (default 5000)")
    ap.add_argument("--rollback", type=float, default=360.0,
                    help="--auto: after the setup, move down this many deg from the upper limit "
                         "so the motor does not rest at the top (default 360; 0 = stay at the top)")
    ap.add_argument("--backoff", type=float, default=20.0,
                    help="--auto: deg to back off from the hit point = upper limit (default 20)")
    ap.add_argument("--bottom-margin", type=float, default=20.0,
                    help="--auto: lower limit = zero + this many deg (default 20)")
    ap.add_argument("--accel", type=float, help="position acceleration to write, dps/s (100..60000)")
    ap.add_argument("--decel", type=float, help="position deceleration to write, dps/s (100..60000)")
    ap.add_argument("--show-accel", action="store_true", help="print acceleration/deceleration of every --id")
    ap.add_argument("--comm-timeout", type=float, default=0.5,
                    help="--auto: stop if the motor doesn't answer for this many s (default 0.5)")
    ap.add_argument("--no-can-filter", action="store_true",
                    help="don't enable the CAN ID filter (broadcast ignore) at start")
    ap.add_argument("--grace", type=float, default=0.3,
                    help="--auto: s at start where current/stall are ignored (default 0.3)")
    a = ap.parse_args()
    LIMITS_FILE = a.limits = a.limits or limits_file(a.port)
    if a.new_id is not None and a.id is None:
        ap.error("--set-id needs --id (the motor's current ID)")
    for k in ("accel", "decel"):
        v = getattr(a, k)
        if v is not None and not 100 <= v <= 60000:
            ap.error(f"--{k} must be 100..60000 dps/s")
    if a.bottom_margin < 0:
        ap.error("--bottom-margin must be >= 0")
    if (a.show_accel or a.accel is not None or a.decel is not None) and not a.auto:
        if not a.id:
            ap.error("--accel/--decel/--show-accel need --id")
        return accel_only(a)
    if a.id and len(a.id) > 1:
        if not a.auto:
            ap.error("several --id values only work with --auto")
        if len(set(a.id)) != len(a.id):
            ap.error(f"duplicate IDs in --id {a.id}")
        return auto_multi(a)

    m = RMDMotor(a.port, a.id[0] if a.id else 1, a.baud)
    try:
        if a.id is None:
            found = m.scan_ids()
            if len(found) != 1:
                raise SystemExit(f"motors answering on {a.port}: {found or 'none'}; "
                                 f"pass --id N to pick one")
            m.id = found[0]
        elif m.id not in m.scan_ids([m.id]):
            raise SystemExit(f"motor ID {m.id} does not answer on {a.port}")
        if a.new_id is not None:
            err = check_new_id(m, a.new_id)
            if err:
                raise SystemExit(err)
            try:
                print(write_new_id(m, a.new_id))
            except (TimeoutError, IOError) as e:
                raise SystemExit(f"ID write failed ({e}); nothing changed, try again")
            return
        if m.can and not a.no_can_filter:
            m.set_can_filter(True)
            print(f"motor {m.id}: CAN ID filter on (ignores 0x300 broadcasts; active after power cycle)")
        if a.auto:
            try:
                res = auto_setup([m], a)[m.id]
            finally:
                m.safe_stop()
            if not res.startswith("ok"):
                raise SystemExit(res)
            return
        app = None

        def ui(scr):
            nonlocal app
            app = App(scr, m)
            app.run()
        curses.wrapper(ui)
        if app and app.exit_msg:
            print(app.exit_msg)
    finally:
        m.close()


if __name__ == "__main__":
    main()

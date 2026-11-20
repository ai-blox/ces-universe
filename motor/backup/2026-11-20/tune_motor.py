#!/usr/bin/env python3
"""tune_motor: show / set / test / optimize the RMD motor PID gains, and save them to flash.

    python3 tune_motor.py --id 2                          show the gains (RAM = active)
    python3 tune_motor.py --id 2 --set spd_kp=0.15        write to RAM (lost at power off)
    python3 tune_motor.py --id 2 --test                   measure motion smoothness
    python3 tune_motor.py --id 2 --optimize               sweep spd_kp, pick the best stable value
    python3 tune_motor.py --id 2 --optimize --param pos_kd
    python3 tune_motor.py --id 2 --set spd_kp=0.15 --save write to flash (ROM)
    python3 tune_motor.py --id 2 --save                   save the gains now in RAM to flash

Gains: cur_kp cur_ki spd_kp spd_ki pos_kp pos_ki pos_kd.

Optimize: tries the start value x {0.5 .. 8}. Each candidate does short position moves
(up and back, --speeds, --dist deg) and a hold check. A candidate is UNSTABLE if the
motor leaves the test window (+ max(5 deg, 5% of the speed)), averages > 1.4x the commanded speed, or shakes while holding;
the sweep stops at the first unstable value above the start. The pick is the smoothest value at most
--margin (0.6) x the first unstable one, and only if it scores > 5% better than the current value
(otherwise the difference is measurement noise and the gain is left alone). The original gains are restored after every
candidate and on any error; only --save (or 'y' at the prompt) writes to flash.

Motion stays inside motor_limits.json (motor must be inside the limits to start), in a
window of --dist deg starting >= 5 deg from the lower limit. Ctrl+C stops the motor.

Bus: --port can0 (SocketCAN, default) or /dev/ttyUSB0 (RS485, --baud), --id N.
CAN must run at 1 Mbit/s: slcand -o -c -s8 /dev/ttyACM0 can0 && ip link set can0 up
"""
import argparse
import json
import statistics as stt
import sys
import time

from init_motor import LIMITS_FILE
from rmd import RMDMotor

GAINS = {"cur_kp": 1, "cur_ki": 2, "spd_kp": 4, "spd_ki": 5, "pos_kp": 7, "pos_ki": 8, "pos_kd": 9}
FACTORS = [0.5, 0.75, 1, 1.5, 2, 3, 4, 6, 8]
MIN_GAIN = 0.05          # a new value must score > 5% better than the current one
def window_slack(dps):   # deg past the test window = unstable (overshoot / oscillation)
    return max(5.0, 0.05 * dps)


class Unstable(Exception):
    pass


class Tuner:
    def __init__(self, m: RMDMotor, lower: float, upper: float, dist: float, speeds):
        self.m, self.lower, self.upper = m, lower, upper
        self.dist, self.speeds = dist, speeds
        if upper - lower < dist + 10:
            sys.exit(f"range {upper - lower:.1f} deg too small for --dist {dist}")

    # --- gains -------------------------------------------------------------
    def read(self):
        return {n: self.m.read_pid(i) for n, i in GAINS.items()}

    def write(self, gains: dict, rom=False):
        for n, v in gains.items():
            self.m.write_pid(GAINS[n], v, rom=rom)

    # --- motion ------------------------------------------------------------
    def check_inside(self):
        a = self.m.read_multi_turn_angle()
        if not self.lower - 2 <= a <= self.upper + 2:
            sys.exit(f"motor at {a:.2f} deg is outside the limits {self.lower:.2f} .. {self.upper:.2f}; "
                     "run limited_motor.py 'reset' first")
        return a

    def home(self, speed=20):
        """Go to the start of the test window (>= 5 deg above the lower limit)."""
        a = self.check_inside()
        self.a0 = min(max(a, self.lower + 5), self.upper - 5 - self.dist)
        if abs(a - self.a0) > 0.05:
            self.m.move_absolute(self.a0, speed)
            self.m.wait_until_at(self.a0, 0.1, 0.1, timeout=5 + abs(a - self.a0) / speed * 2)

    def move(self, target: float, dps: int):
        """Position move with logging.
        Returns (velocity samples over 40 ms windows, arrival delay s, overshoot deg)."""
        start = self.m.read_multi_turn_angle()
        lo_win = self.a0 - window_slack(dps)
        hi_win = self.a0 + self.dist + window_slack(dps)
        sign = 1 if target > start else -1
        over = 0.0
        self.m.move_absolute(target, dps)
        dur = abs(target - start) / dps
        t0 = time.time()
        rows, arrived = [], None
        while time.time() - t0 < dur + 0.6:
            a = self.m.read_multi_turn_angle()
            t = time.time() - t0
            over = max(over, (a - target) * sign)
            if not lo_win <= a <= hi_win or not self.lower - 2 <= a <= self.upper + 2:
                self.m.stop()
                raise Unstable(f"left the test window at {a - self.a0:+.1f} deg")
            rows.append((t, a))
            if arrived is None and abs(a - target) < 0.1:
                arrived = t
        cruise = [r for r in rows if 0.25 < r[0] < dur - 0.25] if dur > 0.7 else []
        v, j = [], 0
        for k in range(len(cruise)):
            while cruise[j][0] < cruise[k][0] - 0.04:
                j += 1
            if cruise[k][0] - cruise[j][0] > 0.03:
                v.append(abs(cruise[k][1] - cruise[j][1]) / (cruise[k][0] - cruise[j][0]))
        if abs(rows[-1][1] - target) > 0.5:
            raise Unstable(f"did not settle: {rows[-1][1] - target:+.2f} deg off target")
        return v, (arrived - dur) if arrived is not None else None, over

    def hold(self):
        iq, ang = [], []
        for _ in range(100):
            iq.append(self.m.read_state().current_a)
            ang.append(self.m.read_multi_turn_angle())
        return stt.pstdev(iq), max(ang) - min(ang)

    def measure(self, label="", verbose=True):
        """Run the test moves; returns a score (lower = smoother). Raises Unstable."""
        self.home()
        scores = []
        for dps in self.speeds:
            dist = min(self.dist, max(10.0, dps * 1.5))
            for tgt in (self.a0 + dist, self.a0):
                v, late, over = self.move(tgt, dps)
                if verbose and not v:
                    print(f"  {label}{dps:5d} dps {'up  ' if tgt > self.a0 else 'down'}: "
                          f"(short move) overshoot {over:.2f} deg")
                scores.append(over / 10)
                if not v:
                    continue
                mean, sd = stt.mean(v), stt.pstdev(v)
                stall = sum(1 for x in v if x < 0.3 * dps) / len(v)
                if mean > 1.4 * dps:
                    raise Unstable(f"{dps} dps: averaged {mean:.0f} dps (oscillating)")
                scores[-1] += sd / dps + 2 * stall
                if verbose:
                    print(f"  {label}{dps:5d} dps {'up  ' if tgt > self.a0 else 'down'}: "
                          f"speed {mean:6.1f} +/- {sd:5.1f}  min {min(v):6.1f}  stalled {stall * 100:4.1f}%  "
                          f"arrive {late if late is None else round(late, 2)} s  overshoot {over:.2f} deg")
            iq_sd, pp = self.hold()
            if iq_sd > 0.05 or pp > 0.2:
                raise Unstable(f"shaking while holding (iq sd {iq_sd:.3f} A, {pp:.2f} deg p-p)")
        if verbose:
            print(f"  {label}hold: iq sd {iq_sd:.3f} A, {pp:.3f} deg p-p   score {stt.mean(scores):.4f}")
        return stt.mean(scores)

    def optimize(self, param: str, margin: float):
        orig = self.read()
        base = orig[param]
        print(f"optimizing {param} (now {base:g}); speeds {self.speeds} dps, window {self.dist:g} deg")
        results, first_bad = [], None
        try:
            for f in FACTORS:
                val = round(base * f, 6)
                self.write({**orig, param: val})
                try:
                    s = self.measure(f"{param}={val:<8g}", verbose=False)
                    print(f"  {param} = {val:<8g} score {s:.4f}")
                    results.append((val, s))
                except Unstable as e:
                    self.m.stop()
                    print(f"  {param} = {val:<8g} UNSTABLE: {e}")
                    if val > base:          # too high: this bounds the pick, stop the sweep
                        first_bad = val
                        break               # too low: just skip it
                finally:
                    self.write(orig)
                    time.sleep(0.3)
        finally:
            self.write(orig)
            self.m.stop()
        limit = first_bad * margin if first_bad else float("inf")
        ok = [r for r in results if r[0] <= limit]
        if not ok:
            print(f"no stable value at or below {limit:g}; {param} left at {base:g}")
            return None
        best = min(ok, key=lambda r: r[1])
        note = f"first unstable {first_bad:g} x margin {margin:g} = max {limit:g}" if first_bad \
            else "no unstable value found in the sweep"
        cur = next((r[1] for r in results if r[0] == round(base, 6)), None)
        if cur is not None and best[1] > cur * (1 - MIN_GAIN):
            print(f"best {param} = {best[0]:g} (score {best[1]:.4f}) is not >{MIN_GAIN:.0%} better than "
                  f"{base:g} (score {cur:.4f}): within noise, {param} stays {base:g}")
            return None
        print(f"best {param} = {best[0]:g} (score {best[1]:.4f}; {note}); was {base:g}"
              + (f" (score {cur:.4f})" if cur is not None else ""))
        return best[0]


def parse_set(items):
    out = {}
    for it in items or []:
        try:
            n, v = it.split("=")
            n = n.strip().lower()
            if n not in GAINS:
                raise ValueError
            out[n] = float(v)
        except ValueError:
            sys.exit(f"bad --set '{it}': use NAME=VALUE with NAME in {', '.join(GAINS)}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--baud", type=int, default=115200, help="RS485 baud rate")
    ap.add_argument("--id", type=int, default=None, help="motor ID (default: from the limits file)")
    ap.add_argument("--limits", default=LIMITS_FILE, help="limits JSON written by init_motor.py")
    ap.add_argument("--set", action="append", metavar="NAME=VALUE", help="write a gain to RAM (repeatable)")
    ap.add_argument("--test", action="store_true", help="measure smoothness with the current gains")
    ap.add_argument("--optimize", action="store_true", help="sweep --param and pick the best stable value")
    ap.add_argument("--param", default="spd_kp", choices=list(GAINS), help="gain to optimize (default spd_kp)")
    ap.add_argument("--margin", type=float, default=0.6,
                    help="pick <= margin x first unstable value (default 0.6)")
    ap.add_argument("--speeds", default="10,20,45,360", help="test speeds in dps (default 10,20,45,360)")
    ap.add_argument("--dist", type=float, default=60, help="test window in deg (default 60)")
    ap.add_argument("--save", action="store_true", help="write the resulting gains to flash (ROM)")
    ap.add_argument("--yes", action="store_true", help="don't ask before saving after --optimize")
    a = ap.parse_args()

    try:
        lim = json.load(open(a.limits))
        lower, upper, file_id = lim["lower_deg"], lim["upper_deg"], lim.get("motor_id")
    except (OSError, ValueError, KeyError):
        sys.exit(f"limits needed first: run init_motor.py ({a.limits})")
    mid = a.id if a.id is not None else (file_id or 1)
    if file_id is not None and file_id != mid:
        sys.exit(f"{a.limits} holds the limits of motor ID {file_id}, not ID {mid}")
    speeds = [int(s) for s in a.speeds.split(",")]
    sets = parse_set(a.set)

    m = RMDMotor(a.port, mid, a.baud)
    try:
        t = Tuner(m, lower, upper, a.dist, speeds)
        print(f"motor ID {mid} on {a.port}: {m.read_model()}  {m.read_status()}")
        print("gains (RAM):", "  ".join(f"{n} {v:g}" for n, v in t.read().items()))
        if sets:
            t.write(sets)
            print("set (RAM):  ", "  ".join(f"{n} {v:g}" for n, v in t.read().items() if n in sets))
        save = a.save
        if a.optimize:
            best = t.optimize(a.param, a.margin)
            if best is None:
                save = False
            else:
                t.write({a.param: best})
                if not save and not a.yes:
                    try:
                        save = input(f"save {a.param} = {best:g} to flash? [y/N] ").strip().lower() == "y"
                    except EOFError:
                        save = False
                elif a.yes:
                    save = True
        if a.test or a.optimize:
            print("test with the active gains:")
            try:
                t.measure()
            except Unstable as e:
                m.stop()
                print(f"  UNSTABLE: {e}")
                save = False
        if save:
            g = t.read()
            t.write(g, rom=True)
            print("saved to flash:", "  ".join(f"{n} {v:g}" for n, v in g.items()))
        elif a.optimize or sets:
            print("not saved: RAM only, the motor's flash values come back after a power cycle")
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        try:
            m.stop()
        finally:
            m.close()


if __name__ == "__main__":
    main()

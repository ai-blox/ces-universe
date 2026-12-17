#!/usr/bin/env python3
"""loop_test: endless min <-> max endurance test of one or more motors at the same time.

All motors given with --ids move together between their own lower and upper limit (from
motor_limits.json), kept --margin cm (default 2 cm) inside each limit. Each leg uses one
random speed (cm/s) between --min-speed and --max-speed for every motor.

No polling: each target is sent once per motor (LimitedMotor.go_abs with wait=False, one
CAN exchange). The leg time is computed from the distance, the speed and each motor's
position acceleration/deceleration (trapezoid profile, read at start-up); the script
sleeps for the slowest motor + --settle, then reads each position ONCE to check the leg.

Behaviour:
  - targets are clamped to each motor's limits (no guard while moving: nothing is read)
  - refuses to start if any motor is outside its limits (use limited_motor.py 'reset')
  - if a motor is not within END_TOL_DEG of its target at the end of a leg, the script
    exits WITHOUT sending any further command (no next move, no stop)
  - a lost reply on the end-of-leg read is reported and the leg is not checked
  - Ctrl+C stops all motors

Oscillation mode (--frequency, ONE motor only, polls while oscillating): back and forth around --center (default: middle of the range)
at --speed cm/s, one target per half period, so the stroke is speed / (2 * frequency).
--frequency 2 = fixed 2 Hz; --frequency 0.5:4:0.25 = sweep 0.5 .. 4 Hz in 0.25 Hz steps,
--dwell s per step (default 10). Every --report s it prints the commanded stroke, the measured
peak-to-peak stroke and the peak torque current: at a resonance the measured stroke and/or the
current jump. The stroke is clamped to the range (minus --margin); the acceleration ramp of the
motor (accel in the motor, see limited_motor.py --accel) limits what is reached at high frequency.
At the end (or Ctrl+C) the motor is stopped.

Note: with the factory position acceleration (5000 dps/s = 55.6 cm/s^2) short ranges
never reach the high speeds; the printed peak speed shows what was actually reached.

Usage:  python3 loop_test.py --ids 2 26 [--port can0] [--min-speed 10] [--max-speed 65]
                             [--margin 2] [--pause 0.5] [--settle 0.2] [--cm-per-turn 4] [--seed N]
        python3 loop_test.py --id 1 --frequency 2 --speed 20 [--center CM] [--duration S]
        python3 loop_test.py --id 1 --frequency 0.5:4:0.25 --speed 20 [--dwell 10]
Ctrl+C to stop.
"""
import argparse
import random
import sys
import time

from init_motor import get_limits, limits_file
from limited_motor import LimitedMotor
from rmd import RMDMotor

END_TOL_DEG = 1.0   # a leg must end within this of its target, else the test aborts


def parse_freqs(text):
    """'2' -> [2.0]; '0.5:4:0.25' -> [0.5, 0.75, ..., 4.0]"""
    parts = [float(x) for x in text.split(":")]
    if len(parts) == 1:
        f = [parts[0]]
    elif len(parts) == 3 and parts[2] > 0:
        start, end, step = parts
        n = int(round((end - start) / step))
        f = [round(start + i * step, 6) for i in range(n + 1)]
    else:
        raise ValueError("use F or START:END:STEP")
    if not f or min(f) <= 0:
        raise ValueError("frequencies must be > 0")
    return f


def oscillate(lm, a, lo_cm, hi_cm):
    """Oscillation mode. Returns normally at the end; the caller stops the motor."""
    m, lower = lm.m, lm.lower
    freqs = parse_freqs(a.frequency)
    center = a.center if a.center is not None else (lo_cm + hi_cm) / 2
    if not lo_cm < center < hi_cm:
        sys.exit(f"--center {center:g} cm is outside {lo_cm:.3f} .. {hi_cm:.3f} cm")
    room = 2 * min(center - lo_cm, hi_cm - center)          # biggest stroke around the center
    dps = lm.dps(a.speed)

    print(f"going to the center {center:.3f} cm")
    final = lm.go_abs(lower + lm.deg(center), dps, guard=False, wait=True)
    if abs(final - (lower + lm.deg(center))) > END_TOL_DEG:
        print(f"NOT AT CENTER ({lm.cm(final - lower):.3f} cm) -> exiting, no further command sent")
        return
    dwell = a.dwell if len(freqs) > 1 else (a.duration or float("inf"))
    print(f"{'f Hz':>6} {'stroke cmd':>10} {'measured':>9} {'ratio':>6} {'peak A':>7} {'peak cm/s':>9}")
    for f in freqs:
        stroke = a.speed / (2 * f)
        note = ""
        if stroke > room:
            stroke, note = room, f" (clamped to the range; effective speed {room * 2 * f:.1f} cm/s)"
        top, bot = lower + lm.deg(center + stroke / 2), lower + lm.deg(center - stroke / 2)
        half = 1.0 / (2 * f)
        print(f"-- {f:g} Hz: stroke {stroke:.3f} cm{note}")
        t0 = time.perf_counter()
        # first target at t0 from the center (quarter stroke away in time), then every half period
        next_t, up = t0, True
        first = True
        win_t, pmin, pmax, peak_a, peak_v = t0, float("inf"), float("-inf"), 0.0, 0
        while time.perf_counter() - t0 < dwell:
            now = time.perf_counter()
            if now >= next_t:
                m.move_absolute(top if up else bot, dps)
                up = not up
                next_t += half / 2 if first else half
                first = False
            st = m.read_state()
            pos = m.read_multi_turn_angle()
            pmin, pmax = min(pmin, pos), max(pmax, pos)
            peak_a, peak_v = max(peak_a, abs(st.current_a)), max(peak_v, abs(st.speed_dps))
            if now - win_t >= a.report:
                p2p = lm.cm(pmax - pmin)
                print(f"{f:6.2f} {stroke:10.3f} {p2p:9.3f} {p2p / stroke:6.2f} {peak_a:7.2f} "
                      f"{lm.cm(peak_v):9.1f}", flush=True)
                win_t, pmin, pmax, peak_a, peak_v = now, float("inf"), float("-inf"), 0.0, 0
    print("done: back to the center")
    lm.go_abs(lower + lm.deg(center), dps, guard=False, wait=True)


def move_time(dist_deg: float, v: float, acc: float, dec: float) -> float:
    """Seconds for a trapezoid (or triangle) move of dist_deg at max speed v (dps)."""
    d = abs(dist_deg)
    if d == 0 or v <= 0:
        return 0.0
    if acc <= 0 or dec <= 0:                     # no ramp configured: constant speed
        return d / v
    ramp = v * v / (2 * acc) + v * v / (2 * dec)
    if d >= ramp:                                # reaches v: accel + cruise + decel
        return d / v + v / (2 * acc) + v / (2 * dec)
    vp = (2 * d * acc * dec / (acc + dec)) ** 0.5   # triangle: peak below v
    return vp / acc + vp / dec


def stop_all(motors):
    for m in motors:
        if not m.safe_stop():
            print(f"WARNING: motor {m.id}: stop NOT confirmed - cut its power if it still moves")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--baud", type=int, default=115200, help="RS485 baud rate")
    ap.add_argument("--ids", "--id", dest="ids", type=int, nargs="+", default=None, metavar="ID",
                    help="motor IDs to move together (default: the only motor in the limits file)")
    ap.add_argument("--limits", default=None,
                    help="limits JSON written by init_motor.py (default: the one of --port)")
    ap.add_argument("--cm-per-turn", type=float, default=4.0, help="cm of travel per 360 deg")
    ap.add_argument("--min-speed", type=float, default=10.0, help="lowest random speed, cm/s")
    ap.add_argument("--max-speed", type=float, default=65.0, help="highest random speed, cm/s")
    ap.add_argument("--margin", type=float, default=2.0,
                    help="stay this many cm inside each limit (default 2)")
    ap.add_argument("--pause", type=float, default=0.5, help="seconds to wait at each end")
    ap.add_argument("--settle", type=float, default=0.2,
                    help="extra seconds added to the computed leg time (default 0.2)")
    ap.add_argument("--seed", type=int, default=None, help="random seed (reproducible speeds)")
    ap.add_argument("--frequency", default=None,
                    help="oscillation mode (one motor): F Hz, or a sweep START:END:STEP")
    ap.add_argument("--speed", type=float, default=20.0,
                    help="oscillation mode: speed in cm/s (stroke = speed / (2 * frequency))")
    ap.add_argument("--center", type=float, default=None,
                    help="oscillation mode: center in cm above the lower limit (default: middle)")
    ap.add_argument("--duration", type=float, default=0,
                    help="oscillation mode, single frequency: seconds (default 0 = forever)")
    ap.add_argument("--dwell", type=float, default=10.0, help="sweep: seconds per frequency")
    ap.add_argument("--report", type=float, default=1.0, help="oscillation mode: print every N s")
    a = ap.parse_args()
    a.limits = a.limits or limits_file(a.port)

    if a.frequency is not None:
        try:
            parse_freqs(a.frequency)
        except ValueError as e:
            sys.exit(f"--frequency: {e}")
        if a.speed <= 0:
            sys.exit("--speed must be > 0")
        if a.ids and len(a.ids) != 1:
            sys.exit("--frequency works with one motor only")
    if not 0 < a.min_speed <= a.max_speed:
        sys.exit("need 0 < --min-speed <= --max-speed")
    if a.ids and len(set(a.ids)) != len(a.ids):
        sys.exit("duplicate motor ID in --ids")
    rnd = random.Random(a.seed)

    limits = {}
    try:
        for mid in (a.ids or [None]):
            got_id, lim = get_limits(mid, a.limits)
            if lim["upper_deg"] <= lim["lower_deg"]:
                sys.exit(f"motor {got_id}: bad limits: upper {lim['upper_deg']} <= lower {lim['lower_deg']}")
            limits[got_id] = (lim["lower_deg"], lim["upper_deg"])
    except ValueError as e:
        sys.exit(f"Both limits must be set first: {e}")

    print(f"motor IDs {sorted(limits)} on {a.port}, limits from {a.limits}")
    motors, lms = [], {}
    try:
        for mid, (lower, upper) in limits.items():
            m = RMDMotor(a.port, mid, a.baud)
            motors.append(m)
            lms[mid] = LimitedMotor(m, lower, upper, a.cm_per_turn)

        # per motor: travel window [lo, hi] in cm, current position, acceleration
        lo, hi, pos, acc, dec = {}, {}, {}, {}, {}
        for mid, lm in lms.items():
            rng = lm.cm(lm.range)
            lo[mid], hi[mid] = a.margin, rng - a.margin
            if hi[mid] <= lo[mid]:
                sys.exit(f"motor {mid}: --margin {a.margin} too large for range {rng:.3f} cm")
            pos[mid] = lm.rel_cm()
            acc[mid] = lm.m.read_acceleration(lm.m.ACC_POS)
            dec[mid] = lm.m.read_acceleration(lm.m.DEC_POS)
            print(f"motor {mid}: range 0 .. {rng:.3f} cm, loop {lo[mid]:.3f} <-> {hi[mid]:.3f} cm, "
                  f"now at {pos[mid]:.3f} cm, accel {acc[mid]} / decel {dec[mid]} dps/s")
            if not lm.inside():
                sys.exit(f"motor {mid} is OUTSIDE its limits ({pos[mid]:.3f} cm): "
                         "run limited_motor.py and 'reset' first. Nothing moved.")

        if a.frequency is not None:
            mid = next(iter(lms))
            try:
                oscillate(lms[mid], a, lo[mid], hi[mid])
            finally:
                stop_all(motors)
                print("motor stopped")
            return

        print(f"looping {len(lms)} motor(s) at {a.min_speed:g} .. {a.max_speed:g} cm/s, no polling")
        # first leg: all to the top unless most motors are in their upper half
        upper_half = sum(pos[i] > (lo[i] + hi[i]) / 2 for i in lms)
        to_top = upper_half * 2 <= len(lms)
        leg, t_start = 0, time.time()
        try:
            while True:
                speed = rnd.uniform(a.min_speed, a.max_speed)
                leg += 1
                print(f"leg {leg}: -> {'max' if to_top else 'min'} at {speed:.1f} cm/s")
                t_leg = 0.0
                targets = {}
                for mid, lm in lms.items():
                    tgt = hi[mid] if to_top else lo[mid]
                    targets[mid] = lm.go_abs(lm.lower + lm.deg(tgt), lm.dps(speed),
                                             guard=False, wait=False)
                    t = move_time(lm.deg(tgt - pos[mid]), lm.dps(speed), acc[mid], dec[mid])
                    t_leg = max(t_leg, t)
                time.sleep(t_leg + a.settle)

                ends = []
                for mid, lm in lms.items():
                    try:
                        now = lm.m.read_multi_turn_angle()
                    except (TimeoutError, IOError) as e:
                        ends.append(f"{mid}: ? ({e})")
                        pos[mid] = lm.cm(targets[mid] - lm.lower)
                        continue
                    pos[mid] = lm.cm(now - lm.lower)
                    if abs(now - targets[mid]) > END_TOL_DEG:
                        print(f"NOT AT TARGET: motor {mid} at {pos[mid]:.3f} cm after {t_leg + a.settle:.2f} s, "
                              f"target {lm.cm(targets[mid] - lm.lower):.3f} cm -> exiting, "
                              f"no further command sent")
                        return
                    ends.append(f"{mid}: {pos[mid]:.3f}")
                up = time.time() - t_start
                print(f"  {t_leg:.2f} s computed | at " + ", ".join(ends) +
                      f" cm | {leg} legs, {up / 60:.1f} min running")
                time.sleep(a.pause)
                to_top = not to_top
        except KeyboardInterrupt:
            stop_all(motors)
            print("\ninterrupted: motors stopped")
    finally:
        for m in motors:
            m.close()


if __name__ == "__main__":
    main()

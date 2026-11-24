#!/usr/bin/env python3
"""loop_test: endless min <-> max endurance test using LimitedMotor.

Moves between the lower and upper limit (from motor_limits.json) forever, each leg at a
random speed between --min-speed and --max-speed cm/s (default 10 .. 65 cm/s).
Every move waits for arrival (LimitedMotor.go_abs with wait=True) and prints its timing.
The ends are kept --margin cm (default 1 cm) inside each limit.

Behaviour:
  - the out-of-limits guard is OFF: overshooting a limit does not stop the motor
    (targets are still clamped to the limits; the firmware-runaway stop stays on)
  - refuses to start if the motor is outside the limits (use limited_motor.py 'reset')
  - if a leg does not end at its target, the script exits WITHOUT sending any further
    command (no next move, no stop): the motor is left as it is
  - Ctrl+C stops the motor

Note: with the factory position acceleration (5000 dps/s = 55.6 cm/s^2) short ranges
never reach the high speeds; the printed peak speed shows what was actually reached.

Usage:  python3 loop_test.py [--port can0] [--id 2] [--min-speed 10] [--max-speed 65]
                             [--margin 1] [--pause 0.5] [--cm-per-turn 4] [--seed N]
Ctrl+C to stop.
"""
import argparse
import random
import sys
import time

from init_motor import LIMITS_FILE, get_limits
from limited_motor import LimitedMotor
from rmd import RMDMotor

END_TOL_DEG = 1.0   # a leg must end within this of its target, else the test aborts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--baud", type=int, default=115200, help="RS485 baud rate")
    ap.add_argument("--id", type=int, default=None,
                    help="motor ID (default: the only motor in the limits file)")
    ap.add_argument("--limits", default=LIMITS_FILE, help="limits JSON written by init_motor.py")
    ap.add_argument("--cm-per-turn", type=float, default=4.0, help="cm of travel per 360 deg")
    ap.add_argument("--min-speed", type=float, default=10.0, help="lowest random speed, cm/s")
    ap.add_argument("--max-speed", type=float, default=65.0, help="highest random speed, cm/s")
    ap.add_argument("--margin", type=float, default=1.0,
                    help="stay this many cm inside each limit (default 1)")
    ap.add_argument("--pause", type=float, default=0.5, help="seconds to wait at each end")
    ap.add_argument("--seed", type=int, default=None, help="random seed (reproducible speeds)")
    a = ap.parse_args()

    if not 0 < a.min_speed <= a.max_speed:
        sys.exit("need 0 < --min-speed <= --max-speed")
    rnd = random.Random(a.seed)

    try:
        mid, lim = get_limits(a.id, a.limits)
        lower, upper = lim["lower_deg"], lim["upper_deg"]
    except ValueError as e:
        sys.exit(f"Both limits must be set first: {e}")
    if upper <= lower:
        sys.exit(f"bad limits: upper {upper} <= lower {lower}")

    print(f"motor ID {mid} on {a.port}, limits from {a.limits}")
    with RMDMotor(a.port, mid, a.baud) as m:
        lm = LimitedMotor(m, lower, upper, a.cm_per_turn)
        try:
            rng = lm.cm(lm.range)
            lo_cm, hi_cm = a.margin, rng - a.margin
            if hi_cm <= lo_cm:
                sys.exit(f"--margin {a.margin} too large for range {rng:.3f} cm")

            now = lm.rel_cm()
            print(f"range 0 .. {rng:.3f} cm, now at {now:.3f} cm; "
                  f"looping {lo_cm:.3f} <-> {hi_cm:.3f} cm at {a.min_speed:g} .. {a.max_speed:g} cm/s")
            if not lm.inside():
                sys.exit(f"motor is OUTSIDE the limits ({now:.3f} cm): "
                         "run limited_motor.py and 'reset' first. Nothing moved.")

            # first leg: go to the farther end so the first move is a full stroke
            target = hi_cm if now < (lo_cm + hi_cm) / 2 else lo_cm
            leg, t_start = 0, time.time()
            while True:
                speed = rnd.uniform(a.min_speed, a.max_speed)
                leg += 1
                print(f"leg {leg}: -> {'max' if target == hi_cm else 'min'} "
                      f"({target:.3f} cm) at {speed:.1f} cm/s")
                final = lm.go_abs(lower + lm.deg(target), lm.dps(speed), guard=False, wait=True)
                end_cm = lm.cm(final - lower)
                if abs(final - (lower + lm.deg(target))) > END_TOL_DEG:
                    print(f"NOT AT TARGET: leg {leg} ended at {end_cm:.3f} cm, target "
                          f"{target:.3f} cm -> exiting, no further command sent")
                    return
                up = time.time() - t_start
                print(f"  at {end_cm:.3f} cm | {leg} legs, {up / 60:.1f} min running")
                time.sleep(a.pause)
                target = lo_cm if target == hi_cm else hi_cm
        except KeyboardInterrupt:
            m.stop()
            print("\ninterrupted: motor stopped")


if __name__ == "__main__":
    main()

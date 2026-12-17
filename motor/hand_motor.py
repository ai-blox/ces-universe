#!/usr/bin/env python3
"""hand_motor: drive the RMD motor from how open one hand is.

Closed fist -> 0 deg (lower limit), open hand -> max (upper limit), linear in between.
Hand data comes from the device's /meta stream (see ../hand_open.py); the motor limits and the
out-of-limits guard come from limited_motor.py / motor_limits.json.

Tracks one hand: camera --hand (stream id), person --person, side --side (default cam 0,
person 0, right hand). If that hand is missing or not facing the camera, the motor holds its
position.

Guard: if the motor is ever past a limit by more than 2 deg but at most --max-out (15) deg, at start
or while running, it is driven back to 0 deg (lower limit) and following resumes; further out ->
stop and exit.

    python3 hand_motor.py --hand 0                 # drive the motor
    python3 hand_motor.py --hand 0 --dry-run       # print targets only, motor untouched
Ctrl+C stops the motor (it stays holding).
"""
import argparse
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))           # ../hand_open.py
from hand_open import events, facing, openness      # noqa: E402
from init_motor import get_limits, limits_file      # noqa: E402
from limited_motor import DEFAULT_SPEED_KP, GUARD_DEG, LimitedMotor, set_speed_kp   # noqa: E402


def recover(lm, rng, max_out, speed):
    """If the motor is past a limit by more than GUARD_DEG but at most max_out deg, drive it back
    to 0 deg (lower limit). Returns None when inside the limits (or recovered), else an error text."""
    pos = lm.rel()
    out = max(-pos, pos - rng, 0.0)
    if out <= GUARD_DEG:
        return None
    if out > max_out:
        return (f"motor at {pos:.2f} deg is {out:.1f} deg outside 0..{rng:.2f} (more than {max_out:g}); "
                "stopped. Run limited_motor.py and type 'reset'")
    print(f"GUARD: motor at {pos:.2f} deg is {out:.1f} deg outside the limits -> back to 0 deg "
          f"at {speed} dps", flush=True)
    final = lm.go_abs(lm.lower, speed, guard=False) - lm.lower
    if not lm.inside():
        return f"recovery failed: motor at {final:.2f} deg; stopped"
    print(f"recovered: motor at {final:.2f} deg", flush=True)
    return None


class HandFollower(threading.Thread):
    """Background reader: keeps the latest smoothed openness (0..1) of the tracked hand."""

    def __init__(self, a):
        super().__init__(daemon=True)
        self.a = a
        self.lock = threading.Lock()
        self.value = None        # smoothed openness, None until first valid hand
        self.status = "waiting for data"
        self.t_seen = 0.0

    def run(self):
        a, ema, was_ok = self.a, None, False
        for m in events(a.url):
            if m["stream_id"] != a.hand:
                continue
            h = None
            for p in m.get("persons", []):
                if p.get("id") == a.person:
                    h = (p.get("hands") or {}).get(a.side)
            if h is None:
                status, ok = "no hand", False
            else:
                hyst = 0.07 if was_ok else 0.0
                ok, why, ratio, palm = facing(h["keypoints"], a.min_spread - hyst, a.max_spread + hyst, a.min_palm)
                if ok and h.get("score", 1.0) < a.min_score:
                    ok, why = False, "low score"
                status = "ok" if ok else f"{why} (spread {ratio:.2f}, palm {palm:.0f}px)"
            was_ok = ok
            with self.lock:
                self.status = status
                if ok:
                    v, _ = openness(h["keypoints"])
                    ema = v if ema is None else a.smooth * ema + (1 - a.smooth) * v
                    self.value, self.t_seen = ema, time.time()

    def get(self):
        with self.lock:
            return self.value, self.status, self.t_seen


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hand", type=int, default=0, help="camera / stream id to follow")
    ap.add_argument("--person", type=int, default=0)
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--url", default="http://192.168.7.137:8080")
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--id", type=int, default=None, help="motor ID (default: the only motor in the limits file)")
    ap.add_argument("--limits", default=None,
                    help="limits JSON written by init_motor.py (default: the one of --port)")
    ap.add_argument("--speed-kp", type=float, default=DEFAULT_SPEED_KP,
                    help="speed-loop KP written to motor RAM for this run (default 0 = motor's flash value)")
    ap.add_argument("--speed", type=int, default=720, help="max motor speed, dps")
    ap.add_argument("--rate", type=float, default=20, help="motor commands per second")
    ap.add_argument("--deadband", type=float, default=2.0, help="ignore target changes smaller than this (deg)")
    ap.add_argument("--closed-at", type=float, default=0.2, help="openness at/below -> 0 deg")
    ap.add_argument("--open-at", type=float, default=0.85, help="openness at/above -> max deg")
    ap.add_argument("--invert", action="store_true", help="open hand -> 0 deg, fist -> max")
    ap.add_argument("--smooth", type=float, default=0.3, help="EMA factor 0..1")
    ap.add_argument("--min-spread", type=float, default=0.45)
    ap.add_argument("--max-spread", type=float, default=1.4)
    ap.add_argument("--min-palm", type=float, default=15)
    ap.add_argument("--min-score", type=float, default=0.5)
    ap.add_argument("--max-out", type=float, default=15.0,
                    help="if past a limit by up to this (deg), go back to 0 deg; further -> stop")
    ap.add_argument("--recover-speed", type=int, default=180, help="speed of the move back to 0 deg, dps")
    ap.add_argument("--dry-run", action="store_true", help="do not talk to the motor")
    a = ap.parse_args()
    a.limits = a.limits or limits_file(a.port)

    try:
        mid, lim = get_limits(a.id, a.limits)
    except ValueError as e:
        sys.exit(str(e))
    lower, upper = lim["lower_deg"], lim["upper_deg"]
    rng = upper - lower

    def target_deg(v):
        f = (v - a.closed_at) / (a.open_at - a.closed_at)
        f = min(1.0, max(0.0, f))
        return (1.0 - f if a.invert else f) * rng

    follower = HandFollower(a)
    follower.start()

    motor = None
    if not a.dry_run:
        from rmd import RMDMotor
        motor = RMDMotor(a.port, mid)
        lm = LimitedMotor(motor, lower, upper)
        set_speed_kp(motor, a.speed_kp)
        err = recover(lm, rng, a.max_out, a.recover_speed)
        if err:
            motor.stop()
            motor.close()
            sys.exit(err)
    print(f"following cam{a.hand} person{a.person} {a.side} hand -> motor 0..{rng:.1f} deg "
          f"({'dry run' if a.dry_run else f'{a.speed} dps'}); Ctrl+C to stop", flush=True)

    last_cmd, last_print, last_status = None, 0.0, None
    period = 1.0 / a.rate
    try:
        while True:
            t = time.time()
            v, status, _seen = follower.get()
            pos = None
            if motor is not None:
                pos = lm.rel()
                if not -GUARD_DEG <= pos <= rng + GUARD_DEG:
                    motor.stop()
                    err = recover(lm, rng, a.max_out, a.recover_speed)
                    if err:
                        sys.exit(err)
                    last_cmd = None          # resend the hand target after the recovery
                    pos = lm.rel()
            tgt = None
            if status == "ok" and v is not None:
                tgt = target_deg(v)
                if last_cmd is None or abs(tgt - last_cmd) >= a.deadband:
                    if motor is not None:
                        motor.move_absolute(lower + tgt, a.speed)
                    last_cmd = tgt
            if status != last_status or t - last_print >= (0.2 if status == "ok" else 2.0):
                last_print, last_status = t, status
                if status == "ok":
                    bar = "#" * round(v * 20)
                    print(f"hand [{bar:<20s}] {v * 100:3.0f}%  -> target {last_cmd:6.1f} deg"
                          + ("" if pos is None else f"  motor {pos:6.1f} deg"), flush=True)
                else:
                    print(f"hand: {status} -> holding"
                          + ("" if pos is None else f" at {pos:6.1f} deg"), flush=True)
            time.sleep(max(0.0, period - (time.time() - t)))
    except KeyboardInterrupt:
        print()
    finally:
        if motor is not None:
            motor.stop()
            print(f"stopped at {lm.rel():.1f} deg")
            motor.close()


if __name__ == "__main__":
    main()

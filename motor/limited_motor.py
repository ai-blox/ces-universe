#!/usr/bin/env python3
"""limited_motor: software-enforced position limits for the RMD-L-4015, in cm.

The firmware does not apply the 0x20/0x06-0x07 limits on this unit, so this demo
reads the limits from motor_limits.json (written by init_motor.py) and clamps
every target itself.

Units: positions in cm ABOVE the lower limit (0 cm = lower limit), speeds in cm/s.
Scale: one motor turn (360 deg) = 4 cm by default (--cm-per-turn), so 1 cm = 90 deg.

Prompt commands:
    1.5         go to 1.5 cm above the lower limit (current speed)
    1.5 2       go to 1.5 cm at 2 cm/s
    +0.5 / -0.5 move up / down by 0.5 cm
    s 2         set speed to 2 cm/s
    min / max   go to the lower / upper limit
    reset (r)   back to the lower limit at full speed, speed back to default.
                Works even when the motor is outside the limits (no guard).
    (empty)     show position
    q           quit
Ctrl+C during a move stops the motor.

Acceleration: the motor ramps speed up/down at the position acceleration
(read at start-up). With the factory 5000 dps/s (55.6 cm/s^2) a 24 cm move peaks
at ~38 cm/s and averages ~18 cm/s. --accel CM_S2 writes a new position
acceleration + deceleration (saved in the motor's flash; max 60000 dps/s = 667 cm/s^2).

Default: a move command returns at once (one CAN frame, no polling); the next target
replaces the running move. Only the clamp to the limits protects the motor then (no
guard/runaway watch, no timing). +/- are relative to the last target. reset always waits.
--poll-verify: wait for each move, polling the motor until it is at the target and still;
stops it if it leaves the limits, prints the timing, and +/- use the measured position.

Bus / motor: --port can0 (SocketCAN, default) or --port /dev/ttyUSB0 (RS485, --baud),
--id N (default: the only motor in the limits file), --limits FILE (default
motor_limits.json next to this script; it holds the limits of every motor, keyed by ID).

Usage:  python3 limited_motor.py [--port can0] [--id 2] [--limits FILE]
                                 [--cm-per-turn 4] [--speed 4] [--full-speed CM_S] [--accel CM_S2] [--poll-verify]
"""
import argparse
import math
import sys
import time

from init_motor import get_limits, limits_file
from rmd import RMDMotor

GUARD_DEG = 2.0           # stop the motor if it ever goes this far past a limit
ARRIVE_DEG = 0.1          # "at target" tolerance
# Speed-loop KP: factory 0.05 sticks/slips at low speed; 0.15 is smooth from 10 to 1000 dps,
# 0.3 and up oscillates (2026-11-18). 0.15 is saved in the motor's flash (tune_motor.py), so the
# default is to leave the motor's value alone; --speed-kp X writes X to RAM for this run.
DEFAULT_SPEED_KP = 0
MAX_DPS = 65535           # uint16 speed field of the position command
DEFAULT_FULL_DPS = 6000   # full speed used by reset when --full-speed is not given


class LimitedMotor:
    """Positions are handled in degrees internally; cm only for display/input."""

    def __init__(self, motor: RMDMotor, lower: float, upper: float, cm_per_turn: float = 4.0):
        self.m, self.lower, self.upper = motor, lower, upper
        self.range = upper - lower
        self.cm_per_deg = cm_per_turn / 360.0

    # --- unit conversion ---------------------------------------------------
    def cm(self, deg: float) -> float:
        return deg * self.cm_per_deg

    def deg(self, cm: float) -> float:
        return cm / self.cm_per_deg

    def dps(self, cm_s: float) -> int:
        return max(1, min(MAX_DPS, round(self.deg(cm_s))))

    # --- position ----------------------------------------------------------
    def rel(self) -> float:
        """Degrees above the lower limit."""
        return self.m.read_multi_turn_angle() - self.lower

    def rel_cm(self) -> float:
        return self.cm(self.rel())

    def inside(self) -> bool:
        return -GUARD_DEG <= self.rel() <= self.range + GUARD_DEG

    def clamp(self, target: float) -> float:
        """The target clamped to [lower, upper] (refused if anything is not finite). Every
        command goes through here: go_abs, and the bridge's batched commands (can_batch)."""
        if not (math.isfinite(target) and math.isfinite(self.lower) and math.isfinite(self.upper)
                and self.lower <= self.upper):
            raise ValueError(f"refused: target {target} / limits {self.lower}..{self.upper}")
        clamped = min(max(target, self.lower), self.upper)
        if clamped != target:
            print(f"  clamped to limit: {self.cm(target - self.lower):.3f} -> "
                  f"{self.cm(clamped - self.lower):.3f} cm")
        return clamped

    def go_abs(self, target: float, speed_dps: int, guard: bool = True, wait: bool = True) -> float:
        """Move to an absolute angle (deg), clamped to [lower, upper].

        wait=True: watch the move until the motor is at the target and still, then return
        the final angle. guard=False skips the out-of-limits stop (used by reset); a forced
        move is still stopped if the motor runs AWAY from the target (firmware runaway).

        wait=False: send the target and return it immediately (one CAN exchange, no
        polling). The motor runs the move by itself and a new target replaces the old
        one mid-move. Safety is then only the clamp to [lower, upper]: no guard/runaway
        watch and no timing printout."""
        clamped = self.clamp(target)
        if not wait:
            self.m.move_absolute(clamped, speed_dps)
            return clamped
        a_start = self.m.read_multi_turn_angle()
        start_dist = abs(clamped - a_start)
        t0 = time.time()
        arrived = None             # seconds until first within 0.1 deg of target
        self.m.move_absolute(clamped, speed_dps)
        timeout = 5 + start_dist / max(speed_dps, 1) * 3
        still = 0
        peak_dps = 0
        try:
            while time.time() - t0 < timeout:
                a = self.m.read_multi_turn_angle()
                spd = self.m.read_state().speed_dps
                peak_dps = max(peak_dps, abs(spd))
                if not guard and abs(clamped - a) > start_dist + 30:
                    self.m.stop()
                    print(f"  RUNAWAY: moving away from target (at {self.cm(a - self.lower):.3f} cm), stopped")
                    break
                if guard and (a > self.upper + GUARD_DEG or a < self.lower - GUARD_DEG):
                    self.m.stop()
                    print(f"  GUARD: at {self.cm(a - self.lower):.3f} cm, outside limits, stopped")
                    break
                # done: within tolerance and the motor reports speed 0 twice in a row (~5 ms)
                if abs(a - clamped) < ARRIVE_DEG:
                    if arrived is None:
                        arrived = time.time() - t0
                    still = still + 1 if spd == 0 else 0
                    if still >= 2:
                        break
                else:
                    still = 0
                # no sleep: the two CAN exchanges above already pace the loop (~2-3 ms)
        except KeyboardInterrupt:
            self.m.stop()
            print("\n  interrupted: stopped")
        total = time.time() - t0
        final = self.m.read_multi_turn_angle()
        moved_cm = self.cm(abs(final - a_start))
        if arrived is not None:
            avg = moved_cm / arrived if arrived > 0 else 0.0
            print(f"  time: {arrived:.2f} s to reach target ({total:.2f} s until stopped), "
                  f"moved {moved_cm:.3f} cm, avg {avg:.2f} cm/s, peak {self.cm(peak_dps):.1f} cm/s")
        else:
            print(f"  time: {total:.2f} s, target NOT reached, moved {moved_cm:.3f} cm")
        self.last_time_s = arrived if arrived is not None else total
        return final

    def go_cm(self, cm_above_min: float, speed_cm_s: float, wait: bool = True) -> float:
        """Move to a position in cm above the lower limit. Returns final (or target) angle."""
        return self.go_abs(self.lower + self.deg(cm_above_min), self.dps(speed_cm_s), wait=wait)


def set_speed_kp(m: RMDMotor, kp: float):
    """Write the speed-loop KP to RAM (not flash: a power cycle restores the motor's value)."""
    if kp > 0:
        m.write_pid(m.PID_SPD_KP, kp)
    kp = m.read_pid(m.PID_SPD_KP)
    print(f"speed-loop KP {kp:g}" + (" (factory value: low-speed stick-slip, see tune_motor.py)"
                                     if abs(kp - 0.05) < 1e-6 else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="can0", help="can0 (SocketCAN) or /dev/ttyUSB0 (RS485)")
    ap.add_argument("--baud", type=int, default=115200, help="RS485 baud rate")
    ap.add_argument("--id", type=int, default=None,
                    help="motor ID 1..32 (default: the only motor in the limits file)")
    ap.add_argument("--limits", default=None,
                    help="limits JSON written by init_motor.py (default: the one of --port)")
    ap.add_argument("--speed-kp", type=float, default=DEFAULT_SPEED_KP,
                    help="speed-loop KP written to motor RAM for this run "
                         "(default 0 = use the motor's flash value; tune with tune_motor.py)")
    ap.add_argument("--cm-per-turn", type=float, default=4.0, help="cm of travel per 360 deg")
    ap.add_argument("--speed", type=float, default=4.0, help="initial speed in cm/s")
    ap.add_argument("--full-speed", type=float, default=None,
                    help=f"reset speed in cm/s (default: {DEFAULT_FULL_DPS} dps)")
    ap.add_argument("--poll-verify", action="store_true",
                    help="wait for each move: poll until at target and still, stop on leaving "
                         "the limits, print timing (default: send the target and return at once)")
    ap.add_argument("--accel", type=float, default=None,
                    help="write position acceleration/deceleration in cm/s^2 (flash)")
    a = ap.parse_args()
    a.limits = a.limits or limits_file(a.port)

    try:
        mid, lim = get_limits(a.id, a.limits)
        lower, upper = lim["lower_deg"], lim["upper_deg"]
    except ValueError as e:
        sys.exit(f"Both limits must be set first: {e}")
    if not 1 <= mid <= 32:
        sys.exit(f"bad motor ID {mid} (1..32)")
    if upper <= lower:
        sys.exit(f"bad limits: upper {upper} <= lower {lower}")

    print(f"motor ID {mid} on {a.port}, limits from {a.limits}")
    with RMDMotor(a.port, mid, a.baud) as m:
        lm = LimitedMotor(m, lower, upper, a.cm_per_turn)
        set_speed_kp(m, a.speed_kp)
        full_cm_s = a.full_speed if a.full_speed is not None else lm.cm(DEFAULT_FULL_DPS)
        rng = lm.cm(lm.range)
        print(f"scale: {a.cm_per_turn:g} cm per turn (1 cm = {lm.deg(1):.1f} deg)")
        acc = m.read_acceleration(m.ACC_POS)
        dec = m.read_acceleration(m.DEC_POS)
        if a.accel is not None:
            want = max(100, min(60000, round(lm.deg(a.accel))))
            if (acc, dec) != (want, want):
                m.set_acceleration(m.ACC_POS, want)
                m.set_acceleration(m.DEC_POS, want)
                acc = m.read_acceleration(m.ACC_POS)
                dec = m.read_acceleration(m.DEC_POS)
                print(f"position acceleration written to motor flash: {want} dps/s")
        print(f"position accel {lm.cm(acc):.1f} cm/s^2, decel {lm.cm(dec):.1f} cm/s^2 "
              f"({acc} / {dec} dps/s)")
        print(f"limits: lower {lower:.2f} deg, upper {upper:.2f} deg -> range 0 .. {rng:.3f} cm")
        now = lm.rel_cm()
        print(f"now at {now:.3f} cm above lower limit")
        if not lm.inside():
            print(f"WARNING: motor is OUTSIDE the limits ({now:.3f} cm, allowed 0 .. {rng:.3f}).\n"
                  "Type 'reset' to force it back to the lower limit "
                  f"({abs(now):.1f} cm of travel), or re-run init_motor.py to set new limits.")

        speed = a.speed
        target_cm = None            # last commanded target (default mode: base for +/-)
        usage = "<cm> [cm/s] | +<cm> | -<cm> | s <cm/s> | min | max | reset | q"
        print(f"\nPositions in cm above the lower limit (0 cm). Range 0 .. {rng:.3f} cm, "
              f"speed {speed:g} cm/s.")
        print("Enter: " + usage)
        while True:
            try:
                line = input(f"[{lm.rel_cm():.3f} cm | {speed:g} cm/s] > ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                continue
            if line in ("q", "quit", "exit"):
                break
            if line in ("r", "reset"):
                speed = a.speed
                dist = abs(lm.rel_cm())
                print(f"  reset: {dist:.2f} cm to go at {full_cm_s:.1f} cm/s "
                      f"(~{dist / full_cm_s:.1f} s at full speed, Ctrl+C to stop)")
                final = lm.go_abs(lower, lm.dps(full_cm_s), guard=False)
                target_cm = None
                print(f"  reset: at {lm.cm(final - lower):.3f} cm (lower limit), speed {speed:g} cm/s")
                continue
            if not lm.inside():
                print("  outside the limits: only 'reset' or 'q' allowed")
                continue
            parts = line.split()
            try:
                if parts[0] in ("s", "speed"):
                    new = float(parts[1])
                    if new <= 0:
                        raise ValueError
                    speed = new
                    print(f"  speed = {speed:g} cm/s ({lm.dps(speed)} dps)")
                    continue
                if parts[0] == "min":
                    target = 0.0
                elif parts[0] == "max":
                    target = rng
                elif parts[0][0] in "+-":
                    base = target_cm if (not a.poll_verify and target_cm is not None) else lm.rel_cm()
                    target = base + float(parts[0])
                else:
                    target = float(parts[0])
                if len(parts) > 1:
                    new = float(parts[1])
                    if new <= 0:
                        raise ValueError
                    speed = new
            except (ValueError, IndexError):
                print("  ? use: " + usage)
                continue
            final = lm.go_cm(target, speed, wait=a.poll_verify)
            target_cm = lm.cm(final - lower)
            print(f"  {'at' if a.poll_verify else '-> target'} {target_cm:.3f} cm")


if __name__ == "__main__":
    main()

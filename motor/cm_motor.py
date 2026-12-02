"""cm_motor: LimitedMotor = software position limits in cm (used by loop_test.py and
hand_motor.py). Moved here unchanged from limited_motor.py, which is now a degrees-only
debug tool.

Units: positions in cm ABOVE the lower limit (0 cm = lower limit), speeds in cm/s.
Scale: one motor turn (360 deg) = 4 cm by default, so 1 cm = 90 deg.
"""
import time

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

    def go_abs(self, target: float, speed_dps: int, guard: bool = True, wait: bool = True) -> float:
        """Move to an absolute angle (deg), clamped to [lower, upper].

        wait=True: watch the move until the motor is at the target and still, then return
        the final angle. guard=False skips the out-of-limits stop (used by reset); a forced
        move is still stopped if the motor runs AWAY from the target (firmware runaway).

        wait=False: send the target and return it immediately (one CAN exchange, no
        polling). The motor runs the move by itself and a new target replaces the old
        one mid-move. Safety is then only the clamp to [lower, upper]: no guard/runaway
        watch and no timing printout."""
        clamped = min(max(target, self.lower), self.upper)
        if clamped != target:
            print(f"  clamped to limit: {self.cm(target - self.lower):.3f} -> "
                  f"{self.cm(clamped - self.lower):.3f} cm")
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

"""homing: find the mechanical ends of a motor by driving into them.

seek_end() runs the motor in speed mode (0xA2: not clamped by any limits in the motor flash)
toward an end until the torque current reaches max_current or the shaft stalls, stops it and
returns where it came to rest. There are no position moves here.

Limits are never written to the motor; they live in motor_limits.json only. But the firmware
clamps every 0xA4 position move to the limits stored in its flash (by older versions), so a move
to a valid target can go to the wrong end and press into the stop. clear_flash_limits() sets
them to the widest range; every homing run (--auto, home) calls it first. The counter is only
re-zeroed (0x64 flash write + reset) when it is in a problematic range (needs_zero).
"""
import time

from rmd import RMDMotor

NO_LIMIT_POS = 2**31 - 1      # raw int32 extremes used to "remove" old flash limits
NO_LIMIT_NEG = -(2**31)


class HomingError(RuntimeError):
    pass


def confirm(msg: str):
    """Wait for the user: Enter = go on, q = abort."""
    try:
        ans = input(f"{msg} [Enter = yes, q = abort] ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        ans = "q"
    if ans.startswith("q"):
        raise HomingError("aborted by the user")


def needs_zero(lower_deg: float, travel_deg: float) -> bool:
    """True if a range from lower_deg, travel_deg long, leaves the safe counter range."""
    safe = RMDMotor.SAFE_MULTI_TURN_DEG
    return abs(lower_deg) > safe or abs(lower_deg + travel_deg) > safe


def clear_flash_limits(m: RMDMotor):
    """Widest range in the motor flash, so the firmware never clamps a position move."""
    print(f"motor {m.id}: clearing the position limits in the motor flash (firmware clamps moves to them)")
    m.function_control(0x06, NO_LIMIT_POS)
    m.function_control(0x07, NO_LIMIT_NEG)


def seek_end(m: RMDMotor, direction: int, speed=150.0, max_current=0.5, max_travel=5000.0,
             grace=0.3, comm_timeout=0.5, stall_s=0.3) -> float:
    """Run at `speed` dps toward direction (+1 up, -1 down) until |iq| >= max_current or the
    shaft stalls, then stop (holding). Returns the angle where the motor came to rest.
    Raises HomingError if nothing was hit or the motor stopped answering."""
    word = "up" if direction > 0 else "down"
    start = m.read_multi_turn_angle()
    print(f"seeking {word} from {start:.2f} deg at {speed:g} dps until {max_current:g} A or stall "
          f"(max {max_travel:g} deg, Ctrl+C stops)")
    reason, hit = "", False
    t0 = last_ok = time.time()
    slow_since = None
    try:
        while True:
            try:
                st = m.set_speed(direction * speed)     # returns the live state
                pos = m.read_multi_turn_angle()
                last_ok = time.time()
            except (TimeoutError, IOError) as e:        # lost reply: motor keeps its speed
                if time.time() - last_ok > comm_timeout:
                    reason = f"no answer from the motor for {comm_timeout} s ({e})"
                    break
                slow_since = None
                continue
            if time.time() - t0 > grace:                # ignore the start-up acceleration
                if abs(st.current_a) >= max_current:
                    hit, reason = True, f"current {st.current_a:+.2f} A at {pos:.2f} deg"
                    break
                if abs(st.speed_dps) < 0.2 * speed:
                    slow_since = slow_since or time.time()
                    if time.time() - slow_since > stall_s:
                        hit, reason = True, f"stalled at {pos:.2f} deg ({st.current_a:+.2f} A)"
                        break
                else:
                    slow_since = None
            if abs(pos - start) > max_travel:
                reason = f"no end within {max_travel:g} deg"
                break
            print(f"\r  {pos:10.2f} deg  {st.speed_dps:5d} dps  {st.current_a:+5.2f} A ",
                  end="", flush=True)
            time.sleep(0.01)
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        print()
        if not m.safe_stop():
            print("WARNING: stop NOT confirmed by the motor - cut its power if it still moves")
    if not hit:
        raise HomingError(f"seeking {word}: {reason}")
    time.sleep(0.5)                                     # let it settle after the stop
    rest = m.read_multi_turn_angle()
    print(f"{word} end hit ({reason}), motor at rest at {rest:.2f} deg")
    return rest


def rehome(m: RMDMotor, lower: float, upper: float, **seek_kw):
    """Re-find the bottom of a motor whose range is known (the counter moved after a power
    cycle/reset) and, after the user validates, return the limits shifted to it (range kept).
    The caller saves them. The motor is left holding at the bottom."""
    clear_flash_limits(m)
    bottom = seek_end(m, -1, max_travel=(upper - lower) * 1.2 + 360, **seek_kw)
    delta = round(bottom - lower, 2)
    print(f"stored limits {lower:.2f} .. {upper:.2f}, bottom now at {bottom:.2f} ({delta:+.2f} deg)")
    if needs_zero(bottom, upper - lower):
        print(f"WARNING: counter at {bottom:.0f} deg is in the problematic range: run init_motor.py --auto")
    confirm(f"Shift the limits by {delta:+.2f} deg -> {lower + delta:.2f} .. {upper + delta:.2f}?")
    return round(lower + delta, 2), round(upper + delta, 2)

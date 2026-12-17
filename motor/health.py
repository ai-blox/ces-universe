#!/usr/bin/env python3
"""health: one-shot health check of the motor CAN bus(es), then optional quick actions.

Several buses: --port can0 can1. Each bus is checked in turn against its own limits file
(init_motor.limits_file: can0 -> motor_limits.json, canN -> motor_limits_canN.json: the IDs
repeat from bus to bus); motors are named bus/ID (can1/2). The quick actions take all of them.

Checks (read-only, nothing moves):
  1. bus      the CAN interface exists and can be opened
  2. motors   scans IDs 1..32 (addressed 0x9A reads, never a broadcast) and lists every
              motor that answers: model, temperature, voltage, error code
     dup ids  every found ID gets a few addressed reads (0x90 encoder, 0x92 angle, 0x9C state)
              and ALL replies are counted: 2+ replies to one read = 2+ motors share that ID.
              Those IDs are left out of the quick actions (one set of limits can't fit two
              motors). Not detected: a twin that is unpowered, or two motors whose replies
              are bit-identical (the frames merge on the bus; the raw encoder makes that unlikely).
  3. position each motor's multi-turn angle against its limits in motor_limits.json:
              flags motors outside [lower, upper] (+/- GUARD_DEG), motors without limits,
              a multi-turn counter beyond RMDMotor.SAFE_MULTI_TURN_DEG, and motors in the
              limits file that did not answer
  4. CAN loss can_check.measure(): -n single-try reads per motor, reports lost replies
              and foreign frames (healthy bus = 0 lost, no other frames)

Quick actions (menu after the report, or --action to run one without the menu):
  lowest   all motors to their LOWER limit (+ --margin cm) at --speed cm/s, together.
           Motors outside their limits or without limits are skipped (use
           limited_motor.py 'reset' for those). Each move is watched: a motor that runs
           away from its target is stopped; Ctrl+C stops all. Motors are left holding.
  stop     stop all motors (hold position)
  recheck  run the checks again

Exit code: 0 all OK, 1 warnings/problems found, 2 bus could not be opened.

Exit code 2 only if NO bus could be opened (a missing second bus is a warning).

Usage:  python3 health.py [--port can0 [can1]] [--ids 2 3] [-n 300] [--no-loss-check]
        python3 health.py --port can0 can1 --action lowest [--speed 10] [--margin 0] [--yes]
"""
import argparse
import os
import select
import socket
import struct
import sys
import time

import can_check
from init_motor import limits_file, load_all_limits
from limited_motor import GUARD_DEG
from rmd import RMDMotor

END_TOL_DEG = 1.0        # a move counts as done within this of its target (and speed 0)
RUNAWAY_DEG = 30.0       # stop a motor that gets this much further from its target than at start
HOT_C = 70               # temperature warning
DUP_CMDS = (0x90, 0x92, 0x9C)   # read-only commands whose replies differ between motors (encoder!)
DUP_ROUNDS = 3
DUP_WINDOW_S = 0.03      # collect replies this long after each read
CAN_FMT = "=IB3x8s"


def lbl(key):
    """(bus, id) -> 'can0/2'."""
    return f"{key[0]}/{key[1]}"


class Report:
    def __init__(self):
        self.problems = []

    def ok(self, msg):
        print(f"  [ OK ] {msg}")

    def warn(self, msg):
        print(f"  [WARN] {msg}")
        self.problems.append(msg)

    def info(self, msg):
        print(f"         {msg}")


def check_bus(port, rep):
    print(f"\n== bus {port}")
    sysdir = f"/sys/class/net/{port}"
    if not os.path.isdir(sysdir):
        rep.warn(f"interface {port} does not exist (adapter unplugged? names come from "
                 "/etc/udev/can-names.sh: `ip -br link show type can`)")
        return False
    try:
        with open(f"{sysdir}/operstate") as f:
            state = f.read().strip()
        with open(f"{sysdir}/flags") as f:
            up = int(f.read(), 16) & 0x1
    except OSError:
        state, up = "?", 1
    if not up:
        rep.warn(f"{port} is DOWN (`ip link set {port} up`)")
        return False
    rep.ok(f"{port} is up (operstate {state})")
    return True


def scan(port, ids, rep):
    print(f"\n== motors (scan IDs {min(ids)}..{max(ids)})")
    probe = RMDMotor(port, ids[0])
    try:
        found = probe.scan_ids(ids)
    finally:
        probe.close()
    if not found:
        rep.warn("no motor answered (check power, wiring, bitrate 1 Mbit/s = slcand -s8)")
    return found


def find_duplicates(port, ids, rounds=DUP_ROUNDS, window=DUP_WINDOW_S):
    """{id: (max replies to one read, reads with 2+ replies, reads sent)} for the IDs where more
    than one motor answers. Addressed read-only commands (0x140 + id), never a broadcast.
    SocketCAN only (an RS485 port can't carry two replies: returns {})."""
    if not os.path.isdir(f"/sys/class/net/{port}"):
        return {}
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((port,))
    dups = {}
    try:
        for mid in ids:
            most, multi, sent = 0, 0, 0
            for _ in range(rounds):
                for cmd in DUP_CMDS:
                    while select.select([s], [], [], 0)[0]:          # drop anything older
                        s.recv(16)
                    s.send(struct.pack(CAN_FMT, 0x140 + mid, 8, bytes([cmd]) + bytes(7)))
                    sent += 1
                    n, end = 0, time.time() + window
                    while (left := end - time.time()) > 0 and select.select([s], [], [], left)[0]:
                        cid, _, data = struct.unpack(CAN_FMT, s.recv(16))
                        if cid & socket.CAN_SFF_MASK == 0x240 + mid and data[0] == cmd:
                            n += 1
                    most = max(most, n)
                    multi += n > 1
            if most > 1:
                dups[mid] = (most, multi, sent)
    finally:
        s.close()
    return dups


def check_duplicates(port, ids, rep):
    print(f"\n== duplicate IDs ({DUP_ROUNDS} x {len(DUP_CMDS)} reads per motor, all replies counted)")
    try:
        dups = find_duplicates(port, ids)
    except OSError as e:
        rep.warn(f"duplicate check failed: {e}")
        return {}
    for mid, (most, multi, sent) in sorted(dups.items()):
        rep.warn(f"motor ID {port}/{mid}: {most} motors answer (2+ replies on {multi}/{sent} reads) "
                 f"-> give one of them another ID (init_motor.py --port {port} --id {mid} --set-id N, one motor "
                 "powered at a time); left out of the quick actions")
    if not dups:
        rep.ok(f"one motor per ID ({len(ids)} ID(s))")
    return dups


def check_motors(bus, motors, limits, lpath, rep):
    """One bus. motors: {id: RMDMotor}, limits: {id: entry} of lpath. Returns {id: angle or None}."""
    angles = {}
    lname = os.path.basename(lpath)
    for mid, m in motors.items():
        try:
            model = m.read_model()
            st = m.read_status()
            ang = m.read_multi_turn_angle()
        except (TimeoutError, IOError) as e:
            rep.warn(f"motor {bus}/{mid}: found in scan but reads fail ({e})")
            angles[mid] = None
            continue
        angles[mid] = ang
        line = (f"motor {bus}/{mid}: {model}, {st.temperature_c} C, {st.voltage_v:.1f} V, "
                f"error 0x{st.error_code:04X}, angle {ang:.2f} deg")
        lim = limits.get(mid)
        if lim and "lower_deg" in lim and "upper_deg" in lim:
            lo, hi = lim["lower_deg"], lim["upper_deg"]
            pct = 100 * (ang - lo) / (hi - lo) if hi > lo else float("nan")
            line += f" ({pct:.1f} % of {lo:.2f} .. {hi:.2f})"
        bad = []
        if st.error_code:
            bad.append(f"error code 0x{st.error_code:04X}")
        if st.temperature_c >= HOT_C:
            bad.append(f"hot ({st.temperature_c} C)")
        if not lim or "lower_deg" not in lim or "upper_deg" not in lim:
            bad.append(f"no complete limits in {lname} "
                       f"(run init_motor.py --port {bus} --id {mid})")
        elif not lo - GUARD_DEG <= ang <= hi + GUARD_DEG:
            off = ang - hi if ang > hi else ang - lo
            bad.append(f"OUTSIDE its limits by {off:+.2f} deg (counter reset? re-zero needed?)")
        if abs(ang) > RMDMotor.SAFE_MULTI_TURN_DEG:
            bad.append(f"multi-turn counter {ang:.0f} deg > {RMDMotor.SAFE_MULTI_TURN_DEG} "
                       "(position control unreliable)")
        if bad:
            rep.warn(line)
            for b in bad:
                rep.info(f"-> {b}")
        else:
            rep.ok(line)
    for mid in sorted(set(limits) - set(motors)):
        rep.warn(f"motor {bus}/{mid} is in {lname} but did not answer")
    return angles


def check_loss(port, ids, n, rep):
    print(f"\n== CAN loss on {port} ({n} single-try reads per motor, can_check)")
    try:
        res = can_check.measure(port, ids, n)
    except OSError as e:
        rep.warn(f"can_check failed: {e}")
        return
    can_check.report(res, n, indent="  ")
    lost = {mid: st["lost"] for mid, st in res["stats"].items() if st["lost"]}
    if lost:
        rep.warn(f"lost replies on {port}: " + ", ".join(f"motor {m} {k}/{n}" for m, k in lost.items()))
    else:
        rep.ok(f"no lost replies on {port}")
    if res["other"]:
        rep.warn(f"foreign frames on {port}: " +
                 ", ".join(f"0x{c:03X} x{k}" for c, k in sorted(res["other"].items())) +
                 (" (0x300 = broadcast flood, power-cycle the motors)" if 0x300 in res["other"] else ""))


def run_checks(a, rep):
    """Every bus of --port in turn. Returns ({(bus, id): RMDMotor}, {(bus, id): angle},
    {(bus, id): limits entry}); motors is None if no bus could be opened. Caller closes them."""
    motors, angles, limits, found_all, dups_all, opened = {}, {}, {}, {}, [], 0
    for bus in a.port:
        lpath = a.limits or limits_file(bus)
        lims = load_all_limits(lpath)
        limits.update({(bus, mid): v for mid, v in lims.items()})
        if not check_bus(bus, rep):
            continue
        opened += 1
        ids = a.ids or list(range(1, a.scan_max + 1))
        found = scan(bus, ids, rep)
        found_all[bus] = found
        if a.ids:
            for mid in sorted(set(a.ids) - set(found)):
                rep.warn(f"motor {bus}/{mid} (from --ids) did not answer")
        dups = check_duplicates(bus, found, rep) if found else {}
        bm = {mid: RMDMotor(bus, mid) for mid in found}
        ang = check_motors(bus, bm, lims, lpath, rep) if bm or lims else {}
        if bm and a.n > 0:
            check_loss(bus, sorted(bm), a.n, rep)
        for mid in dups:                 # never drive an ID that 2+ motors answer to
            bm.pop(mid).close()
            dups_all.append((bus, mid))
        motors.update({(bus, mid): m for mid, m in bm.items()})
        angles.update({(bus, mid): v for mid, v in ang.items()})
    print()
    seen = ", ".join(f"{bus} {ids}" for bus, ids in found_all.items())
    n = sum(len(v) for v in found_all.values())
    if rep.problems:
        print(f"HEALTH: {len(rep.problems)} problem(s) ({n} motor(s): {seen or 'none'})")
    else:
        print(f"HEALTH: OK ({n} motor(s): {seen})")
    if dups_all:
        print(f"duplicate IDs {', '.join(map(lbl, dups_all))}: left out of the quick actions")
    return (motors if opened else None), angles, limits


# --- quick actions -------------------------------------------------------------------
def stop_all(motors):
    for k, m in motors.items():
        if not m.safe_stop():
            print(f"  WARNING: motor {lbl(k)}: stop NOT confirmed - cut its power if it still moves")


def action_stop(motors, a, **_):
    stop_all(motors)
    print("  all motors stopped (holding)")


def action_lowest(motors, a, limits, **_):
    deg_per_cm = 360.0 / a.cm_per_turn
    dps = max(1, min(65535, round(a.speed * deg_per_cm)))
    plan = {}
    print(f"\n== lowest: to lower limit + {a.margin:g} cm at {a.speed:g} cm/s ({dps} dps)")
    for k, m in motors.items():
        lim = limits.get(k) or {}
        if "lower_deg" not in lim or "upper_deg" not in lim:
            print(f"  motor {lbl(k)}: SKIPPED, no limits in "
                  f"{os.path.basename(a.limits or limits_file(k[0]))}")
            continue
        lo, hi = lim["lower_deg"], lim["upper_deg"]
        try:
            ang = m.read_multi_turn_angle()      # fresh read right before moving
        except (TimeoutError, IOError) as e:
            print(f"  motor {lbl(k)}: SKIPPED, cannot read its angle ({e})")
            continue
        if not lo - GUARD_DEG <= ang <= hi + GUARD_DEG:
            print(f"  motor {lbl(k)}: SKIPPED, at {ang:.2f} deg = OUTSIDE {lo:.2f} .. {hi:.2f} "
                  "(use limited_motor.py 'reset' after checking why)")
            continue
        tgt = min(max(lo + a.margin * deg_per_cm, lo), hi)
        plan[k] = (ang, tgt)
        print(f"  motor {lbl(k)}: {ang:.2f} -> {tgt:.2f} deg ({(tgt - ang) / deg_per_cm:+.2f} cm)")
    if not plan:
        print("  nothing to move")
        return
    if not a.yes:
        if input("  move these motors now? [y/N] ").strip().lower() != "y":
            print("  cancelled, nothing moved")
            return

    pending = dict(plan)
    try:
        for k, (_, tgt) in plan.items():
            motors[k].move_absolute(tgt, dps)
        longest = max(abs(t - s) for s, t in plan.values())
        deadline = time.time() + 5 + 3 * longest / dps
        still = {k: 0 for k in plan}
        while pending and time.time() < deadline:
            for k in list(pending):
                start, tgt = pending[k]
                m = motors[k]
                try:
                    ang = m.read_multi_turn_angle()
                    spd = m.read_state().speed_dps
                except (TimeoutError, IOError):
                    continue                     # lost reply: try again next round
                if abs(tgt - ang) > abs(tgt - start) + RUNAWAY_DEG:
                    m.safe_stop()
                    print(f"  motor {lbl(k)}: RUNAWAY at {ang:.2f} deg (target {tgt:.2f}), stopped")
                    del pending[k]
                    continue
                if abs(ang - tgt) <= END_TOL_DEG and spd == 0:
                    still[k] += 1
                    if still[k] >= 2:
                        print(f"  motor {lbl(k)}: at {ang:.2f} deg")
                        del pending[k]
                else:
                    still[k] = 0
            time.sleep(0.01)
        if pending:
            print(f"  TIMEOUT: motors {', '.join(lbl(k) for k in sorted(pending))} not at their target, "
                  "stopping them")
            stop_all({k: motors[k] for k in pending})
    except KeyboardInterrupt:
        stop_all(motors)
        print("\n  interrupted: all motors stopped")
        return
    stop_all({k: motors[k] for k in plan})           # hold where they are
    print("  done, motors holding")


ACTIONS = {          # key: (label, function)
    "lowest": ("all motors to their lowest position (lower limit)", action_lowest),
    "stop": ("stop all motors (hold position)", action_stop),
    "recheck": ("run the health checks again", None),
}


def menu(a, motors, limits):
    keys = list(ACTIONS)
    while True:
        print("\nquick actions:")
        for i, k in enumerate(keys, 1):
            print(f"  {i}  {k:8s} {ACTIONS[k][0]}")
        print("  q  quit")
        try:
            choice = input("> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return motors
        if choice in ("q", "quit", ""):
            return motors
        key = keys[int(choice) - 1] if choice.isdigit() and 0 < int(choice) <= len(keys) else choice
        if key not in ACTIONS:
            print(f"  unknown action {choice!r}")
            continue
        if key == "recheck":
            for m in motors.values():
                m.close()
            motors, _, limits = run_checks(a, Report())
            motors = motors or {}
            continue
        if not motors:
            print("  no motors")
            continue
        ACTIONS[key][1](motors, a, limits=limits)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", nargs="+", default=["can0"], metavar="BUS",
                    help="CAN bus(es) to check, e.g. --port can0 can1 (default can0)")
    ap.add_argument("--ids", type=int, nargs="+", default=None, metavar="ID",
                    help="only check these IDs, on every bus (default: scan 1..--scan-max)")
    ap.add_argument("--scan-max", type=int, default=32, help="highest ID to scan (default 32)")
    ap.add_argument("--limits", default=None,
                    help="limits JSON, only with one --port (default: the bus's own file, "
                         "can0 -> motor_limits.json, canN -> motor_limits_canN.json)")
    ap.add_argument("-n", type=int, default=300,
                    help="CAN loss check: reads per motor (default 300, 0 = skip)")
    ap.add_argument("--no-loss-check", action="store_const", const=0, dest="n",
                    help="skip the CAN loss check")
    ap.add_argument("--action", choices=[k for k in ACTIONS if k != "recheck"],
                    help="run this quick action after the checks, no menu")
    ap.add_argument("--speed", type=float, default=10.0, help="'lowest' speed in cm/s (default 10)")
    ap.add_argument("--margin", type=float, default=0.0,
                    help="'lowest' stops this many cm above the lower limit (default 0)")
    ap.add_argument("--cm-per-turn", type=float, default=4.0, help="cm of travel per 360 deg")
    ap.add_argument("--yes", action="store_true", help="don't ask before moving")
    a = ap.parse_args()
    if a.speed <= 0 or a.margin < 0:
        sys.exit("need --speed > 0 and --margin >= 0")
    if a.limits and len(a.port) > 1:
        sys.exit("--limits only with one --port (each bus has its own limits file)")
    a.port = list(dict.fromkeys(a.port))             # same bus twice = once

    rep = Report()
    motors, _, limits = run_checks(a, rep)
    if motors is None:
        sys.exit(2)
    try:
        if a.action:
            if motors:
                ACTIONS[a.action][1](motors, a, limits=limits)
        elif sys.stdin.isatty():
            motors = menu(a, motors, limits)
    finally:
        for m in (motors or {}).values():
            m.close()       # no stop() here: a check-only run must not send any command
    sys.exit(1 if rep.problems else 0)


if __name__ == "__main__":
    main()

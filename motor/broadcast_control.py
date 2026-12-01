#!/usr/bin/env python3
"""broadcast_control: turn off broadcast handling on every motor of a CAN bus at once.

Sends ONE 0x280 multi-motor frame: 0x20 function control, index 0x02 (CAN ID filter) = 1.
With the filter on, a motor ignores the 0x280 / 0x300 broadcast IDs, so a stray 0x300
frame can no longer start the reply flood between motors (seen 2026-11-20).

Why 0x280 is safe here: every motor answers on its OWN ID (0x240+ID), so the replies can't
trigger each other. The 0x300 ID-setting broadcast replies on 0x300 and does flood, so it
is never used.

  - saved in each motor's flash; active only AFTER A POWER CYCLE
  - a motor whose filter is already on ignores the frame and does not answer
    (as does a motor whose reply was lost); sending again is harmless
  - to turn the filter back off you must address each motor (0x140+ID): once it is on,
    the motor no longer hears 0x280

NOTE (2026-11-30): seen on the bench: motors 2 and 26 still answered 0x280 after
"disable" + restart, so this firmware may not honour the filter (the 0x20 echo only proves
the frame was received). Use "probe" after a power cycle to see who still listens.

Usage:  python3 broadcast_control.py disable [--port can0] [--expect 2 3]
        python3 broadcast_control.py probe   [--port can0]
"""
import argparse
import sys

from rmd import _CanBus

MULTI_MOTOR_ID = 0x280
FILTER_ON = bytes([0x20, 0x02, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00])
READ_VERSION = bytes([0xB2, 0, 0, 0, 0, 0, 0, 0])   # read-only, nothing written


def multi_send(bus: _CanBus, payload: bytes) -> dict:
    """Send one 0x280 frame; {motor_id: reply bytes} of the motors that answered it."""
    bus.drain()
    bus.send(MULTI_MOTOR_ID, payload)
    seen = {}
    while True:
        cid, data = bus.recv()
        if cid is None:
            return seen
        if 0x241 <= cid <= 0x260 and data[:1] == payload[:1]:
            seen[cid - 0x240] = data


def send_filter_on(bus: _CanBus) -> dict:
    """Send the 0x280 filter-on frame once; {motor_id: reply_hex} of the motors that answered."""
    return {i: d.hex(" ") for i, d in multi_send(bus, FILTER_ON).items() if d[:2] == FILTER_ON[:2]}


def cmd_probe(a) -> int:
    """Harmless 0x280 read (0xB2 firmware date): which motors still listen to broadcasts."""
    bus = _CanBus(a.port, a.timeout)
    try:
        seen = multi_send(bus, READ_VERSION)
    finally:
        bus.close()
    for mid in sorted(seen):
        date = int.from_bytes(seen[mid][4:8], "little")
        print(f"motor {mid}: answers 0x280 broadcasts (firmware date {date})")
    if not seen:
        print("no motor answered 0x280: broadcasts are ignored (or nothing on the bus)")
    return 1 if seen else 0


def cmd_disable(a) -> int:
    bus = _CanBus(a.port, a.timeout)
    try:
        acked = {}
        tries = a.tries if a.expect else 1
        for t in range(tries):
            acked.update(send_filter_on(bus))
            if a.expect and set(a.expect) <= set(acked):
                break
    finally:
        bus.close()

    for mid in sorted(acked):
        print(f"motor {mid}: filter-on written (reply {acked[mid]})")
    if not acked:
        print("no motor answered (filters already on, or nothing on the bus)")
    missing = sorted(set(a.expect or []) - set(acked))
    if missing:
        print(f"no answer from {missing}: filter may already be on, or the reply was lost; "
              f"check with init_motor.py / set_can_filter(True) on that ID")
    print("please restart the motors, then run 'probe' to check that they ignore broadcasts")
    return 1 if missing else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("disable", help="enable the CAN ID filter on all motors (ignore broadcasts)")
    d.add_argument("--port", default="can0", help="SocketCAN interface (default can0)")
    d.add_argument("--expect", type=int, nargs="+", metavar="ID",
                   help="motor IDs that should answer; resend until they all did")
    d.add_argument("--tries", type=int, default=3,
                   help="max sends when --expect is given (default 3)")
    d.add_argument("--timeout", type=float, default=0.2,
                   help="seconds to wait for replies after each send (default 0.2)")
    p = sub.add_parser("probe", help="read-only 0x280 query: list motors still answering broadcasts")
    p.add_argument("--port", default="can0", help="SocketCAN interface (default can0)")
    p.add_argument("--timeout", type=float, default=0.2,
                   help="seconds to wait for replies (default 0.2)")
    a = ap.parse_args()
    sys.exit(cmd_disable(a) if a.cmd == "disable" else cmd_probe(a))


if __name__ == "__main__":
    main()

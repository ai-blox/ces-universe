"""Driver for MyActuator RMD-L-4015 over RS485 or CAN (V3/V4 protocol).

RS485 frame (host -> motor and reply): 0x3E, ID, 0x08, 8 data bytes, CRC16-Modbus (LE).
CAN frame: standard ID 0x140+ID (reply 0x240+ID), the same 8 data bytes; byte 0 is the command.
Pass port="can0" (any name starting with "can"/"vcan"/"slcan") to use SocketCAN.
Verified on this unit: ID 1, RS485 115200 baud, CAN 1 Mbit/s, model "L4015-2".
"""
import collections
import errno
import select
import socket
import struct
import time
from dataclasses import dataclass


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


@dataclass
class State:
    temperature_c: int
    current_a: float     # torque current iq
    speed_dps: int       # degrees/second
    angle_deg: int       # shaft angle, int16-wrapped degrees


@dataclass
class Status:
    temperature_c: int
    voltage_v: float
    error_code: int


CAN_FMT = "=IB3x8s"     # struct can_frame: id, length, 8 data bytes


class _CanBus:
    """Minimal SocketCAN transport (standard library only)."""
    FMT = CAN_FMT

    def __init__(self, ifname: str, timeout: float):
        self.timeout = timeout
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((ifname,))
        # only reply frames 0x240..0x27F and the 0x300 ID-setting reply
        self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                             struct.pack("=IIII", 0x240, 0x7C0, 0x300, 0x7FF))

    def fileno(self):
        return self.sock.fileno()       # select() on the bus (can_batch)

    def drain(self):
        while select.select([self.sock], [], [], 0)[0]:
            self.sock.recv(16)

    def send(self, can_id: int, data: bytes):
        self.sock.send(struct.pack(self.FMT, can_id, len(data), data.ljust(8, b"\x00")))

    def recv(self, want_id=None):
        """Next reply frame (id, data); want_id: one ID, a set of IDs, or None (any)."""
        end = time.time() + self.timeout
        while (left := end - time.time()) > 0:
            if not select.select([self.sock], [], [], left)[0]:
                break
            cid, n, data = struct.unpack(self.FMT, self.sock.recv(16))
            cid &= socket.CAN_SFF_MASK
            if want_id is None or cid == want_id or (isinstance(want_id, (set, frozenset)) and cid in want_id):
                return cid, data[:n]
        return None, b""

    def close(self):
        self.sock.close()


def can_batch(requests, timeout=0.02, window=8):
    """Many CAN exchanges at once, without waiting for each reply before the next request.

    requests: list of (bus, motor_id, payload) where bus is a _CanBus (RMDMotor.can); at most ONE
    request per (bus, motor_id) (a reply is matched by its motor and command byte). Up to `window`
    requests per bus are in flight (the adapter's TX queue is short); all buses run together.
    Each request gets `timeout` s from when it is sent, one try (no retry).
    Returns {(bus, motor_id): 8 reply bytes, or None (no reply / send error)}.
    ~0.3 ms per motor instead of one full round trip (~2.5 ms) each."""
    out, queue, flight, seen = {}, {}, {}, set()   # flight: bus -> {motor_id: (cmd byte, deadline)}
    for bus, mid, payload in requests:
        payload = bytes(payload).ljust(8, b"\x00")
        if (bus, mid) in seen:
            raise ValueError(f"can_batch: two requests for motor {mid} on one bus")
        seen.add((bus, mid))
        queue.setdefault(bus, collections.deque()).append((mid, payload))
        flight.setdefault(bus, {})
    for bus in queue:
        bus.drain()                       # late replies of an earlier tick
    while any(queue.values()) or any(flight.values()):
        now = time.time()
        for bus, q in queue.items():
            while q and len(flight[bus]) < window:
                mid, payload = q[0]
                try:
                    bus.send(0x140 + mid, payload)
                except OSError as e:
                    if e.errno == errno.ENOBUFS and flight[bus]:
                        break             # TX queue full: send it after some replies came back
                    q.popleft()
                    out[(bus, mid)] = None
                    continue
                q.popleft()
                flight[bus][mid] = (payload[0], now + timeout)
        waiting = [b for b, f in flight.items() if f]
        if not waiting:
            continue
        end = min(dl for f in flight.values() for _, dl in f.values())
        for bus in select.select(waiting, [], [], max(0.0, end - time.time()))[0]:
            cid, n, data = struct.unpack(CAN_FMT, bus.sock.recv(16))
            mid = (cid & socket.CAN_SFF_MASK) - 0x240
            want = flight[bus].get(mid)
            if want and n == 8 and data[0] == want[0]:
                out[(bus, mid)] = data[:8]
                del flight[bus][mid]
            else:
                RMDMotor.stale_replies += 1
        now = time.time()
        for bus, f in flight.items():
            for mid in [m for m, (_, dl) in f.items() if dl <= now]:
                out[(bus, mid)] = None
                del f[mid]
    return out


class RMDMotor:
    def __init__(self, port="/dev/ttyUSB0", motor_id=1, baudrate=115200, timeout=0.1):
        self.id = motor_id
        self.can = None
        self.ser = None
        if port.split("/")[-1].startswith(("can", "vcan", "slcan")):
            self.can = _CanBus(port.split("/")[-1], timeout)
        else:
            import serial   # only needed for RS485
            self.ser = serial.Serial(port, baudrate, timeout=timeout)

    def close(self):
        (self.can or self.ser).close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            self.stop()
        finally:
            self.close()

    # --- low level -------------------------------------------------------
    BROADCAST_ID = 0xCD

    # Commands that must not be sent twice (relative move, set zero, reboot, ID write)
    NO_RETRY = {0xA8, 0x76, 0x79}       # (0x64 zero is safe to repeat: motor is off/still)
    RETRIES = 3     # extra tries after a lost reply (CAN frames do get lost: ~1-3% seen
                    # with 3 motors on the bus, more while moving)
    lost_replies = 0
    stale_replies = 0   # late replies to an earlier command, discarded

    def transact(self, payload: bytes, dest: int = None, reply_ids=None) -> bytes:
        """reply_ids: motor IDs a reply may come from (default: dest only)."""
        payload = bytes(payload).ljust(8, b"\x00")
        tries = 1 if (payload[0] in self.NO_RETRY or dest == self.BROADCAST_ID) else 1 + self.RETRIES
        for t in range(tries):
            try:
                return self._transact_once(payload, dest, reply_ids)
            except TimeoutError:
                if t == tries - 1:
                    raise
                RMDMotor.lost_replies += 1

    def _transact_once(self, payload: bytes, dest: int = None, reply_ids=None) -> bytes:
        dest = self.id if dest is None else dest
        ok_ids = set(reply_ids) if reply_ids else {dest}
        if self.can:
            return self._transact_can(payload, dest, ok_ids)
        frame = bytes([0x3E, dest, 0x08]) + payload
        crc = crc16_modbus(frame)
        frame += struct.pack("<H", crc)
        self.ser.reset_input_buffer()
        self.ser.write(frame)
        reply = self.ser.read(13)
        if len(reply) != 13:
            raise TimeoutError(f"no/short reply to cmd 0x{payload[0]:02X}: {reply.hex(' ')}")
        if reply[0] != 0x3E or (dest != self.BROADCAST_ID and reply[1] not in ok_ids):
            raise IOError(f"bad header: {reply.hex(' ')}")
        if struct.unpack("<H", reply[11:13])[0] != crc16_modbus(reply[:11]):
            raise IOError(f"CRC mismatch: {reply.hex(' ')}")
        data = reply[3:11]
        if data[0] != payload[0]:
            raise IOError(f"reply cmd 0x{data[0]:02X} != sent 0x{payload[0]:02X}")
        return data

    def _transact_can(self, payload: bytes, dest: int, ok_ids=None) -> bytes:
        # broadcast (0xCD on RS485) maps to CAN ID 0x300 (0x79 ID setting, reply on 0x300)
        bcast = dest == self.BROADCAST_ID
        self.can.drain()
        self.can.send(0x300 if bcast else 0x140 + dest, payload)
        # A reply to an earlier command can arrive late (after its timeout and
        # after drain()); skip such stale frames and keep waiting for ours.
        end = time.time() + self.can.timeout
        while True:
            cid, data = self.can.recv(0x300 if bcast else {0x240 + i for i in (ok_ids or {dest})})
            if cid is None:
                break
            if len(data) == 8 and data[0] == payload[0]:
                return data
            RMDMotor.stale_replies += 1
            if time.time() >= end:
                break
        raise TimeoutError(f"no reply to cmd 0x{payload[0]:02X} on CAN")

    @staticmethod
    def _state(d: bytes) -> State:
        t, iq, spd, ang = struct.unpack("<bhhh", d[1:8])
        return State(t, iq / 100.0, spd, ang)

    # --- reads -------------------------------------------------------------
    def read_model(self) -> str:
        return self.transact([0xB5])[1:].decode("ascii", "replace").rstrip("\x00")

    def read_status(self) -> Status:
        d = self.transact([0x9A])
        return Status(struct.unpack("<b", d[1:2])[0],
                      struct.unpack("<H", d[4:6])[0] / 10.0,
                      struct.unpack("<H", d[6:8])[0])

    def read_state(self) -> State:
        return self._state(self.transact([0x9C]))

    READ_MULTI_TURN = bytes([0x92])

    @staticmethod
    def multi_turn_of(reply: bytes) -> float:
        """The angle (deg) in a 0x92 reply."""
        return struct.unpack("<i", reply[4:8])[0] / 100.0

    def read_multi_turn_angle(self) -> float:
        """Accumulated angle in degrees."""
        return self.multi_turn_of(self.transact(self.READ_MULTI_TURN))

    def read_single_turn_angle(self) -> float:
        """Angle within one turn, 0..360 degrees."""
        return struct.unpack("<H", self.transact([0x94])[6:8])[0] / 100.0

    # --- configuration (these write to the motor's flash) ---------------------
    def read_id(self) -> int:
        """Read the motor ID (0x79 via broadcast). ONLY with a single motor on the bus: with two or
        more, their 0x300 replies trigger each other forever and flood the bus until power cycle.
        Use scan_ids() instead."""
        d = self.transact([0x79, 0x00, 0x01], dest=self.BROADCAST_ID)
        if self.can:   # CAN reply: uint16 0x240+ID in DATA[6..7]
            return struct.unpack("<H", d[6:8])[0] - 0x240
        return d[7]   # RS485 reply carries the ID in DATA[7] (not the CAN 0x240+ID form)

    def set_id(self, new_id: int):
        """Set the ID of THIS motor only (0x20 index 0x05, sent to the current ID).

        Saved to ROM. On RS485 the L-4015 switches at once and already sends the reply
        from the NEW ID (seen 2026-12-07), so a reply from either ID is accepted.
        self.id is NOT changed: check with scan_ids() which ID answers now.
        Safe with several motors on the bus."""
        if not 1 <= new_id <= 32:
            raise ValueError("ID must be 1..32")
        self.transact(bytes([0x20, 0x05, 0, 0]) + struct.pack("<i", new_id),
                      reply_ids={self.id, new_id})

    def set_can_filter(self, enabled: bool = True):
        """0x20 index 0x02: CAN ID filter. Enabled = the motor ignores the 0x300/0x280
        broadcast/multi-motor frames, so a stray 0x300 frame can't start a reply flood
        between motors. Saved in flash; active after the next power cycle."""
        self.function_control(0x02, 1 if enabled else 0)

    def safe_stop(self, tries=10) -> bool:
        """stop() that keeps trying on a lossy bus; falls back to off(). True if confirmed."""
        for cmd in (self.stop, self.off):
            for _ in range(tries):
                try:
                    cmd()
                    return True
                except (TimeoutError, IOError):
                    time.sleep(0.01)
        return False

    def set_id_broadcast(self, new_id: int):
        """0x79 ID write via broadcast (CAN 0x300 / RS485 0xCD).

        WARNING: EVERY motor on the bus takes this ID, and with two or more motors their
        0x300 replies ping-pong forever (bus flood until power cycle). Only use with a single motor
        connected (e.g. a fresh motor that doesn't know 0x20/0x05). self.id follows."""
        if not 1 <= new_id <= 32:
            raise ValueError("ID must be 1..32")
        self.transact([0x79, 0x00, 0x00, 0, 0, 0, 0, new_id], dest=self.BROADCAST_ID)
        self.id = new_id

    def scan_ids(self, ids=range(1, 33), timeout=0.03) -> list:
        """IDs that answer an addressed status read (0x9A). Read-only, safe on a shared bus."""
        bus = self.can or self.ser
        old_id, old_to = self.id, bus.timeout
        bus.timeout = timeout
        found = []
        try:
            for i in ids:
                self.id = i
                try:
                    self.read_status()
                    found.append(i)
                except (TimeoutError, IOError):
                    pass
        finally:
            self.id, bus.timeout = old_id, old_to
        return found

    def function_control(self, index: int, value: int) -> bytes:
        """0x20 function control: index in DATA[1], int32 value in DATA[4..7]."""
        return self.transact(bytes([0x20, index, 0, 0]) + struct.pack("<i", value))

    def set_max_positive_angle(self, deg: float):
        """0x20/0x06. Assumes 0.01 deg/LSB, multi-turn absolute (same as 0xA4)."""
        self.function_control(0x06, round(deg * 100))

    def set_max_negative_angle(self, deg: float):
        """0x20/0x07. Assumes 0.01 deg/LSB, signed multi-turn absolute (same as 0xA4)."""
        self.function_control(0x07, round(deg * 100))

    # PID indexes for 0x30 / 0x31 / 0x32
    PID_CUR_KP, PID_CUR_KI, PID_SPD_KP, PID_SPD_KI, PID_POS_KP, PID_POS_KI, PID_POS_KD = 1, 2, 4, 5, 7, 8, 9

    def read_pid(self, index: int) -> float:
        """0x30: one PID gain (float)."""
        return struct.unpack("<f", self.transact([0x30, index])[4:8])[0]

    def write_pid(self, index: int, value: float, rom: bool = False):
        """0x31 (RAM, lost at power off) or 0x32 (ROM/flash). Not while the motor is moving."""
        self.transact(bytes([0x32 if rom else 0x31, index, 0, 0]) + struct.pack("<f", value))

    # acceleration indexes for 0x42 / 0x43
    ACC_POS, DEC_POS, ACC_SPEED, DEC_SPEED = 0, 1, 2, 3

    def read_acceleration(self, index: int) -> int:
        """0x42: acceleration in dps/s (index: ACC_POS, DEC_POS, ACC_SPEED, DEC_SPEED)."""
        return struct.unpack("<i", self.transact([0x42, index])[4:8])[0]

    def set_acceleration(self, index: int, dps_s: int):
        """0x43: write acceleration (100..60000 dps/s) to RAM and flash."""
        dps_s = int(dps_s)
        if not 100 <= dps_s <= 60000:
            raise ValueError("acceleration must be 100..60000 dps/s")
        self.transact(bytes([0x43, index, 0, 0]) + struct.pack("<I", dps_s))

    # --- control (each returns a State) -------------------------------------
    def stop(self):
        """Stop motion; motor stays enabled/holding."""
        self.transact([0x81])

    def off(self):
        """Disable the motor output (free-wheeling)."""
        self.transact([0x80])

    def set_torque_current(self, amps: float) -> State:
        return self._state(self.transact(b"\xA1\x00\x00\x00" + struct.pack("<h", round(amps * 100))))

    def set_speed(self, dps: float) -> State:
        return self._state(self.transact(b"\xA2\x00\x00\x00" + struct.pack("<i", round(dps * 100))))

    @staticmethod
    def move_absolute_payload(deg: float, max_speed_dps: int) -> bytes:
        return b"\xA4\x00" + struct.pack("<H", max_speed_dps) + struct.pack("<i", round(deg * 100))

    def move_absolute(self, deg: float, max_speed_dps: int = 90) -> State:
        """Move to a multi-turn absolute angle (degrees)."""
        return self._state(self.transact(self.move_absolute_payload(deg, max_speed_dps)))

    def move_relative(self, deg: float, max_speed_dps: int = 90) -> State:
        """Move by an increment from the current position (degrees)."""
        return self._state(self.transact(
            b"\xA8\x00" + struct.pack("<H", max_speed_dps) + struct.pack("<i", round(deg * 100))))

    def wait_until_stopped(self, timeout=10.0, settle=0.2):
        t0 = time.time()
        time.sleep(settle)
        while time.time() - t0 < timeout:
            if self.read_state().speed_dps == 0:
                return True
            time.sleep(0.05)
        return False

    def wait_until_still(self, still_deg=0.02, still_s=0.3, timeout=20.0) -> float:
        """Wait until the angle stops changing (works whether or not a target was reached).
        Returns the final multi-turn angle."""
        t0 = time.time()
        last = self.read_multi_turn_angle()
        since = time.time()
        while time.time() - t0 < timeout:
            time.sleep(0.05)
            a = self.read_multi_turn_angle()
            if abs(a - last) > still_deg:
                last, since = a, time.time()
            elif time.time() - since >= still_s:
                return a
        return self.read_multi_turn_angle()

    def wait_until_at(self, target_deg: float, tol_deg=0.05, stable_s=0.3, timeout=15.0) -> bool:
        """Wait until the multi-turn angle stays within tol of target for stable_s."""
        t0 = time.time()
        inside_since = None
        while time.time() - t0 < timeout:
            err = abs(self.read_multi_turn_angle() - target_deg)
            if err <= tol_deg:
                inside_since = inside_since or time.time()
                if time.time() - inside_since >= stable_s:
                    return True
            else:
                inside_since = None
            time.sleep(0.02)
        return False

    # Position loops (0xA4 / 0xA8) misbehaved on this unit once the multi-turn
    # counter reached ~115,000 deg (it was fine at ~61,000). The counter persists
    # across reboots, so keep it small: see unwind().
    SAFE_MULTI_TURN_DEG = 50_000

    def check_range(self):
        a = self.read_multi_turn_angle()
        if abs(a) > self.SAFE_MULTI_TURN_DEG:
            raise RuntimeError(f"multi-turn angle {a:.0f} deg is too large for reliable "
                               f"position control; call set_zero() or unwind() first")
        return a

    def unwind(self, fast_dps=720, near_deg=60.0):
        """Spin back (speed mode) until the multi-turn counter is within +/-near_deg of 0."""
        while True:
            a = self.read_multi_turn_angle()
            if abs(a) < near_deg:
                break
            spd = fast_dps if abs(a) > 1500 else 90
            self.set_speed(-spd if a > 0 else spd)
            print(f"  unwinding: at {a:.2f} deg, speed {spd} dps")
            time.sleep(0.05)
        self.set_speed(0)
        self.wait_until_stopped()

    def reboot(self, wait_s=2.0):
        """Soft reset (0x76). The motor prints boot text instead of a reply."""
        try:
            self.transact([0x76])
        except (IOError, TimeoutError):
            pass
        time.sleep(wait_s)
        if self.can:
            self.can.drain()
        else:
            self.ser.reset_input_buffer()

    def set_zero(self):
        """Make the current position the motor zero (multi-turn counter -> 0).

        Writes the zero offset to flash (0x64) and reboots so it takes effect.
        Flash has limited write cycles: use when needed, not on every run.
        """
        self.off()
        time.sleep(0.2)
        self.transact([0x64])
        self.reboot()

    @staticmethod
    def wrap180(deg: float) -> float:
        return (deg + 180.0) % 360.0 - 180.0

    def go_to_single_turn(self, target_deg: float, max_speed_dps: int = 180,
                          tol_deg=0.05, max_corrections=5) -> float:
        """Move to a 0..360 angle by the shortest path. Returns final error (deg).

        Does one incremental move of the wrapped delta, then small closed-loop
        corrections until within tol_deg.
        """
        self.check_range()
        for i in range(max_corrections + 1):
            err = self.wrap180(target_deg - self.read_single_turn_angle())
            if abs(err) <= tol_deg:
                break
            start = self.read_multi_turn_angle()
            self.move_relative(err, max_speed_dps if i == 0 else 30)
            self.wait_until_at(start + err, tol_deg, stable_s=0.3, timeout=5 + abs(err) / 30)
        time.sleep(0.2)
        return self.wrap180(self.read_single_turn_angle() - target_deg)


if __name__ == "__main__":
    SPIN_SPEED_DPS = 6000   # speed during the 5 s spin
    SPIN_TIME_S = 5.0
    RETURN_SPEED_DPS = 180

    with RMDMotor() as m:
        m.unwind()
        print("model:", m.read_model(), "|", m.read_status())

        start = m.read_single_turn_angle()
        print(f"start angle: {start:.2f} deg")

        print(f"spinning at {SPIN_SPEED_DPS} dps for {SPIN_TIME_S} s...")
        m.set_speed(SPIN_SPEED_DPS)
        t0 = time.time()
        while time.time() - t0 < SPIN_TIME_S:
            time.sleep(0.5)
        m.set_speed(0)
        m.wait_until_stopped()
        here = m.read_single_turn_angle()
        delta = (start - here + 180.0) % 360.0 - 180.0
        print(f"stopped at {here:.2f} deg -> returning {delta:+.2f} deg (shortest path)")

        err = m.go_to_single_turn(start, RETURN_SPEED_DPS)
        print(f"final angle: {m.read_single_turn_angle():.2f} deg (target {start:.2f}, error {err:+.2f} deg)")
        # Motor is left holding position (stop() on exit). Call m.off() to release the shaft.

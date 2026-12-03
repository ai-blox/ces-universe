"""dmx: DMX512 output + RDM discovery over a plain USB-serial adapter (FTDI FT232R: Enttec Open DMX
USB, no-name USB-DMX dongles, FTDI USB-RS485 cables). Standard library only (no pyserial).

DMX frame: break (line low >= 88 us), mark-after-break, start code 0x00, then up to 512 channel
bytes at 250000 baud 8N2. The serial port is put in raw mode at 250000 baud with the Linux
termios2 ioctl (custom baud, BOTHER); the break is made with TIOCSBRK / TIOCCBRK.

RDM (ANSI E1.20) uses the same line, half duplex: start code 0xCC. Discovery = binary search over
the UID space with DISC_UNIQUE_BRANCH; every device in the range answers (no break, encoded UID),
several at once give a bad checksum -> split the range. A found device is muted (DISC_MUTE) so it
stops answering. This only works if the adapter can RECEIVE: many Open-DMX style dongles have
their RS485 driver always on (transmit only) -> discovery then finds nothing.
"""
import fcntl
import os
import random
import select
import struct
import termios
import time

# --- serial port at 250000 baud (termios2) -------------------------------------------------
TCGETS2 = 0x802C542A
TCSETS2 = 0x402C542B
BOTHER = 0o010000
CBAUD = 0o010017
T2 = "4I B 19s 2I"          # c_iflag c_oflag c_cflag c_lflag c_line c_cc[19] c_ispeed c_ospeed
TIOCSBRK = getattr(termios, "TIOCSBRK", 0x5427)      # missing from some Python builds (target)
TIOCCBRK = getattr(termios, "TIOCCBRK", 0x5428)


class DMXPort:
    """One DMX universe on a serial device. Keeps a 512-channel buffer; send() puts it on the wire."""

    def __init__(self, dev="/dev/dmx", break_us=150, mab_us=20):
        self.dev = dev
        self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.break_s, self.mab_s = break_us / 1e6, mab_us / 1e6
        buf = bytearray(struct.calcsize(T2))
        fcntl.ioctl(self.fd, TCGETS2, buf)
        i, o, c, l, line, cc, isp, osp = struct.unpack(T2, buf)
        c = (c & ~(CBAUD | termios.CSIZE | termios.PARENB | termios.CRTSCTS)) \
            | BOTHER | termios.CS8 | termios.CSTOPB | termios.CLOCAL | termios.CREAD
        cc = bytearray(cc)
        cc[termios.VMIN], cc[termios.VTIME] = 0, 0
        fcntl.ioctl(self.fd, TCSETS2, struct.pack(T2, 0, 0, c, 0, line, bytes(cc), 250000, 250000))
        self.data = bytearray(512)
        self.frames = 0

    def close(self):
        os.close(self.fd)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _break(self):
        fcntl.ioctl(self.fd, TIOCSBRK)
        time.sleep(self.break_s)
        fcntl.ioctl(self.fd, TIOCCBRK)
        time.sleep(self.mab_s)

    def _write(self, data: bytes):
        view = memoryview(data)
        while view:
            try:
                n = os.write(self.fd, view)
            except BlockingIOError:
                select.select([], [self.fd], [], 0.1)
                continue
            view = view[n:]
        termios.tcdrain(self.fd)

    def send(self, length=512):
        """One DMX frame (start code 0 + channels 1..length). ~23 ms for 512 channels."""
        self._break()
        self._write(b"\x00" + bytes(self.data[:length]))
        self.frames += 1

    def set(self, address: int, values):
        """Write values to channels address, address+1, ... (1-based)."""
        if not 1 <= address <= 512 or address + len(values) - 1 > 512:
            raise ValueError(f"channels {address}..{address + len(values) - 1} outside 1..512")
        self.data[address - 1:address - 1 + len(values)] = bytes(int(v) & 0xFF for v in values)

    def hold(self, seconds: float, rate_hz=30.0):
        """Keep sending the buffer for `seconds` (many fixtures black out when the signal stops)."""
        end = time.time() + seconds
        while True:
            t = time.time()
            self.send()
            if t >= end:
                return
            time.sleep(max(0.0, 1.0 / rate_hz - (time.time() - t)))

    # --- raw access for RDM -------------------------------------------------------------
    def flush_input(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def read(self, timeout: float, quiet: float = 0.004) -> bytes:
        """Everything that arrives within `timeout`, stopping `quiet` s after the last byte."""
        out = bytearray()
        end = time.time() + timeout
        while True:
            left = end - time.time() if not out else quiet
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                return bytes(out)
            try:
                out += os.read(self.fd, 1024)
            except BlockingIOError:
                pass


# --- RDM -------------------------------------------------------------------------------------
SC_RDM, SC_SUB = 0xCC, 0x01
DISCOVERY, DISCOVERY_RESP = 0x10, 0x11
GET, GET_RESP = 0x20, 0x21
PID_DISC_UNIQUE_BRANCH, PID_DISC_MUTE, PID_DISC_UN_MUTE = 0x0001, 0x0002, 0x0003
PID_DEVICE_INFO, PID_MANUFACTURER_LABEL, PID_DEVICE_LABEL = 0x0060, 0x0081, 0x0082
PID_DEVICE_MODEL_DESCRIPTION = 0x0080
BROADCAST = 0xFFFFFFFFFFFF
MAX_UID = 0xFFFFFFFFFFFE


def uid_str(uid: int) -> str:
    return f"{uid >> 32:04X}:{uid & 0xFFFFFFFF:08X}"


def _uid_bytes(uid: int) -> bytes:
    return uid.to_bytes(6, "big")


class RDM:
    """RDM controller on a DMXPort. Source UID in the prototyping manufacturer range 0x7FF0."""

    def __init__(self, port: DMXPort, timeout=0.03, verbose=False):
        self.p = port
        self.timeout = timeout
        self.verbose = verbose
        self.src = (0x7FF0 << 32) | random.getrandbits(32)
        self.tn = 0
        self.heard_anything = False       # any byte back at all = the adapter can receive

    def _packet(self, dest: int, cc: int, pid: int, data: bytes = b"") -> bytes:
        self.tn = (self.tn + 1) & 0xFF
        body = bytes([SC_RDM, SC_SUB, 24 + len(data)]) + _uid_bytes(dest) + _uid_bytes(self.src) \
            + bytes([self.tn, 1, 0]) + b"\x00\x00" + bytes([cc]) + struct.pack(">HB", pid, len(data)) + data
        return body + struct.pack(">H", sum(body) & 0xFFFF)

    def _transact(self, pkt: bytes, timeout=None) -> bytes:
        self.p.flush_input()
        self.p._break()
        self.p._write(pkt)
        raw = self.p.read(self.timeout if timeout is None else timeout)
        # an adapter whose receiver stays on during transmit echoes our own packet: drop it
        i = raw.find(pkt)
        if i >= 0:
            raw = raw[i + len(pkt):]
        if raw:
            self.heard_anything = True
        if self.verbose:
            print(f"    rdm pid 0x{pkt[21] << 8 | pkt[22]:04X}: got {raw.hex(' ') or 'nothing'}")
        return raw

    # discovery ---------------------------------------------------------------------------
    def _dub(self, lo: int, hi: int):
        """DISC_UNIQUE_BRANCH lo..hi. Returns None (no answer), a UID, or 'collision'."""
        raw = self._transact(self._packet(BROADCAST, DISCOVERY, PID_DISC_UNIQUE_BRANCH,
                                          _uid_bytes(lo) + _uid_bytes(hi)))
        if not raw:
            return None
        i = raw.find(b"\xAA")                 # preamble 0xFE x 0..7, then 0xAA
        e = raw[i + 1:i + 17] if i >= 0 else b""
        if len(e) < 16:
            return "collision"
        uid = bytes(e[2 * k] & e[2 * k + 1] for k in range(6))
        csum = ((e[12] & e[13]) << 8) | (e[14] & e[15])
        if csum != sum(e[:12]) & 0xFFFF:
            return "collision"
        return int.from_bytes(uid, "big")

    def _mute(self, uid: int) -> bool:
        resp = self._parse(self._transact(self._packet(uid, DISCOVERY, PID_DISC_MUTE)))
        return resp is not None and resp["cc"] == DISCOVERY_RESP

    def unmute_all(self):
        self.p.flush_input()
        self.p._break()
        self.p._write(self._packet(BROADCAST, DISCOVERY, PID_DISC_UN_MUTE))
        time.sleep(0.005)

    def discover(self, max_depth=48) -> list:
        """All responder UIDs on the line (empty if none answer or the adapter can't receive)."""
        found = []
        for _ in range(3):
            self.unmute_all()
        stack = [(0, MAX_UID, 0)]
        while stack:
            lo, hi, depth = stack.pop()
            r = self._dub(lo, hi)
            if r is None:
                continue
            if r != "collision" and lo <= r <= hi:
                if self._mute(r):
                    found.append(r)
                    stack.append((lo, hi, depth))          # more in this branch?
                    continue
            if lo == hi or depth >= max_depth:
                continue
            mid = (lo + hi) // 2
            stack += [(mid + 1, hi, depth + 1), (lo, mid, depth + 1)]
        self.unmute_all()
        return sorted(set(found))

    # GET ---------------------------------------------------------------------------------
    @staticmethod
    def _parse(raw: bytes):
        i = raw.find(bytes([SC_RDM, SC_SUB]))
        if i < 0 or len(raw) < i + 3:
            return None
        n = raw[i + 2]
        pkt = raw[i:i + n + 2]
        if len(pkt) < n + 2 or n < 24:
            return None
        if struct.unpack(">H", pkt[n:n + 2])[0] != sum(pkt[:n]) & 0xFFFF:
            return None
        return {"src": int.from_bytes(pkt[9:15], "big"), "type": pkt[16], "cc": pkt[20],
                "pid": struct.unpack(">H", pkt[21:23])[0], "data": pkt[24:24 + pkt[23]]}

    def get(self, uid: int, pid: int, data: bytes = b""):
        """GET a parameter; returns its data bytes, or None (no / NACK answer)."""
        for _ in range(2):
            r = self._parse(self._transact(self._packet(uid, GET, pid, data)))
            if r and r["cc"] == GET_RESP and r["type"] == 0:      # 0 = ACK
                return r["data"]
        return None

    def info(self, uid: int) -> dict:
        """DEVICE_INFO + labels (what the fixture supports; missing fields are left out)."""
        out = {"uid": uid_str(uid)}
        d = self.get(uid, PID_DEVICE_INFO)
        if d and len(d) >= 19:
            out.update(model_id=struct.unpack(">H", d[2:4])[0],
                       footprint=struct.unpack(">H", d[10:12])[0],
                       personality=f"{d[12]}/{d[13]}",
                       address=struct.unpack(">H", d[14:16])[0])
        for key, pid in (("manufacturer", PID_MANUFACTURER_LABEL),
                         ("model", PID_DEVICE_MODEL_DESCRIPTION), ("label", PID_DEVICE_LABEL)):
            d = self.get(uid, pid)
            if d:
                out[key] = d.decode("ascii", "replace").rstrip("\x00 ")
        return out

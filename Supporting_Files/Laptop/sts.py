# sts.py - minimal Feetech STS3215 bus driver.
# Runs on MicroPython (ESP32) AND on desktop Python (with the SerialUART
# wrapper in leader_teleop.py), so both sides share one protocol file.

import time

try:
    _ms = time.ticks_ms
    _diff = time.ticks_diff
except AttributeError:  # desktop Python
    def _ms():
        return int(time.monotonic() * 1000)

    def _diff(a, b):
        return a - b

# STS3215 control table
ADDR_ID = 5
ADDR_MIN_LIMIT = 9
ADDR_MAX_LIMIT = 11
ADDR_TORQUE = 40
ADDR_GOAL = 42
ADDR_PRESENT = 56
BROADCAST = 0xFE

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83


def _chk(body):
    return (~sum(body)) & 0xFF


def parse_packets(buf):
    """Return {id: (error, params)} for every valid status packet in buf."""
    out = {}
    i = 0
    n = len(buf)
    while i + 5 < n:
        if buf[i] == 0xFF and buf[i + 1] == 0xFF and buf[i + 2] != 0xFF:
            sid = buf[i + 2]
            ln = buf[i + 3]
            end = i + 3 + ln  # index of checksum byte
            if ln >= 2 and end < n:
                body = buf[i + 2:end]
                if _chk(body) == buf[end]:
                    out[sid] = (buf[i + 4], bytes(buf[i + 5:end]))
                    i = end + 1
                    continue
        i += 1
    return out


class Bus:
    def __init__(self, uart, echo=False):
        """uart needs any(), read(n), write(b).
        echo=True only if your adapter echoes what it sends (most don't)."""
        self.u = uart
        self.echo = echo
        self._sent = 0

    # --- low level -------------------------------------------------------
    def _send(self, sid, instr, params=b""):
        body = bytes([sid, len(params) + 2, instr]) + bytes(params)
        pkt = b"\xFF\xFF" + body + bytes([_chk(body)])
        while self.u.any():  # drop stale bytes
            self.u.read(self.u.any())
        self.u.write(pkt)
        self._sent = len(pkt)

    def _recv(self, n, timeout_ms):
        if self.echo:
            n += self._sent
        buf = b""
        t0 = _ms()
        while len(buf) < n and _diff(_ms(), t0) < timeout_ms:
            k = self.u.any()
            if k:
                buf += self.u.read(min(k, n - len(buf))) or b""
        if self.echo:
            buf = buf[self._sent:]
        return buf

    # --- public ----------------------------------------------------------
    def ping(self, sid, timeout_ms=10):
        self._send(sid, INST_PING)
        return sid in parse_packets(self._recv(6, timeout_ms))

    def read_word(self, sid, addr, timeout_ms=10):
        self._send(sid, INST_READ, bytes([addr, 2]))
        p = parse_packets(self._recv(8, timeout_ms)).get(sid)
        if p is None or len(p[1]) != 2:
            return None
        return p[1][0] | (p[1][1] << 8)

    def write(self, sid, addr, data, timeout_ms=10):
        self._send(sid, INST_WRITE, bytes([addr]) + bytes(data))
        if sid != BROADCAST:  # unicast writes are acknowledged
            self._recv(6, timeout_ms)

    def sync_write_word(self, addr, ids, vals):
        params = bytearray([addr, 2])
        for sid, v in zip(ids, vals):
            v = int(v)
            params += bytes([sid, v & 0xFF, (v >> 8) & 0xFF])
        self._send(BROADCAST, INST_SYNC_WRITE, params)

    def sync_read_word(self, addr, ids, timeout_ms=15):
        """One request, one reply per servo. Returns a list (None = missing)."""
        self._send(BROADCAST, INST_SYNC_READ, bytes([addr, 2]) + bytes(ids))
        pk = parse_packets(self._recv(8 * len(ids), timeout_ms))
        out = []
        for sid in ids:
            p = pk.get(sid)
            out.append(p[1][0] | (p[1][1] << 8) if p and len(p[1]) == 2 else None)
        return out

    def read_positions(self, ids):
        """Sync read, with a per-servo fallback for any that didn't answer."""
        pos = self.sync_read_word(ADDR_PRESENT, ids)
        for k, sid in enumerate(ids):
            if pos[k] is None:
                pos[k] = self.read_word(sid, ADDR_PRESENT)
        return pos

    def read_limits(self, ids):
        mins = [self.read_word(s, ADDR_MIN_LIMIT) for s in ids]
        maxs = [self.read_word(s, ADDR_MAX_LIMIT) for s in ids]
        return mins, maxs

    def torque(self, on):
        self.write(BROADCAST, ADDR_TORQUE, [1 if on else 0])

#!/usr/bin/env python3
"""Minimal bring-up probe for the JRS Core2 bridge (no dependency on tools/jrs).

    pip install pyserial
    python3 bridge/tools/bridge_probe.py --selftest
    python3 bridge/tools/bridge_probe.py PORT status        # BRIDGE_GET_STATUS
    python3 bridge/tools/bridge_probe.py PORT scan          # BRIDGE_SCAN (~3 s)
    python3 bridge/tools/bridge_probe.py PORT connect [NAME|ADDR]
    python3 bridge/tools/bridge_probe.py PORT disconnect
    python3 bridge/tools/bridge_probe.py PORT ping          # PING -> robot -> PONG
    python3 bridge/tools/bridge_probe.py PORT stream [SECS] # TELEM on, print mode/pitch/vbus
    python3 bridge/tools/bridge_probe.py PORT estop|clear   # host-side ACTION
    python3 bridge/tools/bridge_probe.py PORT monitor [SECS]

Wire format: docs/protocol.md (frame = 00 | COBS(msg | crc16_le) | 00, 921600 8N1).
"""
import struct
import sys
import time

BAUD = 921600
T = dict(PING=0x01, GET_INFO=0x02, STREAM_CONFIG=0x04, ACTION=0x06, PONG=0x41, INFO=0x42, ACK=0x43,
         TELEM=0x44, EVENT=0x45, LOG=0x46, STATUS=0x4C, B_GET_STATUS=0x80, B_CONNECT=0x81,
         B_DISCONNECT=0x82, B_SCAN=0x83, B_STATUS=0xC0, B_LOG=0xC1, B_SCAN_RESULT=0xC2, B_ACK=0xC3)
NAMES = {v: k for k, v in T.items()}
STATES = {0: "IDLE", 1: "SCANNING", 2: "CONNECTING", 3: "CONNECTED"}
STATUS_CODES = {0: "OK", 1: "BAD_LENGTH", 2: "BAD_ARG", 3: "BUSY", 4: "NOT_ALLOWED", 5: "UNKNOWN_TYPE",
                6: "FAILED", 7: "NOT_CONNECTED", 8: "ESTOPPED", 9: "UNKNOWN_PARAM", 10: "TIMEOUT"}
MODES = {0: "idle", 10: "self_right_prep", 11: "self_right_push", 20: "nd_self_right", 21: "nd_tipping",
         22: "nd_balancing", 23: "nd_exiting", 30: "ground_slap", 90: "estop", 91: "ota"}
BRIDGE_STATUS = struct.Struct("<BbH6sBBIIIII16s")  # BridgeStatusPayload, 48 bytes


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for b in data:
        if b == 0:
            out += bytes([len(block) + 1]) + block
            block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:
                out += b"\xff" + block
                block = bytearray()
    out += bytes([len(block) + 1]) + block
    return bytes(out)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        block = data[i + 1:i + code]
        if code == 0 or len(block) != code - 1 or 0 in block:
            return None
        out += block
        i += code
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def frame(msg):
    return b"\x00" + cobs_encode(msg + struct.pack("<H", crc16(msg))) + b"\x00"


def message(mtype, seq, payload=b"", flags=0):
    return struct.pack("<BBH", mtype, flags, seq) + payload


class Decoder:
    def __init__(self):
        self.buf, self.errors = bytearray(), 0

    def feed(self, data):
        msgs = []
        for b in data:
            if b != 0:
                self.buf.append(b)
                continue
            if self.buf:
                dec = cobs_decode(bytes(self.buf))
                if dec and len(dec) >= 6 and crc16(dec[:-2]) == struct.unpack("<H", dec[-2:])[0]:
                    msgs.append(dec[:-2])
                else:
                    self.errors += 1
            self.buf = bytearray()
        return msgs


def describe(m):
    mtype, flags, seq = struct.unpack_from("<BBH", m)
    p = m[4:]
    head = "%-14s seq=0x%04X%s" % (NAMES.get(mtype, "0x%02X" % mtype), seq, " R" if flags & 1 else "")
    if mtype == T["B_STATUS"] and len(p) >= BRIDGE_STATUS.size:
        st, rssi, mtu, addr, pv, _, up, to_r, from_r, drop, crc, name = BRIDGE_STATUS.unpack_from(p)
        return "%s %s rssi=%d mtu=%d addr=%s name=%s up=%.1fs to=%d from=%d drop=%d crc=%d proto=%d" % (
            head, STATES.get(st, st), rssi, mtu, ":".join("%02X" % b for b in reversed(addr)),
            name.rstrip(b"\0").decode(errors="replace"), up / 1000, to_r, from_r, drop, crc, pv)
    if mtype in (T["B_ACK"], T["ACK"]) and len(p) >= 8:
        for_type, status, _, value = struct.unpack_from("<BBHi", p)
        return "%s for=%s status=%s value=%d" % (head, NAMES.get(for_type, "0x%02X" % for_type),
                                                 STATUS_CODES.get(status, status), value)
    if mtype in (T["B_LOG"], T["LOG"]) and len(p) >= 5:
        t_ms, level = struct.unpack_from("<IB", p)
        return "%s t=%.3f L%d %s" % (head, t_ms / 1000, level, p[5:].decode(errors="replace"))
    if mtype == T["B_SCAN_RESULT"] and len(p) >= 7:
        addr, rssi = struct.unpack_from("<6sb", p)
        return "%s %s rssi=%d name=%s" % (head, ":".join("%02X" % b for b in reversed(addr)), rssi,
                                          p[7:].decode(errors="replace"))
    if mtype == T["STATUS"] and len(p) >= 32:
        f = struct.unpack_from("<IIIIIbBBBHBBI", p)
        return "%s mode=%s lease=%d gamepads=%d motors=%d loop=%dHz telem_dropped=%d" % (
            head, MODES.get(f[10], f[10]), f[11], f[7], f[8], f[9], f[12])
    if mtype == T["TELEM"] and len(p) >= 4:
        count, _, size = struct.unpack_from("<BBH", p)
        if count and len(p) >= 4 + count * size and size >= 112:
            s = p[4 + (count - 1) * size:]
            seq_s, = struct.unpack_from("<I", s, 0)
            flags_s, mode = struct.unpack_from("<HB", s, 14)
            pitch, = struct.unpack_from("<f", s, 20)
            vbus, = struct.unpack_from("<f", s, 108)
            return "%s n=%d seq=%d mode=%s pitch=%.1fdeg vbus=%.1fV flags=0x%04X" % (
                head, count, seq_s, MODES.get(mode, mode), pitch * 57.29578, vbus, flags_s)
    if mtype == T["PONG"] and len(p) >= 8:
        host_ms, robot_ms = struct.unpack_from("<II", p)
        return "%s rtt=%.1fms robot_up=%.1fs" % (head, (time.monotonic() * 1000 % 2**32) - host_ms, robot_ms / 1000)
    return "%s len=%d" % (head, len(m))


def open_port(port):
    import serial  # pyserial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, BAUD, 0.05
    s.dtr = False  # avoid the ESP32 auto-reset circuit where possible
    s.rts = False
    s.open()
    return s


def run(port, cmd, args):
    s = open_port(port)
    dec = Decoder()
    seq = 1
    seconds = float(args[0]) if args and cmd in ("stream", "monitor") else (5.0 if cmd == "scan" else 2.0)
    if cmd == "status":
        s.write(frame(message(T["B_GET_STATUS"], seq)))
    elif cmd == "scan":
        s.write(frame(message(T["B_SCAN"], seq)))
    elif cmd == "connect":
        s.write(frame(message(T["B_CONNECT"], seq, (args[0] if args else "").encode())))
    elif cmd == "disconnect":
        s.write(frame(message(T["B_DISCONNECT"], seq)))
    elif cmd == "ping":
        s.write(frame(message(T["PING"], seq, struct.pack("<I", int(time.monotonic() * 1000) % 2**32))))
    elif cmd in ("estop", "clear"):
        s.write(frame(message(T["ACTION"], seq, struct.pack("<B3xff", 1 if cmd == "estop" else 2, 0.0, 0.0))))
    elif cmd == "stream":
        s.write(frame(message(T["STREAM_CONFIG"], seq, struct.pack("<BBBB", 1, 10, 0, 0))))
    elif cmd != "monitor":
        sys.exit("unknown command %r" % cmd)
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            for m in dec.feed(s.read(4096)):
                mtype = m[0]
                if cmd != "monitor" and mtype == T["B_STATUS"] and m[1] & 1 == 0:
                    continue  # unsolicited 1 Hz status: only shown by "monitor"
                print(describe(m))
                if cmd in ("status", "connect", "disconnect", "estop", "clear") and m[1] & 1:
                    end = min(end, time.monotonic() + 0.2)
    finally:
        if cmd == "stream":
            s.write(frame(message(T["STREAM_CONFIG"], seq + 1, struct.pack("<BBBB", 0, 10, 0, 0))))
            time.sleep(0.1)
        s.close()
    if dec.errors:
        print("(%d undecodable frames - boot noise at reset is normal)" % dec.errors)


def selftest():
    assert crc16(b"123456789") == 0x29B1
    for data in (b"", b"\x00", b"\x00\x00", b"\x11\x00\x22", bytes(range(1, 255)) * 3, bytes(600)):
        assert cobs_decode(cobs_encode(data)) == data, data[:8]
    assert BRIDGE_STATUS.size == 48
    msg = message(T["PING"], 7, struct.pack("<I", 0x12345678))
    (got,) = Decoder().feed(b"rst:0x1 garbage\x00" + frame(msg))
    assert got == msg
    print("selftest ok")


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "--selftest":
        selftest()
    elif len(sys.argv) >= 3:
        run(sys.argv[1], sys.argv[2], sys.argv[3:])
    else:
        print(__doc__)

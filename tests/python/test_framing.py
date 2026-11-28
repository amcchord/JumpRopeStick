"""COBS + CRC-16 framing and the streaming decoder."""

from __future__ import annotations

import random
import unittest

from jrs.framing import (
    MAX_FRAME,
    FrameDecoder,
    cobs_decode,
    cobs_encode,
    cobs_max_encoded,
    crc16,
    decode_frame,
    encode_frame,
)
from jrs.protocol import MsgType, PingPayload, make


class CrcTest(unittest.TestCase):
    def test_check_value(self) -> None:
        self.assertEqual(crc16(b"123456789"), 0x29B1)

    def test_empty_and_init(self) -> None:
        self.assertEqual(crc16(b""), 0xFFFF)
        self.assertEqual(crc16(b"6789", crc16(b"12345")), crc16(b"123456789"))


class CobsTest(unittest.TestCase):
    CASES = [b"", b"\x00", b"\x00\x00", b"\x11\x22\x00\x33", b"\x11\x00\x00\x00", b"\x01"]

    def cases(self) -> list[bytes]:
        out = list(self.CASES)
        for n in (253, 254, 255, 508, 600):
            out.append(bytes(1 + (i % 255) for i in range(n)))
            out.append(bytes(1 + (i % 255) for i in range(n)) + b"\x00")
        rng = random.Random(7)
        for _ in range(200):
            out.append(bytes(rng.choice((0, 0, rng.randrange(256))) for _ in range(rng.randrange(0, 600))))
        return out

    def test_roundtrip(self) -> None:
        for c in self.cases():
            enc = cobs_encode(c)
            self.assertNotIn(0, enc)
            self.assertLessEqual(len(enc), cobs_max_encoded(len(c)))
            self.assertEqual(cobs_decode(enc), c)

    def test_known_vectors(self) -> None:
        # Wikipedia COBS examples
        self.assertEqual(cobs_encode(b"\x00"), b"\x01\x01")
        self.assertEqual(cobs_encode(b"\x00\x00"), b"\x01\x01\x01")
        self.assertEqual(cobs_encode(b"\x11\x22\x00\x33"), b"\x03\x11\x22\x02\x33")
        self.assertEqual(cobs_encode(b"\x11\x00\x00\x00"), b"\x02\x11\x01\x01\x01")
        block = bytes(range(1, 255))  # 254 non-zero bytes
        self.assertEqual(cobs_encode(block), b"\xff" + block + b"\x01")

    def test_malformed(self) -> None:
        for bad in (b"\x05\x11", b"\x02\x00", b"\x00"):
            with self.assertRaises(ValueError):
                cobs_decode(bad)


class FrameTest(unittest.TestCase):
    def msg(self, seq: int = 7) -> bytes:
        return make(MsgType.PING, PingPayload(0x12345678), seq=seq).encode()

    def test_frame_layout(self) -> None:
        f = encode_frame(self.msg())
        self.assertEqual(f[0], 0)
        self.assertEqual(f[-1], 0)
        self.assertNotIn(0, f[1:-1])
        self.assertEqual(decode_frame(f[1:-1]), self.msg())

    def test_rejects_bad_lengths(self) -> None:
        with self.assertRaises(ValueError):
            encode_frame(b"\x01\x02")
        with self.assertRaises(ValueError):
            encode_frame(b"\x01" * 513)
        encode_frame(b"\x01" * 512)

    def test_stream_with_garbage_and_duplicates(self) -> None:
        frame = encode_frame(self.msg())
        stream = b"ets Jun  8 2016 rst:0x1\x00\xff\x13" + frame + frame
        dec = FrameDecoder()
        got = dec.feed(stream)
        self.assertEqual(got, [self.msg(), self.msg()])
        self.assertGreaterEqual(dec.crc_errors, 1)
        self.assertEqual(dec.frames, 2)

    def test_byte_by_byte(self) -> None:
        msgs = [self.msg(i) for i in range(1, 20)]
        data = b"".join(encode_frame(m) for m in msgs)
        dec = FrameDecoder()
        got = []
        for b in data:
            got += dec.feed(bytes([b]))
        self.assertEqual(got, msgs)
        self.assertEqual(dec.crc_errors, 0)

    def test_corruption_resync(self) -> None:
        good = [self.msg(i) for i in range(1, 6)]
        frames = [bytearray(encode_frame(m)) for m in good]
        frames[2][3] ^= 0x40  # corrupt one byte inside frame 3
        dec = FrameDecoder()
        got = dec.feed(b"".join(bytes(f) for f in frames))
        self.assertEqual(got, [good[0], good[1], good[3], good[4]])
        self.assertEqual(dec.crc_errors, 1)

    def test_truncated_frame_then_good(self) -> None:
        f = encode_frame(self.msg(1))
        dec = FrameDecoder()
        got = dec.feed(f[: len(f) // 2] + encode_frame(self.msg(2)))
        self.assertEqual(got, [self.msg(2)])
        self.assertEqual(dec.crc_errors, 1)

    def test_empty_frames_ignored(self) -> None:
        dec = FrameDecoder()
        self.assertEqual(dec.feed(b"\x00\x00\x00\x00"), [])
        self.assertEqual(dec.crc_errors, 0)

    def test_overflow(self) -> None:
        dec = FrameDecoder()
        got = dec.feed(b"\x01" * (MAX_FRAME + 10) + encode_frame(self.msg(3)))
        self.assertEqual(got, [self.msg(3)])
        self.assertEqual(dec.overflows, 1)

    def test_largest_message(self) -> None:
        big = make(MsgType.OTA_DATA, None, bytes(i % 256 for i in range(508))).encode()
        self.assertEqual(len(big), 512)
        f = encode_frame(big)
        self.assertLessEqual(len(f), MAX_FRAME)
        self.assertEqual(FrameDecoder().feed(f), [big])


if __name__ == "__main__":
    unittest.main()

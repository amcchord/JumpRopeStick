"""Serial framing: COBS + CRC-16/CCITT-FALSE.

Python mirror of ``shared/jrs_protocol/include/jrs/framing.h``. A wire frame is::

    0x00 || COBS(message || crc16_le(message)) || 0x00

The encoder output is byte-for-byte identical to the C++ ``encodeFrame`` (this
is checked against the compiled header by ``tests/python/test_cpp_crosscheck.py``).
"""

from __future__ import annotations

import binascii

HEADER_SIZE = 4
MAX_MESSAGE = 512


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). ``crc16(b"123456789") == 0x29B1``."""
    # binascii.crc_hqx is the non-reflected CCITT CRC with a caller-supplied init value.
    return binascii.crc_hqx(bytes(data), crc)


def cobs_max_encoded(length: int) -> int:
    """Worst-case COBS output size for ``length`` input bytes (no delimiter)."""
    return length + length // 254 + 1


MAX_FRAME = cobs_max_encoded(MAX_MESSAGE + 2) + 2


def cobs_encode(data: bytes) -> bytes:
    """COBS-encode ``data``. The result contains no zero bytes and no delimiter."""
    out = bytearray()
    for segment in bytes(data).split(b"\x00"):
        while len(segment) >= 254:
            out.append(0xFF)
            out += segment[:254]
            segment = segment[254:]
        out.append(len(segment) + 1)
        out += segment
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """Decode a COBS block (without delimiters). Raises ``ValueError`` if malformed."""
    data = bytes(data)
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise ValueError("zero byte inside COBS frame")
        end = i + code
        if end > n:
            raise ValueError("truncated COBS block")
        block = data[i + 1 : end]
        if b"\x00" in block:
            raise ValueError("zero byte inside COBS block")
        out += block
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def encode_frame(message: bytes) -> bytes:
    """Build a complete wire frame (leading and trailing 0x00) for one message."""
    message = bytes(message)
    if not HEADER_SIZE <= len(message) <= MAX_MESSAGE:
        raise ValueError(f"message length {len(message)} outside {HEADER_SIZE}..{MAX_MESSAGE}")
    crc = crc16(message)
    body = message + bytes((crc & 0xFF, crc >> 8))
    return b"\x00" + cobs_encode(body) + b"\x00"


def decode_frame(raw: bytes) -> bytes:
    """Decode the bytes between two delimiters into a message; raises ``ValueError``."""
    body = cobs_decode(raw)
    if len(body) < HEADER_SIZE + 2:
        raise ValueError("frame too short")
    if len(body) > MAX_MESSAGE + 2:
        raise ValueError("frame too long")
    msg, want = body[:-2], body[-2] | (body[-1] << 8)
    if crc16(msg) != want:
        raise ValueError("CRC mismatch")
    return msg


class FrameDecoder:
    """Streaming frame decoder with resynchronisation.

    Feed arbitrary chunks of received bytes; complete, CRC-checked messages are
    returned. Garbage (boot ROM output, partial frames after a reset) is
    discarded up to the next delimiter and counted in :attr:`crc_errors`;
    empty frames (two delimiters in a row) are ignored silently, exactly like
    the C++ ``jrs::FrameDecoder``.
    """

    def __init__(self) -> None:
        self._raw = bytearray()
        self._overflow = False
        self.frames = 0
        self.crc_errors = 0
        self.overflows = 0

    def reset(self) -> None:
        """Drop any partially received frame."""
        self._raw.clear()
        self._overflow = False

    def _append(self, chunk: bytes) -> None:
        if self._overflow:
            return
        if len(self._raw) + len(chunk) > MAX_FRAME:
            self._overflow = True
            self._raw.clear()
        else:
            self._raw += chunk

    def _finish(self) -> bytes | None:
        msg = None
        if self._overflow:
            self.overflows += 1
        elif self._raw:
            try:
                msg = decode_frame(bytes(self._raw))
                self.frames += 1
            except ValueError:
                self.crc_errors += 1
        self.reset()
        return msg

    def feed(self, data: bytes) -> list[bytes]:
        """Push received bytes; return every complete message they finish."""
        out: list[bytes] = []
        data = bytes(data)
        start = 0
        while True:
            idx = data.find(0, start)
            if idx < 0:
                if start < len(data):
                    self._append(data[start:])
                return out
            if idx > start:
                self._append(data[start:idx])
            msg = self._finish()
            if msg is not None:
                out.append(msg)
            start = idx + 1

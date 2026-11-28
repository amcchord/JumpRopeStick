"""Expose a :class:`SimRobot` behind a fake Core2 bridge on a pseudo-terminal.

``python -m jrs sim --pty`` prints the device path; point the real
``SerialBridgeTransport`` (``--via ble --port <path>``) at it to exercise the
full serial path (pyserial, COBS framing, bridge-local messages).
"""

from __future__ import annotations

import os
import queue
import select
import threading
import time
import tty

from ..framing import FrameDecoder, encode_frame
from .bridge import FakeBridge
from .robot import SimRobot


class PtyBridgeServer:
    """Serve ``robot`` on a pty until :meth:`close`. POSIX only."""

    def __init__(self, robot: SimRobot, status_period: float = 1.0) -> None:
        self.robot = robot
        self.master, self.slave = os.openpty()
        tty.setraw(self.master)
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)  # never block on a full pty buffer (nobody reading)
        self.path = os.ttyname(self.slave)
        self._out: queue.Queue[bytes | None] = queue.Queue()
        self._dec = FrameDecoder()
        self.bridge = FakeBridge(robot, self._out.put, status_period=status_period)
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []

    def start(self) -> "PtyBridgeServer":
        self.bridge.start()
        self.bridge.connect()
        for target, name in ((self._read_loop, "jrs-pty-read"), (self._write_loop, "jrs-pty-write")):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)
        return self

    def close(self) -> None:
        self._stop.set()
        self._out.put(None)
        self.bridge.close()
        for t in self._threads:
            t.join(timeout=1.0)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            try:
                r, _, _ = select.select([self.master], [], [], 0.1)
                if not r:
                    continue
                data = os.read(self.master, 4096)
            except BlockingIOError:
                continue
            except OSError:
                return
            for msg in self._dec.feed(data):
                self.bridge.from_host(msg)
            self.bridge.crc_errors = self._dec.crc_errors

    def _write_loop(self) -> None:
        while True:
            item = self._out.get()
            if item is None or self._stop.is_set():
                return
            frame = encode_frame(item)
            deadline = time.monotonic() + 0.05
            while frame and not self._stop.is_set():
                try:
                    n = os.write(self.master, frame)
                    frame = frame[n:]
                except BlockingIOError:
                    if time.monotonic() > deadline:
                        break  # no reader: drop the frame like an unread UART would
                    select.select([], [self.master], [], 0.05)
                except OSError:
                    return

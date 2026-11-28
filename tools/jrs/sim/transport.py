"""In-process transport to a :class:`SimRobot` (behaves like the BLE bridge link)."""

from __future__ import annotations

import queue
import threading
import time
from typing import Any

from ..framing import FrameDecoder, encode_frame
from ..protocol import Message
from ..transport.base import Transport
from .bridge import FakeBridge
from .robot import SimRobot


class SimTransport(Transport):
    """Host <-> fake bridge <-> :class:`SimRobot`, all in this process.

    Messages are COBS-framed and de-framed in both directions (``framed=True``)
    and delivered on a separate thread, like a real serial link.
    """

    kind = "sim"
    has_bridge = True

    def __init__(
        self,
        robot: SimRobot | None = None,
        *,
        framed: bool = True,
        latency: float = 0.0,
        timeout: float = 2.0,
        status_period: float = 1.0,
        **robot_kwargs: Any,
    ) -> None:
        super().__init__(timeout)
        self._owns_robot = robot is None
        self.robot = robot or SimRobot(**robot_kwargs)
        self.framed = framed
        self.latency = latency
        self.mtu = self.robot.mtu
        self._q: queue.Queue[bytes | None] = queue.Queue()
        self._host_dec = FrameDecoder()
        self._bridge_dec = FrameDecoder()
        self.bridge = FakeBridge(self.robot, self._to_host, status_period=status_period)
        self._thread: threading.Thread | None = None
        self._wlock = threading.Lock()

    def open(self) -> "SimTransport":
        if self._thread is None:
            self._thread = threading.Thread(target=self._deliver, name="jrs-sim-link", daemon=True)
            self._thread.start()
            self.bridge.start()
            self.bridge.connect()
        return self

    def close(self) -> None:
        self.bridge.close()
        if self._thread is not None:
            self._q.put(None)
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._owns_robot:
            self.robot.close()
        super().close()

    def _write(self, data: bytes) -> None:
        with self._wlock:
            if self.framed:
                for msg in self._bridge_dec.feed(encode_frame(data)):
                    self.bridge.from_host(msg)
            else:
                self.bridge.from_host(data)

    def _to_host(self, data: bytes) -> None:
        self._q.put(encode_frame(data) if self.framed else data)

    def _deliver(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                return
            if self.latency:
                time.sleep(self.latency)
            raws = self._host_dec.feed(item) if self.framed else [item]
            for raw in raws:
                try:
                    self.router.dispatch(Message.decode(raw))
                except Exception:  # never kill the delivery thread
                    continue

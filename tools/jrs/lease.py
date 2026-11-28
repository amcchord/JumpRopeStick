"""Control-lease keeper: background HEARTBEAT at 10 Hz (``docs/protocol.md`` section 3.1)."""

from __future__ import annotations

import threading
from typing import TYPE_CHECKING

from .errors import JrsError
from .protocol import AckPayload, MsgType, Status

if TYPE_CHECKING:
    from .client import Robot


class LeaseKeeper:
    """Hold the robot's control lease while the ``with`` block runs.

    ``with robot.lease(): robot.action("balance_start"); time.sleep(10)``

    On exit the lease is released (``ACT_RELEASE``) unless ``release=False``.
    The lease is also lost if heartbeats stop for ``link.lease_ms`` (500 ms by
    default): the robot then aborts running state machines and slackens the arms.
    """

    def __init__(self, robot: "Robot", hz: float = 10.0, release: bool = True) -> None:
        if hz < 5:
            raise ValueError("heartbeats must be sent at >= 5 Hz")
        self.robot = robot
        self.period = 1.0 / hz
        self.release_on_exit = release
        self.sent = 0
        self.errors = 0
        self.last_error: Exception | None = None
        #: Set when the robot rejected a heartbeat because it is e-stopped.
        self.estopped = threading.Event()
        #: Set when the bridge reports no BLE link to the robot (heartbeats are being dropped).
        self.link_lost = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sub = None

    @property
    def active(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> "LeaseKeeper":
        if self.active:
            return self
        self._stop.clear()
        self._sub = self.robot.transport.subscribe({MsgType.ACK, MsgType.BRIDGE_ACK})
        self._beat()
        self._thread = threading.Thread(target=self._run, name="jrs-lease", daemon=True)
        self._thread.start()
        return self

    def _beat(self) -> None:
        try:
            self.robot.heartbeat()
            self.sent += 1
        except JrsError as exc:
            self.errors += 1
            self.last_error = exc
        if self._sub is not None:
            for m in self._sub.drain():
                ack = m.body(AckPayload)
                if ack.for_type != MsgType.HEARTBEAT:
                    continue
                if m.type == MsgType.ACK and ack.status == Status.ESTOPPED:
                    self.estopped.set()
                elif m.type == MsgType.BRIDGE_ACK and ack.status == Status.NOT_CONNECTED:
                    self.link_lost.set()

    def _run(self) -> None:
        while not self._stop.wait(self.period):
            self._beat()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._sub is not None:
            self._sub.close()
            self._sub = None
        if self.release_on_exit:
            try:
                self.robot.release()
            except JrsError as exc:
                self.last_error = exc

    def __enter__(self) -> "LeaseKeeper":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()

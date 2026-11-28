"""Fake M5Stack Core2 bridge (``docs/protocol.md`` section 4) in front of a :class:`SimRobot`.

Mirrors the real bridge's conventions:

* seqs 0xFF00-0xFFFF are the bridge's own (1 Hz BRIDGE_STATUS, BRIDGE_LOG, on-screen
  E-STOP / clear ACTIONs, GET_INFO on connect); robot replies to those keep that seq;
* dropped host->robot messages get BRIDGE_ACK{for_type, NOT_CONNECTED | BUSY | BAD_LENGTH(value=max)};
* BRIDGE_CONNECT is acked when accepted and connects afterwards (filter = exact name,
  case-insensitive, or BLE address); BRIDGE_DISCONNECT pauses auto-connect;
* BRIDGE_SCAN -> BRIDGE_SCAN_RESULT* then BRIDGE_ACK{value=count, HF_LAST}; BUSY while connecting;
* BRIDGE_STATUS is also sent unsolicited when the link goes up or down;
* robot notifications outside 0x40-0x7F are dropped.
"""

from __future__ import annotations

import threading
import time
from typing import Callable

from ..protocol import (
    BRIDGE_SEQ_BASE,
    PROTOCOL_VERSION,
    AckPayload,
    Action,
    ActionPayload,
    BridgeLinkState,
    BridgeScanResultPayload,
    BridgeStatusPayload,
    HeaderFlag,
    Message,
    MsgType,
    Status,
    is_bridge_command,
    is_robot_bound,
    is_robot_origin,
    make,
)
from .robot import SimRobot

Sink = Callable[[bytes], None]
SIM_ADDR = bytes([0xA0, 0x51, 0x33, 0x22, 0x11, 0xC0])  # LSB first -> "C0:11:22:33:51:A0"


def addr_str(addr: bytes) -> str:
    return ":".join(f"{b:02X}" for b in reversed(addr))


class FakeBridge:
    """Forwards robot-bound messages, answers bridge-local ones, sends BRIDGE_STATUS at 1 Hz."""

    def __init__(self, robot: SimRobot | None, to_host: Sink, status_period: float = 1.0,
                 connect_delay: float = 0.15) -> None:
        self.robot = robot
        self.to_host = to_host
        self.status_period = status_period
        self.connect_delay = connect_delay
        self.state = BridgeLinkState.IDLE
        self.started = time.monotonic()
        self.to_robot = 0
        self.from_robot = 0
        self.dropped = 0
        self.crc_errors = 0
        #: Test hooks: reject the next N robot-bound messages with BUSY; cap message length.
        self.busy_next = 0
        self.max_len: int | None = None
        self._seq = BRIDGE_SEQ_BASE
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._connect_timer: threading.Timer | None = None

    # ---- lifecycle ----------------------------------------------------------------
    def start(self) -> "FakeBridge":
        if self._thread is None and self.status_period > 0:
            self._thread = threading.Thread(target=self._status_loop, name="jrs-sim-bridge", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._connect_timer is not None:
            self._connect_timer.cancel()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self.disconnect(notify=False)

    def _status_loop(self) -> None:
        while not self._stop.wait(self.status_period):
            self._send_status()

    # ---- robot link -----------------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self.state == BridgeLinkState.CONNECTED

    def _matches(self, name_filter: str) -> bool:
        if self.robot is None:
            return False
        f = name_filter.strip().lower()
        return not f or f == self.robot.name.lower() or f == addr_str(SIM_ADDR).lower()

    def connect(self, name_filter: str = "", sync: bool = True) -> None:
        """Connect now (``sync``) or after ``connect_delay`` like the real bridge."""
        if self._connect_timer is not None:
            self._connect_timer.cancel()
            self._connect_timer = None
        if self.connected:
            self.disconnect()
        if not self._matches(name_filter):
            self.state = BridgeLinkState.SCANNING  # keeps looking; never finds it in the sim
            return
        if sync:
            self._link_up()
            return
        self.state = BridgeLinkState.CONNECTING
        self._connect_timer = threading.Timer(self.connect_delay, self._link_up)
        self._connect_timer.daemon = True
        self._connect_timer.start()

    def _link_up(self) -> None:
        if self.robot is None or self._stop.is_set():
            return
        self.robot.connect_link(self._from_robot, self.robot.mtu)
        self.state = BridgeLinkState.CONNECTED
        self._send_status()
        self.robot.handle(make(MsgType.GET_INFO, seq=self._next_seq()).encode())  # like the real bridge

    def disconnect(self, notify: bool = True) -> None:
        was = self.connected
        if was and self.robot is not None:
            self.robot.disconnect_link()
        self.state = BridgeLinkState.IDLE
        if was and notify:
            self._send_status()

    def _from_robot(self, data: bytes) -> None:
        if not data or not is_robot_origin(data[0]):
            return  # the bridge drops robot notifications outside 0x40-0x7F
        self.from_robot += 1
        self.to_host(data)

    # ---- bridge-originated messages ---------------------------------------------------------
    def _next_seq(self) -> int:
        with self._lock:
            self._seq = BRIDGE_SEQ_BASE + ((self._seq - BRIDGE_SEQ_BASE + 1) % 0x100)
            return self._seq

    def _send(self, msg: Message) -> None:
        self.to_host(msg.encode())

    def _send_status(self) -> None:
        self._send(make(MsgType.BRIDGE_STATUS, self.status(), seq=self._next_seq()))

    def press_estop(self) -> None:
        """The on-screen E-STOP button (works without a host)."""
        if self.connected and self.robot is not None:
            msg = make(MsgType.ACTION, ActionPayload(action=Action.ESTOP), seq=self._next_seq())
            self.robot.handle(msg.encode())

    def hold_clear_estop(self) -> None:
        if self.connected and self.robot is not None:
            msg = make(MsgType.ACTION, ActionPayload(action=Action.CLEAR_ESTOP), seq=self._next_seq())
            self.robot.handle(msg.encode())

    def _bridge_ack(self, req: Message, status: int = Status.OK, value: int = 0, flags: int = 0) -> None:
        ack = AckPayload(for_type=req.type, status=status, value=value)
        self._send(make(MsgType.BRIDGE_ACK, ack, seq=req.seq, flags=HeaderFlag.REPLY | flags))

    def status(self) -> BridgeStatusPayload:
        r = self.robot
        up = self.connected and r is not None
        return BridgeStatusPayload(
            state=self.state,
            rssi=-48 if up else 0,
            mtu=r.mtu if up and r else 0,
            addr=SIM_ADDR if up else b"\x00" * 6,
            protocol_version=PROTOCOL_VERSION,
            uptime_ms=int((time.monotonic() - self.started) * 1000),
            to_robot=self.to_robot,
            from_robot=self.from_robot,
            dropped=self.dropped,
            crc_errors=self.crc_errors,
            robot_name=r.name if up and r else "",
        )

    # ---- host side --------------------------------------------------------------------
    def from_host(self, data: bytes) -> None:
        """One complete message from the host (already de-framed)."""
        try:
            msg = Message.decode(data)
        except Exception:
            return
        if is_robot_bound(msg.type):
            limit = self.max_len or ((self.robot.mtu - 3) if self.robot else 512)
            if not self.connected or self.robot is None:
                self.dropped += 1
                self._bridge_ack(msg, Status.NOT_CONNECTED)
            elif len(data) > limit:
                self.dropped += 1
                self._bridge_ack(msg, Status.BAD_LENGTH, limit)
            elif self.busy_next > 0:
                self.busy_next -= 1
                self.dropped += 1
                self._bridge_ack(msg, Status.BUSY)
            else:
                self.to_robot += 1
                self.robot.handle(data)
        elif is_bridge_command(msg.type):
            self._local(msg)

    def _local(self, msg: Message) -> None:
        t = msg.type
        if t == MsgType.BRIDGE_GET_STATUS:
            self._send(make(MsgType.BRIDGE_STATUS, self.status(), seq=msg.seq, flags=HeaderFlag.REPLY))
        elif t == MsgType.BRIDGE_CONNECT:
            self._bridge_ack(msg)  # accepted; the connection happens afterwards
            self.connect(msg.tail_text(0), sync=False)
        elif t == MsgType.BRIDGE_DISCONNECT:
            if self._connect_timer is not None:
                self._connect_timer.cancel()
            self.disconnect()
            self._bridge_ack(msg)
        elif t == MsgType.BRIDGE_SCAN:
            if self.state == BridgeLinkState.CONNECTING:
                self._bridge_ack(msg, Status.BUSY, 0, HeaderFlag.LAST)
                return
            n = 0
            if self.robot is not None:
                res = BridgeScanResultPayload(addr=SIM_ADDR, rssi=-48)
                self._send(make(MsgType.BRIDGE_SCAN_RESULT, res, self.robot.name, seq=msg.seq, flags=HeaderFlag.REPLY))
                n = 1
            self._bridge_ack(msg, Status.OK, n, HeaderFlag.LAST)
        else:
            self._bridge_ack(msg, Status.UNKNOWN_TYPE)

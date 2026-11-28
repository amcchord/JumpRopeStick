"""Transport interface shared by the serial bridge, WiFi, and simulator links.

Higher layers (:class:`jrs.Robot`) only use the methods defined here, so they
do not care whether messages travel over BLE (via the Core2 bridge), HTTP, or
an in-process simulator.

Incoming messages are routed by :class:`MessageRouter`:

* replies (matching ``seq`` and an accepted type) complete a pending request;
* everything else (TELEM, EVENT, STATUS, LOG, DUMP_DATA, bridge status, ...)
  is copied to every :class:`Subscription` whose type filter matches.
"""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Iterable, Iterator

from ..errors import LinkError, LinkTimeout, NotSupported, ProtocolError, RobotError
from ..protocol import (
    BRIDGE_SEQ_BASE,
    HOST_SEQ_MAX,
    AckPayload,
    DumpEndPayload,
    DumpPayload,
    Message,
    MsgType,
    SchemaChunkHeader,
    SchemaGetPayload,
    Status,
    StreamConfigPayload,
    make,
    split_telem,
)

# Types that are streams unless flagged HF_REPLY.
STREAM_TYPES = frozenset(
    {
        MsgType.TELEM,
        MsgType.EVENT,
        MsgType.LOG,
        MsgType.STATUS,
        MsgType.DUMP_DATA,
        MsgType.BRIDGE_STATUS,
        MsgType.BRIDGE_LOG,
    }
)
ACK_TYPES = frozenset({MsgType.ACK, MsgType.BRIDGE_ACK})

ProgressFn = Callable[[int, int], None]


class Subscription:
    """A queue of routed messages whose type is in ``types`` (``None`` = all unclaimed)."""

    def __init__(self, router: "MessageRouter", types: Iterable[int] | None, maxsize: int = 200_000) -> None:
        self._router = router
        self.types = frozenset(int(t) for t in types) if types is not None else None
        self._q: queue.Queue[Message] = queue.Queue(maxsize)
        self.dropped = 0

    def matches(self, msg: Message) -> bool:
        return self.types is None or msg.type in self.types

    def put(self, msg: Message) -> None:
        try:
            self._q.put_nowait(msg)
        except queue.Full:
            self.dropped += 1

    def get(self, timeout: float | None = None) -> Message | None:
        """Next message, or ``None`` on timeout."""
        try:
            return self._q.get(timeout=timeout) if timeout != 0 else self._q.get_nowait()
        except queue.Empty:
            return None

    def drain(self) -> list[Message]:
        out = []
        while True:
            m = self.get(0)
            if m is None:
                return out
            out.append(m)

    def close(self) -> None:
        self._router.unsubscribe(self)

    def __enter__(self) -> "Subscription":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


class PendingReply:
    """A request waiting for its reply (or replies)."""

    def __init__(
        self,
        seq: int,
        request_type: int,
        accept: Iterable[int],
        done: Callable[[Message], bool] | None = None,
        callback: Callable[[Message], None] | None = None,
    ) -> None:
        self.seq = seq
        self.request_type = request_type
        self.accept = frozenset(int(t) for t in accept) | ACK_TYPES
        self._done = done
        self.callback = callback
        self.replies: list[Message] = []
        self.error: BaseException | None = None
        self.event = threading.Event()
        self.created = time.monotonic()

    def matches(self, msg: Message) -> bool:
        if msg.seq != self.seq or msg.seq >= BRIDGE_SEQ_BASE or msg.type not in self.accept:
            return False
        if msg.type in STREAM_TYPES and not msg.is_reply:
            return False
        if msg.type == MsgType.BRIDGE_ACK:
            # The bridge rejects a dropped host->robot message with BRIDGE_ACK{for_type, status}
            # (NOT_CONNECTED, BUSY = back-pressure, BAD_LENGTH = too big for the MTU).
            try:
                return AckPayload.unpack(msg.payload).for_type == self.request_type
            except ProtocolError:
                return False
        return True

    def offer(self, msg: Message) -> None:
        self.replies.append(msg)
        if self.callback is not None:
            self.callback(msg)
        if msg.type in ACK_TYPES or self._done is None or self._done(msg):
            self.event.set()

    def fail(self, error: BaseException) -> None:
        self.error = error
        self.event.set()

    @property
    def done(self) -> bool:
        return self.event.is_set()

    def wait(self, timeout: float) -> list[Message]:
        if not self.event.wait(timeout):
            from ..protocol import msg_type_name

            raise LinkTimeout(f"no reply to {msg_type_name(self.request_type)} (seq {self.seq}) within {timeout:.1f} s")
        if self.error is not None:
            raise self.error
        return self.replies


class MessageRouter:
    """Demultiplexes incoming messages to pending requests and subscriptions."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._pending: dict[int, PendingReply] = {}
        self._subs: list[Subscription] = []
        self.unclaimed = 0
        self.received = 0
        self.closed_error: BaseException | None = None

    def register(self, p: PendingReply) -> None:
        with self._lock:
            if self.closed_error is not None:
                raise LinkError(str(self.closed_error))
            self._pending[p.seq] = p

    def unregister(self, p: PendingReply) -> None:
        with self._lock:
            if self._pending.get(p.seq) is p:
                del self._pending[p.seq]

    def subscribe(self, types: Iterable[int] | None = None) -> Subscription:
        sub = Subscription(self, types)
        with self._lock:
            self._subs.append(sub)
        return sub

    def unsubscribe(self, sub: Subscription) -> None:
        with self._lock:
            if sub in self._subs:
                self._subs.remove(sub)

    def dispatch(self, msg: Message) -> None:
        """Route one incoming message: to its pending request, else to matching subscriptions."""
        with self._lock:
            self.received += 1
            p = self._pending.get(msg.seq) if msg.seq < BRIDGE_SEQ_BASE else None
            target = p if p is not None and p.matches(msg) else None
            subs = [s for s in self._subs if s.matches(msg)] if target is None else []
        if target is not None:
            target.offer(msg)
            return
        if not subs:
            self.unclaimed += 1
        for s in subs:
            s.put(msg)

    def close(self, error: BaseException) -> None:
        with self._lock:
            self.closed_error = error
            pending = list(self._pending.values())
            self._pending.clear()
        for p in pending:
            p.fail(error)


def check_ack(replies: list[Message], for_type: int | None = None) -> list[Message]:
    """Raise :class:`RobotError` if the replies contain a non-OK ACK/BRIDGE_ACK.

    A BRIDGE_ACK error means the bridge dropped the message (it never reached the
    robot); ``RobotError.from_bridge`` is then True and BUSY is safe to retry.
    """
    for m in replies:
        if m.type in ACK_TYPES:
            ack = m.body(AckPayload)
            if ack.status != Status.OK:
                err = RobotError(ack.status, ack.for_type or (for_type or 0), ack.value)
                err.from_bridge = m.type == MsgType.BRIDGE_ACK
                raise err
    return replies


@dataclass
class DumpResult:
    """Samples downloaded from the robot's telemetry ring."""

    samples: list[bytes] = field(default_factory=list)
    sample_size: int = 0
    schema_hash: int | None = None
    first_seq: int = 0
    last_seq: int = 0
    status: int = Status.OK


class Transport:
    """Common interface for every link. Subclasses implement :meth:`_write`."""

    kind = "?"
    #: True when a Core2 bridge sits between host and robot (BRIDGE_* commands work).
    has_bridge = False

    def __init__(self, timeout: float = 2.0) -> None:
        self.timeout = timeout
        self.router = MessageRouter()
        self._seq = 0
        self._seq_lock = threading.Lock()
        self.sent = 0
        #: Link MTU if known (0 = unknown / not BLE); used to size OTA chunks.
        self.mtu = 0

    # ---- lifecycle ----------------------------------------------------------
    def open(self) -> "Transport":
        return self

    def close(self) -> None:
        self.router.close(LinkError("transport closed"))

    def __enter__(self) -> "Transport":
        return self.open()

    def __exit__(self, *exc: object) -> None:
        self.close()

    # ---- raw messages ---------------------------------------------------------
    def next_seq(self) -> int:
        """1..0xFEFF (never 0; 0xFF00+ belongs to the bridge)."""
        with self._seq_lock:
            self._seq = (self._seq % HOST_SEQ_MAX) + 1
            return self._seq

    def _write(self, data: bytes) -> None:
        raise NotImplementedError

    def send(self, msg: Message) -> Message:
        """Send without waiting for a reply (assigns a seq if 0). Returns the message."""
        if msg.seq == 0 or msg.seq > HOST_SEQ_MAX:
            msg.seq = self.next_seq()
        if self.router.closed_error is not None:
            raise LinkError(f"link closed: {self.router.closed_error}")
        self._write(msg.encode())
        self.sent += 1
        return msg

    def request_async(
        self,
        msg: Message,
        accept: Iterable[int],
        done: Callable[[Message], bool] | None = None,
        callback: Callable[[Message], None] | None = None,
    ) -> PendingReply:
        """Send ``msg`` and return a :class:`PendingReply` (caller must :meth:`release` it)."""
        if msg.seq == 0 or msg.seq > HOST_SEQ_MAX:
            msg.seq = self.next_seq()
        p = PendingReply(msg.seq, msg.type, accept, done, callback)
        self.router.register(p)
        try:
            self.send(msg)
        except BaseException:
            self.router.unregister(p)
            raise
        return p

    def release(self, p: PendingReply) -> None:
        self.router.unregister(p)

    def request(
        self,
        msg: Message,
        accept: Iterable[int],
        done: Callable[[Message], bool] | None = None,
        timeout: float | None = None,
    ) -> list[Message]:
        """Send ``msg`` and wait until ``done(reply)`` (default: first reply). Returns all replies."""
        p = self.request_async(msg, accept, done)
        try:
            return p.wait(self.timeout if timeout is None else timeout)
        finally:
            self.release(p)

    def subscribe(self, types: Iterable[int] | None = None) -> Subscription:
        """Receive unclaimed messages of the given types until the subscription is closed."""
        return self.router.subscribe(types)

    def collect(
        self,
        msg: Message,
        types: Iterable[int],
        done: Callable[[Message], bool],
        timeout: float | None = None,
    ) -> list[Message]:
        """Send ``msg`` and gather messages of ``types`` (any seq) until ``done`` returns True."""
        timeout = self.timeout if timeout is None else timeout
        out: list[Message] = []
        with self.subscribe(types) as sub:
            self.send(msg)
            deadline = time.monotonic() + timeout
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise LinkTimeout(f"no complete answer to {msg.type_name} within {timeout:.1f} s")
                m = sub.get(left)
                if m is None:
                    continue
                out.append(m)
                if done(m):
                    return out

    # ---- higher-level operations (message-based defaults) ----------------------
    def start_stream(self, divider: int = 1, logs: bool = False) -> None:
        """Start live TELEM (and LOG if ``logs``)."""
        msg = make(MsgType.STREAM_CONFIG, StreamConfigPayload(enable=1, divider=divider, logs=int(logs)))
        check_ack(self.request(msg, {MsgType.ACK}))

    def stop_stream(self) -> None:
        msg = make(MsgType.STREAM_CONFIG, StreamConfigPayload(enable=0, divider=1, logs=0))
        check_ack(self.request(msg, {MsgType.ACK}))

    def fetch_schema_json(self) -> bytes:
        """Download the robot's canonical schema JSON with SCHEMA_GET chunks."""
        buf = bytearray()
        total: int | None = None
        while total is None or len(buf) < total:
            replies = check_ack(
                self.request(make(MsgType.SCHEMA_GET, SchemaGetPayload(offset=len(buf))), {MsgType.SCHEMA_CHUNK})
            )
            m = replies[-1]
            hdr = m.body(SchemaChunkHeader)
            data = m.payload[SchemaChunkHeader.wire_size() :]
            if hdr.offset != len(buf):
                raise ProtocolError(f"SCHEMA_CHUNK offset {hdr.offset} != requested {len(buf)}")
            total = hdr.total
            if not data:
                break
            buf += data
        return bytes(buf)

    def dump(
        self,
        from_seq: int = 0,
        max_count: int = 0,
        progress: ProgressFn | None = None,
        idle_timeout: float = 5.0,
    ) -> DumpResult:
        """Replay the robot's telemetry ring (DUMP -> DUMP_DATA* -> DUMP_END)."""
        result = DumpResult()
        types = {MsgType.DUMP_DATA, MsgType.DUMP_END, MsgType.ACK, MsgType.BRIDGE_ACK}
        with self.subscribe(types) as sub:
            self.send(make(MsgType.DUMP, DumpPayload(from_seq=from_seq, max_count=max_count)))
            expected = max_count
            while True:
                m = sub.get(idle_timeout)
                if m is None:
                    try:
                        self.send(make(MsgType.DUMP_CANCEL))
                    except LinkError:
                        pass
                    raise LinkTimeout(f"dump stalled after {len(result.samples)} samples")
                if m.type == MsgType.DUMP_DATA:
                    hdr, samples = split_telem(m)
                    result.sample_size = hdr.sample_size
                    result.samples.extend(samples)
                    if progress:
                        progress(len(result.samples), expected)
                elif m.type == MsgType.DUMP_END:
                    end = m.body(DumpEndPayload)
                    result.first_seq, result.last_seq, result.status = end.first_seq, end.last_seq, end.status
                    return result
                else:
                    ack = m.body(AckPayload)
                    if ack.for_type == MsgType.DUMP and ack.status != Status.OK:
                        raise RobotError(ack.status, ack.for_type, ack.value)

    def ota(self, image: bytes, progress: ProgressFn | None = None, sha256: bytes | None = None) -> None:
        """Flash ``image`` (windowed OTA_DATA over the link)."""
        from ..ota import ota_via_link

        ota_via_link(self, image, progress=progress, sha256=sha256)

    def http_json(self, method: str, path: str, body: object | None = None) -> object:
        """WiFi-only JSON endpoints (``/api/info``, ``/api/params``, ...)."""
        raise NotSupported(f"{self.kind} transport has no HTTP API")

    def iter_messages(self, sub: Subscription, until: float) -> Iterator[Message]:
        """Yield messages from ``sub`` until monotonic time ``until``."""
        while True:
            left = until - time.monotonic()
            if left <= 0:
                return
            m = sub.get(min(left, 0.1))
            if m is not None:
                yield m

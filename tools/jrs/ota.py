"""Firmware update over the link (``docs/protocol.md`` section 3.6).

``OTA_BEGIN`` -> windowed ``OTA_DATA`` (<= 4 chunks in flight, each answered by
``OTA_STATUS``) -> ``OTA_END``. When the robot reports an offset mismatch
(``ST_BAD_ARG``) or a reply goes missing, the host resumes from the robot's
``received`` count. WiFi uses ``POST /api/ota`` instead (see ``WifiTransport.ota``).
"""

from __future__ import annotations

import hashlib
import queue
import time
from typing import TYPE_CHECKING, Callable

from .errors import LinkError, LinkTimeout, OtaError, RobotError
from .protocol import (
    MAX_MESSAGE,
    HEADER_SIZE,
    AckPayload,
    Message,
    MsgType,
    OtaBeginPayload,
    OtaDataPayload,
    OtaStatusPayload,
    Status,
    make,
    ota_chunk_for_mtu,
    status_name,
)

if TYPE_CHECKING:
    from .transport.base import PendingReply, Transport

WINDOW = 4
BEGIN_TIMEOUT = 20.0  # erasing the OTA partition can take seconds
CHUNK_TIMEOUT = 5.0
END_TIMEOUT = 30.0
MAX_RETRIES = 20
MAX_BUSY = 500  # BRIDGE_ACK BUSY replies tolerated per update


def chunk_size_for(transport: "Transport") -> int:
    """OTA payload bytes per message for this link."""
    cap = MAX_MESSAGE - HEADER_SIZE - OtaDataPayload.wire_size()
    mtu = getattr(transport, "mtu", 0) or 0
    if mtu:
        return max(16, min(cap, ota_chunk_for_mtu(mtu)))
    return cap


def _request_retry_busy(transport: "Transport", msg: Message, timeout: float, attempts: int = 8) -> AckPayload:
    """Request expecting an ACK; retries when the bridge reports BLE back-pressure (BRIDGE_ACK BUSY)."""
    delay = 0.05
    for i in range(attempts):
        replies = transport.request(msg, {MsgType.ACK}, timeout=timeout)
        last = replies[-1]
        ack = last.body(AckPayload)
        if last.type == MsgType.BRIDGE_ACK and ack.status == Status.BUSY and i + 1 < attempts:
            time.sleep(delay)
            delay = min(1.0, delay * 2)
            msg.seq = 0
            continue
        if last.type == MsgType.BRIDGE_ACK and ack.status != Status.OK:
            raise OtaError(f"bridge dropped {msg.type_name}: {status_name(ack.status)}")
        return ack
    raise AssertionError("unreachable")


def ota_via_link(
    transport: "Transport",
    image: bytes,
    progress: Callable[[int, int], None] | None = None,
    sha256: bytes | None = None,
    window: int = WINDOW,
    chunk: int | None = None,
) -> int:
    """Send ``image``; returns the number of resumes needed. Raises :class:`OtaError`.

    Recovery: robot ``OTA_STATUS{ST_BAD_ARG}`` (offset mismatch) or a missing reply
    -> resume from the robot's ``received``; bridge ``BRIDGE_ACK{BUSY}`` -> back off,
    shrink the window and resume; bridge ``BRIDGE_ACK{BAD_LENGTH, value=max}`` ->
    shrink the chunk size and resume.
    """
    size = len(image)
    digest = sha256 or hashlib.sha256(image).digest()
    chunk = chunk or chunk_size_for(transport)
    try:
        ack = _request_retry_busy(
            transport, make(MsgType.OTA_BEGIN, OtaBeginPayload(size=size, sha256=digest)), BEGIN_TIMEOUT
        )
        if ack.status != Status.OK:
            raise OtaError(f"robot refused OTA_BEGIN: {status_name(ack.status)}")
    except (LinkError, RobotError) as exc:
        raise OtaError(f"OTA_BEGIN failed: {exc}") from exc

    replies_q: queue.Queue[Message] = queue.Queue()
    inflight: dict[int, tuple[int, int, "PendingReply"]] = {}  # seq -> (offset, len, pending)
    next_off = 0
    acked = 0
    resumes = 0
    busy = 0
    busy_delay = 0.02
    cur_window = window
    ok_streak = 0
    end_sent = False

    def cancel_inflight() -> None:
        for _, _, p in inflight.values():
            transport.release(p)
        inflight.clear()

    def resume(at: int) -> None:
        nonlocal next_off, acked
        cancel_inflight()
        acked = next_off = min(at, size)

    try:
        while acked < size:
            while len(inflight) < cur_window and next_off < size:
                data = image[next_off : next_off + chunk]
                msg = make(MsgType.OTA_DATA, OtaDataPayload(offset=next_off), data)
                p = transport.request_async(msg, {MsgType.OTA_STATUS}, callback=replies_q.put)
                inflight[msg.seq] = (next_off, len(data), p)
                next_off += len(data)
            try:
                reply = replies_q.get(timeout=CHUNK_TIMEOUT)
            except queue.Empty:
                resumes += 1
                if resumes > MAX_RETRIES:
                    raise OtaError(f"OTA stalled at {acked}/{size} bytes") from None
                resume(acked)
                continue
            entry = inflight.pop(reply.seq, None)
            if entry is None:
                continue  # stale reply from a cancelled window
            transport.release(entry[2])
            if reply.type in (MsgType.ACK, MsgType.BRIDGE_ACK):
                ack = reply.body(AckPayload)
                if reply.type == MsgType.BRIDGE_ACK and ack.status == Status.BUSY:
                    busy += 1
                    if busy > MAX_BUSY:
                        raise OtaError(f"bridge stayed busy (BLE back-pressure) at {acked}/{size} bytes")
                    cur_window, ok_streak = max(1, cur_window // 2), 0
                    resume(acked)
                    time.sleep(busy_delay)
                    busy_delay = min(0.5, busy_delay * 2)
                    continue
                if reply.type == MsgType.BRIDGE_ACK and ack.status == Status.BAD_LENGTH:
                    new_chunk = ack.value - HEADER_SIZE - OtaDataPayload.wire_size()
                    if not 16 <= new_chunk < chunk:
                        raise OtaError(f"bridge rejected OTA_DATA length (max {ack.value})")
                    chunk = new_chunk
                    resume(acked)
                    continue
                raise OtaError(f"OTA_DATA rejected: {status_name(ack.status)}")
            status = reply.body(OtaStatusPayload)
            if status.status == Status.OK:
                acked = max(acked, status.received)
                busy_delay = 0.02
                ok_streak += 1
                if cur_window < window and ok_streak >= 16:
                    cur_window, ok_streak = cur_window + 1, 0
            elif status.status == Status.BAD_ARG:
                resumes += 1
                if resumes > MAX_RETRIES:
                    raise OtaError(f"too many OTA resumes (robot at {status.received} bytes)")
                resume(status.received)
            else:
                raise OtaError(f"OTA_DATA failed at {status.received}: {status_name(status.status)}")
            if progress:
                progress(acked, size)
        cancel_inflight()
        end_sent = True
        ack = _request_retry_busy(transport, make(MsgType.OTA_END), END_TIMEOUT)
        if ack.status != Status.OK:
            raise OtaError(f"OTA_END failed: {status_name(ack.status)} (image rejected; robot keeps old firmware)")
        return resumes
    except BaseException as exc:
        cancel_inflight()
        if not end_sent:
            try:
                transport.request(make(MsgType.OTA_ABORT), {MsgType.ACK}, timeout=1.0)
            except (LinkError, LinkTimeout):
                pass
        if isinstance(exc, (LinkError, RobotError)):
            raise OtaError(f"OTA failed: {exc}") from exc
        raise


def wait_for_reboot(reconnect: Callable[[], object], timeout: float = 30.0, interval: float = 1.0) -> object:
    """Call ``reconnect`` until it succeeds or ``timeout`` passes (used after OTA)."""
    deadline = time.monotonic() + timeout
    last: Exception | None = None
    while time.monotonic() < deadline:
        try:
            return reconnect()
        except Exception as exc:  # noqa: BLE001 - any failure means "not back yet"
            last = exc
            time.sleep(interval)
    raise OtaError(f"robot did not come back within {timeout:.0f} s: {last}")

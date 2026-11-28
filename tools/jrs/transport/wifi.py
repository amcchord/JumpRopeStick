"""Direct WiFi link to the robot over HTTP (``docs/protocol.md`` section 2.3).

* Synchronous commands: ``POST /api/link`` with ``[u16 len][message]`` framing
  both ways (lengths little-endian). Replies are dispatched through the same
  router as the BLE transport, so :class:`jrs.Robot` works unchanged.
* Live telemetry: a poller thread reads ``GET /api/telemetry?since=&max=`` and
  ``GET /api/events?since=`` and turns the results into synthetic TELEM/EVENT
  messages for subscribers. LOG lines are not available over WiFi.
* Download: ``GET /api/telemetry``. Schema: ``GET /api/telemetry/schema``.
* OTA: ``POST /api/ota`` with ``X-OTA-SHA256``.
"""

from __future__ import annotations

import hashlib
import http.client
import json
import socket
import struct
import threading
import time
import urllib.parse
from typing import Any, Iterable

from ..errors import LinkError, LinkTimeout, OtaError, ProtocolError
from ..protocol import (
    TELEMETRY_BLOB_MAGIC,
    EventPayload,
    InfoPayload,
    Message,
    MsgType,
    TelemetryBlobHeader,
    build_telem,
    make,
)
from .base import DumpResult, PendingReply, ProgressFn, Transport

_LEN = struct.Struct("<H")
_RETRY_ERRORS = (http.client.RemoteDisconnected, ConnectionResetError, BrokenPipeError, http.client.CannotSendRequest)


def parse_host(host: str, default_port: int = 80) -> tuple[str, int]:
    """Accept ``192.168.1.42``, ``robot.local:8080``, ``http://ip[:port][/]``."""
    text = host.strip()
    if not text:
        raise LinkError("empty WiFi host")
    if "://" not in text:
        text = "http://" + text
    parts = urllib.parse.urlsplit(text)
    if parts.scheme not in ("http", ""):
        raise LinkError(f"unsupported scheme in host {host!r} (only http)")
    if not parts.hostname:
        raise LinkError(f"cannot parse host {host!r}")
    return parts.hostname, parts.port or default_port


def pack_link(messages: Iterable[bytes]) -> bytes:
    """``[u16 len][message]...`` body for ``POST /api/link``."""
    return b"".join(_LEN.pack(len(m)) + m for m in messages)


def unpack_link(body: bytes) -> list[bytes]:
    out = []
    i = 0
    while i + 2 <= len(body):
        (n,) = _LEN.unpack_from(body, i)
        i += 2
        if i + n > len(body):
            raise ProtocolError("truncated /api/link response")
        out.append(body[i : i + n])
        i += n
    if i != len(body):
        raise ProtocolError("trailing bytes in /api/link response")
    return out


def parse_blob(body: bytes) -> tuple[TelemetryBlobHeader, list[bytes]]:
    """Split a ``GET /api/telemetry`` response into its header and raw samples."""
    hdr = TelemetryBlobHeader.unpack(body)
    if hdr.magic != TELEMETRY_BLOB_MAGIC:
        raise ProtocolError(f"bad telemetry blob magic 0x{hdr.magic:08X}")
    off = TelemetryBlobHeader.wire_size()
    size = hdr.sample_size
    if size <= 0:
        raise ProtocolError("telemetry blob sample_size is 0")
    count = min(hdr.count, (len(body) - off) // size)
    return hdr, [body[off + i * size : off + (i + 1) * size] for i in range(count)]


def _sample_seq(raw: bytes) -> int:
    # seq is the first u32 of every sample in schema v1 (and is required to stay first).
    return struct.unpack_from("<I", raw, 0)[0]


class _Http:
    """One keep-alive HTTP connection with a single retry on stale-socket errors."""

    def __init__(self, host: str, port: int, timeout: float) -> None:
        self.host, self.port, self.timeout = host, port, timeout
        self._conn: http.client.HTTPConnection | None = None
        self.lock = threading.Lock()

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
            self._conn = None

    def call(
        self, method: str, path: str, body: bytes | None = None, headers: dict[str, str] | None = None,
        timeout: float | None = None,
    ) -> tuple[int, bytes]:
        with self.lock:
            for attempt in (0, 1):
                if self._conn is None:
                    self._conn = http.client.HTTPConnection(self.host, self.port, timeout=timeout or self.timeout)
                elif timeout is not None:
                    self._conn.timeout = timeout
                try:
                    self._conn.request(method, path, body=body, headers=headers or {})
                    resp = self._conn.getresponse()
                    data = resp.read()
                    if resp.getheader("Connection", "").lower() == "close":
                        self.close()
                    return resp.status, data
                except _RETRY_ERRORS as exc:
                    self.close()
                    if attempt:
                        raise LinkError(f"HTTP {method} {path} failed: {exc}") from exc
                except socket.timeout as exc:
                    self.close()
                    raise LinkTimeout(f"HTTP {method} {path} timed out") from exc
                except OSError as exc:
                    self.close()
                    raise LinkError(f"HTTP {method} {path} to {self.host}:{self.port} failed: {exc}") from exc
        raise AssertionError("unreachable")


class WifiTransport(Transport):
    """HTTP link to ``http://<host>[:port]``."""

    kind = "wifi"

    def __init__(self, host: str, timeout: float = 3.0, poll_interval: float = 0.05) -> None:
        super().__init__(timeout)
        self.host, self.port = parse_host(host)
        self.poll_interval = poll_interval
        self._ctl = _Http(self.host, self.port, timeout)
        self._poller: threading.Thread | None = None
        self._poll_stop = threading.Event()
        self.blob_schema_hash: int | None = None
        self.poll_errors = 0

    @property
    def base_url(self) -> str:
        return f"http://{self.host}:{self.port}"

    def close(self) -> None:
        self._stop_poller()
        self._ctl.close()
        super().close()

    # ---- /api/link -------------------------------------------------------------
    def _write(self, data: bytes) -> None:
        status, body = self._ctl.call(
            "POST", "/api/link", pack_link([data]), {"Content-Type": "application/octet-stream"}
        )
        if status != 200:
            raise LinkError(f"POST /api/link -> HTTP {status}: {body[:200]!r}")
        for raw in unpack_link(body):
            self.router.dispatch(Message.decode(raw))

    def request(self, msg: Message, accept: Iterable[int], done: Any = None, timeout: float | None = None) -> list[Message]:
        p: PendingReply = self.request_async(msg, accept, done)
        try:
            if not p.done:
                raise LinkTimeout(f"no {msg.type_name} reply in the /api/link response")
            return p.wait(0)
        finally:
            self.release(p)

    # ---- JSON helpers ------------------------------------------------------------
    def http_json(self, method: str, path: str, body: object | None = None) -> object:
        data = json.dumps(body).encode() if body is not None else None
        headers = {"Content-Type": "application/json"} if data is not None else {}
        status, resp = self._ctl.call(method, path, data, headers)
        if status != 200:
            raise LinkError(f"{method} {path} -> HTTP {status}: {resp[:200]!r}")
        try:
            return json.loads(resp)
        except ValueError as exc:
            raise ProtocolError(f"{path} returned invalid JSON") from exc

    def fetch_schema_json(self) -> bytes:
        status, body = self._ctl.call("GET", "/api/telemetry/schema")
        if status != 200:
            raise LinkError(f"GET /api/telemetry/schema -> HTTP {status}")
        return body

    def fetch_blob(self, since: int, max_count: int, http: _Http | None = None) -> tuple[TelemetryBlobHeader, list[bytes]]:
        status, body = (http or self._ctl).call("GET", f"/api/telemetry?since={since}&max={max_count}")
        if status != 200:
            raise LinkError(f"GET /api/telemetry -> HTTP {status}")
        hdr, samples = parse_blob(body)
        self.blob_schema_hash = hdr.schema_hash
        return hdr, samples

    # ---- download ---------------------------------------------------------------
    def dump(
        self, from_seq: int = 0, max_count: int = 0, progress: ProgressFn | None = None, idle_timeout: float = 5.0
    ) -> DumpResult:
        result = DumpResult()
        since = from_seq - 1 if from_seq > 0 else 0
        newest: int | None = None
        while True:
            want = 500 if not max_count else min(500, max_count - len(result.samples))
            if want <= 0:
                break
            hdr, samples = self.fetch_blob(since, want)
            result.schema_hash = hdr.schema_hash
            result.sample_size = hdr.sample_size
            if newest is None:
                newest = hdr.newest_seq
            if not samples:
                break
            result.samples.extend(samples)
            since = _sample_seq(samples[-1])
            if progress:
                progress(len(result.samples), max_count)
            if since >= newest:
                break
        if result.samples:
            result.first_seq = _sample_seq(result.samples[0])
            result.last_seq = _sample_seq(result.samples[-1])
        return result

    # ---- live stream (polling) ---------------------------------------------------
    def start_stream(self, divider: int = 1, logs: bool = False) -> None:
        self._stop_poller()
        replies = self.request(make(MsgType.GET_INFO), {MsgType.INFO})
        info = replies[-1].body(InfoPayload)
        self._poll_stop.clear()
        self._poller = threading.Thread(
            target=self._poll_loop, args=(info.ring_newest_seq, max(1, divider)), name="jrs-wifi-poll", daemon=True
        )
        self._poller.start()

    def stop_stream(self) -> None:
        self._stop_poller()

    def _stop_poller(self) -> None:
        self._poll_stop.set()
        if self._poller is not None and self._poller is not threading.current_thread():
            self._poller.join(timeout=2.0)
        self._poller = None

    def _poll_loop(self, since: int, divider: int) -> None:
        http = _Http(self.host, self.port, self.timeout)
        event_since: int | None = None
        last_events = 0.0
        try:
            while not self._poll_stop.is_set():
                try:
                    hdr, samples = self.fetch_blob(since, 200, http)
                    if samples:
                        since = _sample_seq(samples[-1])
                        keep = [s for s in samples if _sample_seq(s) % divider == 0]
                        for i in range(0, len(keep), 255):
                            self.router.dispatch(build_telem(keep[i : i + 255], hdr.sample_size))
                    now = time.monotonic()
                    if now - last_events >= 0.25:
                        last_events = now
                        event_since = self._poll_events(http, event_since)
                except (LinkError, ProtocolError):
                    self.poll_errors += 1
                    self._poll_stop.wait(0.5)
                    continue
                self._poll_stop.wait(self.poll_interval)
        finally:
            http.close()

    def _poll_events(self, http: _Http, since: int | None) -> int:
        status, body = http.call("GET", f"/api/events?since={since or 0}")
        if status != 200:
            raise LinkError(f"GET /api/events -> HTTP {status}")
        events = json.loads(body)
        top = since or 0
        for ev in events:
            idx = int(ev.get("index", 0))
            top = max(top, idx)
            if since is None:
                continue  # first poll only establishes the baseline
            self.router.dispatch(event_message_from_json(ev))
        return top

    # ---- OTA ----------------------------------------------------------------------
    def ota(self, image: bytes, progress: ProgressFn | None = None, sha256: bytes | None = None) -> None:
        digest = (sha256 or hashlib.sha256(image).digest()).hex()
        conn = http.client.HTTPConnection(self.host, self.port, timeout=max(30.0, self.timeout))
        total = len(image)
        try:
            conn.putrequest("POST", "/api/ota")
            conn.putheader("Content-Type", "application/octet-stream")
            conn.putheader("Content-Length", str(total))
            conn.putheader("X-OTA-SHA256", digest)
            conn.endheaders()
            sent = 0
            step = 16 * 1024
            while sent < total:
                chunk = image[sent : sent + step]
                conn.send(chunk)
                sent += len(chunk)
                if progress:
                    progress(sent, total)
            resp = conn.getresponse()
            body = resp.read()
        except OSError as exc:
            raise OtaError(f"OTA upload to {self.host}:{self.port} failed: {exc}") from exc
        finally:
            conn.close()
        try:
            result = json.loads(body) if body else {}
        except ValueError:
            result = {}
        if resp.status != 200 or not (isinstance(result, dict) and result.get("ok")):
            detail = result.get("error") if isinstance(result, dict) else None
            raise OtaError(f"robot rejected OTA (HTTP {resp.status}): {detail or body[:200]!r}")


def event_message_from_json(ev: dict[str, Any]) -> Message:
    """Turn one ``/api/events`` JSON object into an EVENT message.

    Expected keys: ``index``, ``t_ms``, ``code`` (or ``name``), ``a``, ``b``, ``text``.
    """
    code = ev.get("code")
    if code is None and "name" in ev:
        from ..schema import default_schema

        try:
            code = default_schema().event_code(str(ev["name"]))
        except Exception:
            code = 0
    payload = EventPayload(
        index=int(ev.get("index", 0)),
        t_ms=int(ev.get("t_ms", 0)),
        code=int(code or 0),
        a=float(ev.get("a", 0.0) or 0.0),
        b=float(ev.get("b", 0.0) or 0.0),
    )
    return make(MsgType.EVENT, payload, str(ev.get("text", "") or "")[:48])

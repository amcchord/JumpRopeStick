"""High-level robot client: ``jrs.Robot``.

    import jrs
    with jrs.Robot.connect(via="ble") as robot:          # or via="wifi", host="192.168.1.42"; via="sim"
        print(robot.info().fw_version, robot.ping() * 1000, "ms")
        robot.set_param("nd.kp", 1.2)
        with robot.recorder("telemetry/runs/trial.jsonl", notes="kp=1.2"):
            robot.mark("trial start")
            with robot.lease():
                robot.balance_start()
                time.sleep(10)
                robot.balance_stop()
                robot.wait_for_mode("idle", timeout=5)
"""

from __future__ import annotations

import hashlib
import math
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator, Mapping

from .errors import JrsError, LinkError, LinkTimeout, NotSupported, ProtocolError, RobotError, SchemaError
from .lease import LeaseKeeper
from .protocol import (
    MIN_LINK_MTU,
    AckPayload,
    Action,
    ActionPayload,
    ArmTargetPayload,
    BridgeLinkState,
    BridgeScanResultPayload,
    BridgeStatusPayload,
    DrivePayload,
    EventPayload,
    EventsGetPayload,
    GamepadPayload,
    InfoPayload,
    MarkPayload,
    Message,
    MsgType,
    ParamFlag,
    ParamGetPayload,
    ParamSetPayload,
    ParamStoreOp,
    ParamStorePayload,
    ParamValuePayload,
    PingPayload,
    PongPayload,
    RebootPayload,
    Status,
    StatusPayload,
    make,
    parse_action,
    split_telem,
    status_name,
)
from .schema import Schema, SchemaCache, default_schema
from .telemetry.jsonl import RunWriter
from .telemetry.records import event_record, make_header, message_records
from .transport.base import Transport, check_ack

STREAM_TYPES = {MsgType.TELEM, MsgType.EVENT, MsgType.LOG, MsgType.STATUS, MsgType.BRIDGE_LOG}


@dataclass
class Param:
    """One runtime parameter as reported by ``PARAM_VALUE``."""

    id: int
    name: str
    value: float
    min: float
    max: float
    default: float
    flags: int
    unit: str
    count: int = 0

    @classmethod
    def from_payload(cls, p: ParamValuePayload) -> "Param":
        return cls(p.id, p.name, _f32(p.value), _f32(p.min), _f32(p.max), _f32(p.default), p.flags, p.unit, p.count)

    @property
    def readonly(self) -> bool:
        return bool(self.flags & ParamFlag.READONLY)

    @property
    def persist(self) -> bool:
        return bool(self.flags & ParamFlag.PERSIST)

    @property
    def integer(self) -> bool:
        return bool(self.flags & ParamFlag.INTEGER)

    def to_dict(self) -> dict[str, Any]:
        flags = [n for n, b in (("persist", self.persist), ("readonly", self.readonly), ("integer", self.integer)) if b]
        return {"id": self.id, "name": self.name, "value": self.value, "min": self.min, "max": self.max,
                "default": self.default, "unit": self.unit, "flags": flags}


def _f32(v: float) -> float:
    """Float32 values decoded to Python floats, trimmed to 7 significant digits."""
    return float(f"{v:.7g}") if math.isfinite(v) else v


class Robot:
    """A connected robot. All methods are thread-safe enough for one controller thread
    plus the lease keeper / recorder background threads."""

    def __init__(
        self,
        transport: Transport,
        *,
        schema: Schema | None = None,
        schema_cache: SchemaCache | str | os.PathLike[str] | None = "default",
        open: bool = True,  # noqa: A002 - mirrors file-like API
    ) -> None:
        self.transport = transport
        self.schema = schema or default_schema()
        if isinstance(schema_cache, SchemaCache):
            self.schema_cache = schema_cache
        else:
            directory = SchemaCache.default_dir() if schema_cache == "default" else schema_cache
            self.schema_cache = SchemaCache(directory, self.schema)
        self._params: dict[str, Param] = {}
        self._info: InfoPayload | None = None
        if open:
            transport.open()

    # ---- construction --------------------------------------------------------------
    @classmethod
    def connect(
        cls,
        via: str = "ble",
        *,
        port: str | None = None,
        host: str | None = None,
        timeout: float = 2.0,
        **kwargs: Any,
    ) -> "Robot":
        """Open a link: ``via="ble"`` (Core2 bridge on ``port``; auto-detected), ``"wifi"`` (``host``),
        or ``"sim"`` (in-process simulator; extra kwargs go to :class:`jrs.sim.SimRobot`)."""
        via = via.lower()
        transport: Transport
        if via in ("ble", "serial", "bridge"):
            from .transport.serial_bridge import SerialBridgeTransport

            transport = SerialBridgeTransport(port or os.environ.get("JRS_PORT") or None, timeout=timeout,
                                              **{k: v for k, v in kwargs.items() if k in ("baud", "serial_factory")})
        elif via == "wifi":
            from .transport.wifi import WifiTransport

            host = host or os.environ.get("JRS_HOST")
            if not host:
                raise LinkError("--via wifi needs --host (or JRS_HOST)")
            transport = WifiTransport(host, timeout=max(timeout, 3.0))
        elif via == "sim":
            from .sim import SimTransport

            transport = SimTransport(timeout=timeout, **kwargs)
        else:
            raise ValueError(f"unknown transport {via!r} (ble, wifi, sim)")
        return cls(transport)

    @property
    def via(self) -> str:
        return self.transport.kind

    def close(self) -> None:
        self.transport.close()

    def __enter__(self) -> "Robot":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # ---- helpers -------------------------------------------------------------------
    #: Retries (with backoff) when the bridge answers BRIDGE_ACK{BUSY} (BLE back-pressure; message dropped).
    BUSY_RETRIES = 4

    def _request(self, msg: Message, accept: Iterable[int], done: Callable[[Message], bool] | None = None,
                 timeout: float | None = None) -> list[Message]:
        delay = 0.05
        for attempt in range(self.BUSY_RETRIES + 1):
            try:
                return check_ack(self.transport.request(msg, accept, done, timeout), msg.type)
            except RobotError as exc:
                if not (exc.from_bridge and exc.status == Status.BUSY) or attempt == self.BUSY_RETRIES:
                    raise
            time.sleep(delay)
            delay = min(delay * 2, 1.0)
            msg.seq = 0  # fresh seq for the retry
        raise AssertionError("unreachable")

    def _send(self, msg: Message) -> None:
        self.transport.send(msg)

    # ---- basics --------------------------------------------------------------------
    def info(self) -> InfoPayload:
        """``GET_INFO`` -> :class:`InfoPayload` (fw_version, schema_hash, ring state, MTU, ...)."""
        self._info = self._request(make(MsgType.GET_INFO), {MsgType.INFO})[-1].body(InfoPayload)
        return self._info

    def ping(self) -> float:
        """Round-trip time in seconds."""
        host_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
        t0 = time.perf_counter()
        pong = self._request(make(MsgType.PING, PingPayload(host_ms=host_ms)), {MsgType.PONG})[-1].body(PongPayload)
        rtt = time.perf_counter() - t0
        if pong.host_ms != host_ms:
            raise ProtocolError("PONG does not echo host_ms")
        return rtt

    def reboot(self) -> None:
        self._request(make(MsgType.REBOOT, RebootPayload()), {MsgType.ACK})

    # ---- params ---------------------------------------------------------------------
    def params(self) -> list[Param]:
        """All params (``PARAM_LIST``); also refreshes the name -> id cache."""
        seen = [0]

        def done(m: Message) -> bool:
            # HF_LAST ends the list; the total ``count`` is a fallback if the flag is lost.
            seen[0] += 1
            return m.is_last or 0 < m.body(ParamValuePayload).count <= seen[0]

        replies = self._request(make(MsgType.PARAM_LIST, ParamGetPayload(id=0)), {MsgType.PARAM_VALUE}, done,
                                timeout=max(self.transport.timeout, 5.0))
        params = [Param.from_payload(m.body(ParamValuePayload)) for m in replies if m.type == MsgType.PARAM_VALUE]
        self._params = {p.name: p for p in params}
        return params

    def param_values(self, prefix: str = "") -> dict[str, float]:
        """``{name: value}`` snapshot of every param starting with ``prefix``."""
        return {p.name: p.value for p in self.params() if p.name.startswith(prefix)}

    def _param_id(self, name_or_id: str | int) -> int:
        if isinstance(name_or_id, int):
            return name_or_id
        if name_or_id.isdigit():
            return int(name_or_id)
        if name_or_id not in self._params:
            self.params()
        try:
            return self._params[name_or_id].id
        except KeyError:
            raise RobotError(Status.UNKNOWN_PARAM, MsgType.PARAM_GET, message=f"unknown param {name_or_id!r}") from None

    def param(self, name_or_id: str | int) -> Param:
        pid = self._param_id(name_or_id)
        r = self._request(make(MsgType.PARAM_GET, ParamGetPayload(id=pid)), {MsgType.PARAM_VALUE})
        p = Param.from_payload(r[-1].body(ParamValuePayload))
        self._params[p.name] = p
        return p

    def set_param(self, name_or_id: str | int, value: float) -> Param:
        """Set (clamped by the robot) and return the applied value. Not persisted until :meth:`store_params`."""
        pid = self._param_id(name_or_id)
        r = self._request(make(MsgType.PARAM_SET, ParamSetPayload(id=pid, value=float(value))), {MsgType.PARAM_VALUE})
        p = Param.from_payload(r[-1].body(ParamValuePayload))
        self._params[p.name] = p
        return p

    def set_params(self, values: Mapping[str, float]) -> dict[str, Param]:
        return {name: self.set_param(name, v) for name, v in values.items()}

    def store_params(self, op: str | int = "save") -> None:
        """``"save"`` (to NVS), ``"load"`` (from NVS) or ``"defaults"`` (compiled defaults, not saved)."""
        code = ParamStoreOp[op.upper()] if isinstance(op, str) else ParamStoreOp(op)
        self._request(make(MsgType.PARAM_STORE, ParamStorePayload(op=code)), {MsgType.ACK})

    # ---- actions and motion ------------------------------------------------------------
    def action(self, action: str | int, arg0: float = 0.0, arg1: float = 0.0, timeout: float | None = None) -> int:
        """Run an ACTION (name like ``"balance_start"`` or id). Raises :class:`RobotError` if rejected."""
        act = parse_action(action)
        r = self._request(make(MsgType.ACTION, ActionPayload(action=act, arg0=arg0, arg1=arg1)), {MsgType.ACK},
                          timeout=timeout)
        return r[-1].body(AckPayload).value

    def estop(self) -> None:
        self.action(Action.ESTOP)

    def clear_estop(self) -> None:
        self.action(Action.CLEAR_ESTOP)

    def release(self) -> None:
        """Drop the control lease now (running state machines abort, arms go slack)."""
        self.action(Action.RELEASE)

    def balance_start(self) -> None:
        self.action(Action.BALANCE_START)

    def balance_stop(self) -> None:
        self.action(Action.BALANCE_STOP)

    def self_right(self) -> None:
        self.action(Action.SELF_RIGHT)

    def arms_home(self) -> None:
        self.action(Action.ARMS_HOME)

    def heartbeat(self) -> None:
        self._send(make(MsgType.HEARTBEAT))

    def gamepad(self, lx: int = 0, ly: int = 0, rx: int = 0, ry: int = 0, l2: int = 0, r2: int = 0,
                buttons: int = 0, misc: int = 0, dpad: int = 0) -> None:
        """Virtual gamepad state (Bluepad32 ranges). Takes the lease; send repeatedly while holding buttons."""
        self._send(make(MsgType.GAMEPAD, GamepadPayload(lx, ly, rx, ry, l2, r2, buttons, misc, dpad)))

    def arm_target(self, left: float, right: float) -> None:
        """Direct arm position command in target space (rad). Takes the lease."""
        self._send(make(MsgType.ARM_TARGET, ArmTargetPayload(left=left, right=right)))

    def drive(self, left: float, right: float) -> None:
        """Direct wheel command -1..1. Takes the lease."""
        self._send(make(MsgType.DRIVE, DrivePayload(left=left, right=right)))

    def lease(self, hz: float = 10.0, release: bool = True) -> LeaseKeeper:
        """Context manager that keeps the control lease with background heartbeats."""
        return LeaseKeeper(self, hz=hz, release=release)

    def mark(self, text: str, code: int = 0) -> int:
        """Add a host annotation (EV_MARK) to the robot's event log. Returns the robot's ACK value."""
        tail = text.encode("utf-8")[:48]
        r = self._request(make(MsgType.MARK, MarkPayload(code=code), tail), {MsgType.ACK})
        return r[-1].body(AckPayload).value

    def events(self, since: int = 0) -> list[dict[str, Any]]:
        """Retained events with ``index > since`` as JSONL event records."""
        r = self._request(make(MsgType.EVENTS_GET, EventsGetPayload(since_index=since)), {MsgType.EVENT},
                          done=lambda m: False, timeout=max(self.transport.timeout, 5.0))
        return [event_record(self.schema, m.body(EventPayload), m.tail_text(EventPayload))
                for m in r if m.type == MsgType.EVENT]

    def wait_for_mode(self, modes: str | Iterable[str], timeout: float = 10.0) -> str:
        """Block until the robot's mode is one of ``modes`` (needs live TELEM, or BLE STATUS at 1 Hz)."""
        wanted = {modes} if isinstance(modes, str) else set(modes)
        deadline = time.monotonic() + timeout
        with self.transport.subscribe({MsgType.TELEM, MsgType.STATUS}) as sub:
            last_poll = 0.0
            while time.monotonic() < deadline:
                if self.via == "wifi" and time.monotonic() - last_poll > 0.2:
                    last_poll = time.monotonic()
                    mode = self._wifi_mode()
                    if mode in wanted:
                        return mode
                m = sub.get(0.1)
                if m is None:
                    continue
                mode = self._mode_of(m)
                if mode in wanted:
                    return mode
        raise LinkTimeout(f"robot did not reach mode {sorted(wanted)} within {timeout:.1f} s")

    def _mode_of(self, m: Message) -> str | None:
        if m.type == MsgType.STATUS:
            return str(self.schema.mode_name(m.body(StatusPayload).mode))
        _, samples = split_telem(m)
        if not samples or len(samples[-1]) != self.schema.sample_size:
            return None
        return str(self.schema.mode_name(self.schema.decode_raw(samples[-1])["mode"]))

    def _wifi_mode(self) -> str | None:
        info = self.info()
        fetch = getattr(self.transport, "fetch_blob", None)
        if fetch is None:
            return None
        _, samples = fetch(max(0, info.ring_newest_seq - 1), 1)
        if not samples:
            return None
        return str(self.schema.mode_name(self.schema.decode_raw(samples[-1])["mode"]))

    # ---- schema ------------------------------------------------------------------------
    def ensure_schema(self) -> Schema:
        """Make :attr:`schema` match the robot (fetch it when the hash differs)."""
        info = self.info()
        if info.schema_hash != self.schema.hash:
            schema = self.schema_cache.get(info.schema_hash)
            if schema is None:
                schema = Schema.from_json(self.transport.fetch_schema_json())
                if schema.hash != info.schema_hash:
                    raise SchemaError(
                        f"robot schema hash {info.schema_hash_hex} but fetched schema hashes to {schema.hash_hex}"
                    )
                self.schema_cache.put(schema)
            self.schema = schema
        if info.sample_size and info.sample_size != self.schema.sample_size:
            raise SchemaError(f"robot sample_size {info.sample_size} != schema {self.schema.sample_size}")
        return self.schema

    def robot_meta(self) -> dict[str, Any]:
        info = self._info or self.info()
        return {
            "fw_version": info.fw_version,
            "name": info.name,
            "build_date": info.build_date,
            "protocol_version": info.protocol_version,
            "uptime_ms": info.uptime_ms,
            "link_mtu": info.link_mtu,
        }

    def header(self, notes: str | None = None, divider: int = 1, params: bool = True,
               extra: Mapping[str, Any] | None = None) -> dict[str, Any]:
        """JSONL header for a capture from this robot (with a params snapshot)."""
        snapshot = None
        more: dict[str, Any] = {"divider": divider}
        if params:
            try:
                plist = self.params()
                snapshot = {p.name: p.value for p in plist}
                more["params_changed"] = {p.name: p.value for p in plist if not math.isclose(p.value, p.default, rel_tol=1e-6, abs_tol=1e-9)}
            except JrsError:
                snapshot = None
        more.update(extra or {})
        rate = self.schema.sample_rate_hz / max(1, divider)
        return make_header(self.schema, self.via, robot=self.robot_meta(),
                           sample_rate_hz=int(rate) if rate.is_integer() else round(rate, 3), notes=notes,
                           params=snapshot, extra=more)

    # ---- telemetry -------------------------------------------------------------------------
    def stream(
        self,
        seconds: float | None = None,
        *,
        until: Callable[[dict[str, Any]], bool] | None = None,
        divider: int = 1,
        logs: bool = False,
        record: str | os.PathLike[str] | RunWriter | None = None,
        notes: str | None = None,
        include_status: bool = False,
        stop: threading.Event | None = None,
    ) -> Iterator[dict[str, Any]]:
        """Live telemetry as JSONL-style records (``sample``, ``event``, ``log``; ``status`` if asked).

        Runs for ``seconds`` (forever if None), until ``until(record)`` is true or
        ``stop`` is set. ``record`` writes a JSONL run (header ... footer).
        Use ``contextlib.closing(robot.stream(...))`` if you may break out early.
        """
        schema = self.ensure_schema()
        writer: RunWriter | None = None
        sub = self.transport.subscribe(STREAM_TYPES)
        robot_dropped: list[int] = []
        try:
            if isinstance(record, RunWriter):
                writer = record
            elif record is not None:
                writer = RunWriter(record, self.header(notes=notes, divider=divider))
            self.transport.start_stream(divider, logs)
            end = time.monotonic() + seconds if seconds is not None else math.inf
            while True:
                if stop is not None and stop.is_set():
                    return
                left = end - time.monotonic()
                if left <= 0:
                    return
                msg = sub.get(min(0.1, left))
                if msg is None:
                    continue
                for rec in message_records(schema, msg):
                    kind = rec["type"]
                    if kind == "status":
                        robot_dropped.append(int(rec.get("telem_dropped", 0)))
                        if not include_status:
                            continue
                    elif writer is not None and kind in ("sample", "event", "log"):
                        writer.write(rec)
                    yield rec
                    if until is not None and until(rec):
                        return
        finally:
            sub.close()
            try:
                self.transport.stop_stream()
            except JrsError:
                pass
            if writer is not None and not isinstance(record, RunWriter):
                extra = {}
                if len(robot_dropped) >= 2:
                    extra["robot_dropped"] = robot_dropped[-1] - robot_dropped[0]
                writer.close(**extra)

    def recorder(self, path: str | os.PathLike[str], *, divider: int = 1, logs: bool = True,
                 notes: str | None = None, keep: bool = False) -> "Recorder":
        """Background recording to a JSONL file: ``with robot.recorder(path): ...``."""
        return Recorder(self, path, divider=divider, logs=logs, notes=notes, keep=keep)

    def download(
        self,
        path: str | os.PathLike[str] | None = None,
        *,
        from_seq: int = 0,
        max_count: int = 0,
        progress: Callable[[int, int], None] | None = None,
        notes: str | None = None,
        include_events: bool = True,
    ) -> list[dict[str, Any]]:
        """Download the robot's telemetry ring (BLE: DUMP, WiFi: /api/telemetry); optionally write JSONL."""
        schema = self.ensure_schema()
        res = self.transport.dump(from_seq, max_count, progress)
        if res.schema_hash is not None and res.schema_hash != schema.hash:
            raise SchemaError(f"downloaded samples use schema {res.schema_hash:08X}, robot reports {schema.hash_hex}")
        if res.samples and res.sample_size != schema.sample_size:
            raise SchemaError(f"downloaded sample_size {res.sample_size} != schema {schema.sample_size}")
        samples = [schema.decode(s) for s in res.samples]
        events: list[dict[str, Any]] = []
        if include_events and samples:
            t0, t1 = samples[0]["t_ms"], samples[-1]["t_ms"]
            try:
                events = [e for e in self.events() if t0 <= e["t_ms"] <= t1]
            except JrsError:
                events = []
        if path is not None:
            with RunWriter(path, self.header(notes=notes, extra={"download": True})) as w:
                merged = sorted([*samples, *events], key=lambda r: (r["t_ms"], r["type"] != "sample"))
                w.write_many(merged)
        return samples

    # ---- OTA ------------------------------------------------------------------------------
    def ota(
        self,
        firmware: bytes | str | os.PathLike[str],
        progress: Callable[[int, int], None] | None = None,
        *,
        wait: float = 0.0,
        sha256: bytes | None = None,
    ) -> dict[str, Any]:
        """Flash firmware (BLE: windowed OTA_DATA, WiFi: POST /api/ota). Returns ``{"size","sha256",...}``."""
        image = bytes(firmware) if isinstance(firmware, (bytes, bytearray)) else Path(firmware).read_bytes()
        if not image:
            raise ValueError("firmware image is empty")
        digest = hashlib.sha256(image).hexdigest()
        before = None
        if self.via != "wifi":
            before = self.info()
            mtu = before.link_mtu or self.transport.mtu
            if not mtu and self.via == "ble":
                mtu = MIN_LINK_MTU
            self.transport.mtu = mtu
        self.transport.ota(image, progress, sha256)
        result: dict[str, Any] = {"size": len(image), "sha256": digest, "via": self.via}
        if wait > 0:
            from .ota import wait_for_reboot

            time.sleep(1.0)
            info = wait_for_reboot(self.info, timeout=wait)
            result["fw_version"] = info.fw_version  # type: ignore[attr-defined]
        return result

    # ---- bridge -----------------------------------------------------------------------------
    def _need_bridge(self) -> None:
        if not self.transport.has_bridge:
            raise NotSupported(f"bridge commands need --via ble (current: {self.via})")

    def _bridge_cmd(self, msg_type: int, tail: str = "", timeout: float | None = None) -> int:
        self._need_bridge()

        def done(m: Message) -> bool:
            return m.type == MsgType.BRIDGE_ACK and m.body(AckPayload).for_type == msg_type

        msgs = self.transport.collect(make(msg_type, None, tail), {MsgType.BRIDGE_ACK}, done, timeout)
        ack = msgs[-1].body(AckPayload)
        if ack.status != Status.OK:
            raise RobotError(ack.status, msg_type, ack.value, f"bridge: {status_name(ack.status)}")
        return ack.value

    def bridge_status(self, timeout: float | None = None) -> BridgeStatusPayload:
        self._need_bridge()
        msgs = self.transport.collect(make(MsgType.BRIDGE_GET_STATUS), {MsgType.BRIDGE_STATUS}, lambda m: True, timeout)
        return msgs[-1].body(BridgeStatusPayload)

    def bridge_scan(self, timeout: float = 8.0) -> list[dict[str, Any]]:
        """Ask the bridge to scan (~3 s) for JRS robots. BUSY while a connect attempt runs."""
        self._need_bridge()

        def done(m: Message) -> bool:
            return m.type == MsgType.BRIDGE_ACK and m.body(AckPayload).for_type == MsgType.BRIDGE_SCAN

        msgs = self.transport.collect(make(MsgType.BRIDGE_SCAN), {MsgType.BRIDGE_SCAN_RESULT, MsgType.BRIDGE_ACK},
                                      done, timeout)
        ack = msgs[-1].body(AckPayload)
        if ack.status != Status.OK:
            raise RobotError(ack.status, MsgType.BRIDGE_SCAN, ack.value, f"bridge scan: {status_name(ack.status)}")
        out = []
        for m in msgs:
            if m.type == MsgType.BRIDGE_SCAN_RESULT:
                r = m.body(BridgeScanResultPayload)
                out.append({"name": m.tail_text(BridgeScanResultPayload),
                            "addr": ":".join(f"{b:02X}" for b in reversed(r.addr)), "rssi": r.rssi})
        return out

    def bridge_connect(self, name: str = "", timeout: float = 15.0, wait: bool = True) -> BridgeStatusPayload | None:
        """Point the bridge at a robot: exact name (case-insensitive) or BLE address; ``""`` = first JRS robot.

        The bridge acks as soon as the request is accepted and connects afterwards;
        with ``wait`` this polls BRIDGE_STATUS until the link is up and returns it.
        """
        self._bridge_cmd(MsgType.BRIDGE_CONNECT, name, min(timeout, 3.0))
        if not wait:
            return None
        deadline = time.monotonic() + timeout
        last: BridgeStatusPayload | None = None
        while time.monotonic() < deadline:
            try:
                last = self.bridge_status(timeout=min(1.5, max(0.1, deadline - time.monotonic())))
            except LinkTimeout:
                continue
            if last.state == BridgeLinkState.CONNECTED:
                return last
            time.sleep(0.2)
        state = last.state_name if last else "unknown"
        raise LinkTimeout(f"bridge did not connect to {name or 'a JRS robot'} within {timeout:.0f} s (state {state})")

    def bridge_disconnect(self) -> None:
        """Drop the BLE link; the bridge pauses auto-connect until the next :meth:`bridge_connect`."""
        self._bridge_cmd(MsgType.BRIDGE_DISCONNECT)


class Recorder:
    """Records live telemetry to a JSONL file on a background thread."""

    def __init__(self, robot: Robot, path: str | os.PathLike[str], *, divider: int = 1, logs: bool = True,
                 notes: str | None = None, keep: bool = False) -> None:
        self.robot = robot
        self.path = Path(path)
        self.divider = divider
        self.logs = logs
        self.notes = notes
        self.keep = keep
        self.records: list[dict[str, Any]] = []
        self.samples = 0
        self.last_sample: dict[str, Any] | None = None
        self.error: BaseException | None = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread: threading.Thread | None = None
        self._writer: RunWriter | None = None

    def start(self, timeout: float = 10.0) -> "Recorder":
        self._thread = threading.Thread(target=self._run, name="jrs-recorder", daemon=True)
        self._thread.start()
        self._ready.wait(timeout)
        if self.error is not None:
            raise self.error
        return self

    def _run(self) -> None:
        try:
            self._writer = RunWriter(self.path, self.robot.header(notes=self.notes, divider=self.divider))
            gen = self.robot.stream(divider=self.divider, logs=self.logs, record=self._writer, stop=self._stop)
            for rec in gen:
                if rec["type"] == "sample":
                    self.samples += 1
                    self.last_sample = rec
                    self._ready.set()
                if self.keep:
                    self.records.append(rec)
        except BaseException as exc:  # surfaced by start()/stop()
            self.error = exc
        finally:
            self._ready.set()

    def stop(self) -> dict[str, Any]:
        """Stop recording and write the footer. Returns the footer record."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        footer = self._writer.close() if self._writer is not None else {}
        if self.error is not None and not isinstance(self.error, GeneratorExit):
            raise self.error
        return footer

    def __enter__(self) -> "Recorder":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()

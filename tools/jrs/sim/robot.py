"""In-process fake robot implementing the robot side of ``docs/protocol.md``.

``SimRobot`` owns a 100 Hz tick thread (scaled by ``speed``), a 60 s telemetry
ring, the event ring, the parameter registry, the control lease, e-stop, live
streams, DUMP, SCHEMA_GET and OTA. Hosts talk to it through
:class:`jrs.sim.SimTransport` (BLE-like, via a fake bridge), the pty bridge
(``python -m jrs sim --pty``) or the HTTP stub (``python -m jrs sim --http``).

Messages come in through :meth:`SimRobot.handle`; direct replies go to the
``reply`` callback (or the BLE link sink); unsolicited stream messages
(TELEM, STATUS, EVENT, LOG, DUMP_DATA) go to the link sink only.
"""

from __future__ import annotations

import collections
import hashlib
import math
import random
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

from ..protocol import (
    MAX_MESSAGE,
    MOTION_ACTIONS,
    MOTION_TYPES,
    PROTOCOL_VERSION,
    REBOOT_MAGIC,
    TELEMETRY_BLOB_MAGIC,
    AckPayload,
    Action,
    ActionPayload,
    ArmTargetPayload,
    DrivePayload,
    DumpEndPayload,
    DumpPayload,
    EventPayload,
    EventsGetPayload,
    GamepadPayload,
    HeaderFlag,
    InfoPayload,
    LogLevel,
    LogPayload,
    MarkPayload,
    Message,
    MsgType,
    OtaBeginPayload,
    OtaDataPayload,
    OtaStatusPayload,
    ParamGetPayload,
    ParamSetPayload,
    ParamStoreOp,
    ParamStorePayload,
    ParamFlag,
    PingPayload,
    PongPayload,
    RebootPayload,
    SchemaChunkHeader,
    SchemaGetPayload,
    Status,
    StatusPayload,
    StreamConfigPayload,
    TelemetryBlobHeader,
    build_telem,
    make,
)
from ..schema import Schema, default_schema
from .model import RobotModel
from .params import ParamStore

Sink = Callable[[bytes], None]

RING_SECONDS = 60
SIM_FW_VERSION = "sim-1.0.0"
OTA_MAX_SIZE = 4 * 1024 * 1024


@dataclass
class Event:
    index: int
    t_ms: int
    code: int
    a: float
    b: float
    text: str = ""

    def to_json(self, schema: Schema) -> dict[str, Any]:
        d: dict[str, Any] = {"index": self.index, "t_ms": self.t_ms, "code": self.code,
                             "name": schema.event_name(self.code), "a": self.a, "b": self.b}
        if self.text:
            d["text"] = self.text
        return d


class SimRobot:
    """A fake robot. Thread-safe; call :meth:`close` when done."""

    def __init__(
        self,
        *,
        seed: int = 1,
        speed: float = 1.0,
        mtu: int = 517,
        prefill_s: float = 0.0,
        name: str = "JRS-51A0",
        schema: Schema | None = None,
        start: bool = True,
    ) -> None:
        self.schema = schema or default_schema()
        self.rng = random.Random(seed)
        self.speed = speed
        self.mtu = mtu
        self.name = name
        self.fw_version = SIM_FW_VERSION
        self.params = ParamStore()
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._boot()
        if prefill_s > 0:
            self.run_ticks(int(prefill_s * 100))
        if start:
            self.start()

    # ---- lifecycle --------------------------------------------------------------
    def _boot(self) -> None:
        self.t_ms = 1000
        self.seq = 0
        self.ring: collections.deque[bytes] = collections.deque(maxlen=RING_SECONDS * 100)
        self.ring_seqs: collections.deque[int] = collections.deque(maxlen=RING_SECONDS * 100)
        self.events: collections.deque[Event] = collections.deque(maxlen=256)
        self.event_index = 0
        self.model = RobotModel(self.schema, self.params, self.rng, self._model_event, self._model_log)
        self.link_sink: Sink | None = None
        self.link_mtu = 0
        self.stream_enabled = False
        self.stream_divider = 1
        self.stream_logs = False
        self._pending_telem: list[bytes] = []
        self._telem_age = 0
        self.telem_dropped = 0
        self.lease_active = False
        self.lease_until = 0
        self.lease_last = 0
        self.gamepad = GamepadPayload()
        self._prev_buttons = 0
        self._prev_misc = 0
        self.wifi_on = True
        self._dump: list[bytes] | None = None
        self._dump_pos = 0
        self._dump_seqs: list[int] = []
        self._dump_sink: Sink | None = None
        self.ota: dict[str, Any] | None = None
        self.ota_drop_offsets: set[int] = set()
        self._reboot_at: int | None = None
        self._out_seq = 0
        self.loop_max_us = 900
        self._add_event("boot", 1.0, 0.0)

    def start(self) -> None:
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="jrs-sim-robot", daemon=True)
            self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
        self._thread = None

    def _run(self) -> None:
        period = 0.01 / max(self.speed, 1e-3)
        nxt = time.monotonic()
        while not self._stop.is_set():
            nxt += period
            behind = time.monotonic() - nxt
            if behind > 0.2:  # fell far behind (debugger, suspended): resync
                nxt = time.monotonic()
            self.run_ticks(1)
            delay = nxt - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)

    def run_ticks(self, n: int) -> None:
        """Advance the robot by ``n`` 10 ms ticks (used by the thread and for prefill)."""
        for _ in range(n):
            with self._lock:
                self._tick()

    # ---- link management (BLE client via the bridge) ---------------------------------
    def connect_link(self, sink: Sink, mtu: int | None = None) -> None:
        with self._lock:
            self.link_sink = sink
            self.link_mtu = mtu or self.mtu
            self._add_event("link_connect", float(self.link_mtu), 0.0)

    def disconnect_link(self) -> None:
        with self._lock:
            if self.link_sink is None:
                return
            self.link_sink = None
            self.link_mtu = 0
            self.stream_enabled = False
            self._add_event("link_disconnect", 0.0, 0.0)
            if self.lease_active:
                self._release_control("link lost")
            if self.ota is not None:
                self._ota_abort("link lost")

    # ---- outgoing ----------------------------------------------------------------
    def _next_out_seq(self) -> int:
        self._out_seq = (self._out_seq + 1) & 0xFFFF
        return self._out_seq

    def _emit(self, msg: Message, sink: Sink | None = None) -> None:
        sink = sink or self.link_sink
        if sink is not None:
            sink(msg.encode())

    def _reply(self, req: Message, reply: Sink | None, msg_type: int, payload: Any = None, tail: bytes | str = b"",
               flags: int = 0) -> None:
        self._emit(make(msg_type, payload, tail, seq=req.seq, flags=HeaderFlag.REPLY | flags), reply)

    def _ack(self, req: Message, reply: Sink | None, status: int = Status.OK, value: int = 0) -> None:
        self._reply(req, reply, MsgType.ACK, AckPayload(for_type=req.type, status=status, value=value))

    def _max_payload(self) -> int:
        mtu = self.link_mtu or 517
        return min(MAX_MESSAGE, mtu - 3) - 4

    # ---- events and logs ------------------------------------------------------------
    def _add_event(self, name: str, a: float, b: float, text: str = "") -> Event:
        self.event_index += 1
        ev = Event(self.event_index, self.t_ms, self.schema.event_code(name), float(a), float(b), text[:48])
        self.events.append(ev)
        if self.link_sink is not None:
            payload = EventPayload(index=ev.index, t_ms=ev.t_ms, code=ev.code, a=ev.a, b=ev.b)
            self._emit(make(MsgType.EVENT, payload, ev.text, seq=self._next_out_seq()))
        return ev

    def _model_event(self, name: str, a: float, b: float, text: str) -> None:
        self._add_event(name, a, b, text)

    def _model_log(self, tag: str, text: str, level: int = LogLevel.INFO) -> None:
        if self.link_sink is not None and self.stream_logs:
            line = f"[{tag}] {text}"
            self._emit(make(MsgType.LOG, LogPayload(t_ms=self.t_ms, level=level), line, seq=self._next_out_seq()))

    # ---- control lease ------------------------------------------------------------
    def _take_lease(self) -> None:
        self.lease_active = True
        self.lease_last = self.t_ms
        self.lease_until = self.t_ms + int(self.params.get("link.lease_ms"))

    def _release_control(self, reason: str) -> None:
        self.lease_active = False
        self.gamepad = GamepadPayload()
        self.model.abort(reason)

    # ---- tick -----------------------------------------------------------------------
    def _tick(self) -> None:
        self.t_ms += 10
        if self.lease_active and self.t_ms > self.lease_until:
            self._add_event("lease_timeout", float(self.t_ms - self.lease_last), 0.0)
            self._release_control("lease timeout")
        if self.ota is not None and self.t_ms - self.ota["last_ms"] > 10_000:
            self._ota_abort("timeout")
        self.model.step()
        raw = self._sample_values()
        data = self.schema.encode(raw)
        self.ring.append(data)
        self.ring_seqs.append(self.seq)
        self._stream_sample(data)
        self.seq += 1
        if self.t_ms % 1000 == 0 and self.link_sink is not None:
            self._emit(make(MsgType.STATUS, self.status_payload(), seq=self._next_out_seq()))
        self._pump_dump()
        if self._reboot_at is not None and self.t_ms >= self._reboot_at:
            self._do_reboot()

    def _flags(self) -> list[str]:
        m = self.model
        flags = ["can_ok"]
        if m.upside_down:
            flags.append("upside_down")
        if self.link_sink is not None:
            flags.append("link_connected")
        if self.lease_active:
            flags.append("link_control")
        if m.estopped:
            flags.append("estop")
        if m.motors_enabled:
            flags += ["arm_l_enabled", "arm_r_enabled"]
        if self.wifi_on:
            flags.append("wifi_connected")
        if self.ota is not None:
            flags.append("ota_active")
        if m.drive_override:
            flags.append("drive_override")
        return flags

    def _sample_values(self) -> dict[str, Any]:
        m = self.model
        g = self.rng.gauss
        sp = math.sin(m.pitch)
        cp = math.cos(m.pitch)
        self.loop_max_us = int(900 + abs(g(0, 250)) + (18000 if self.rng.random() < 0.01 else 0))
        gp = self.gamepad
        return {
            "seq": self.seq,
            "t_ms": self.t_ms,
            "loop_max_us": self.loop_max_us,
            "ctrl_dt_us": int(10000 + g(0, 40)),
            "flags": self._flags(),
            "mode": m.mode,
            "input": "link" if self.lease_active else "none",
            "arm_l_fault": 0,
            "arm_r_fault": 0,
            "pitch_rad": m.pitch,
            "pitch_rate_rad_s": m.pitch_rate,
            "accel_x_g": cp + g(0, 0.01),
            "accel_y_g": -sp + g(0, 0.01),
            "accel_z_g": g(0, 0.01),
            "gyro_x_dps": g(0, 0.3),
            "gyro_y_dps": g(0, 0.3),
            "gyro_z_dps": math.degrees(m.pitch_rate),
            "bal_err_rad": m.bal_err if m.mode_name() == "nd_balancing" else 0.0,
            "bal_out_rad": m.bal_out if m.mode_name() == "nd_balancing" else 0.0,
            "bal_i": m.pid_i,
            "bal_ramp": m.ramp,
            "arm_l_tgt_rad": m.arm_tgt[0],
            "arm_r_tgt_rad": m.arm_tgt[1],
            "arm_l_pos_rad": m.arm_pos[0],
            "arm_r_pos_rad": m.arm_pos[1],
            "arm_l_vel_rad_s": m.arm_vel[0],
            "arm_r_vel_rad_s": m.arm_vel[1],
            "arm_l_tau_nm": m.arm_tau[0],
            "arm_r_tau_nm": m.arm_tau[1],
            "drive_l": m.drive[0],
            "drive_r": m.drive[1],
            "vbus_v": 24.2 - 0.04 * (abs(m.arm_tau[0]) + abs(m.arm_tau[1])) + g(0, 0.01),
            "stick_lx": gp.lx,
            "stick_ly": gp.ly,
            "stick_rx": gp.rx,
            "stick_ry": gp.ry,
            "trig_l2": gp.l2,
            "trig_r2": gp.r2,
            "buttons": gp.buttons,
            "misc_buttons": gp.misc,
            "dpad": gp.dpad,
            "arm_l_temp_c": int(round(m.temps[0])),
            "arm_r_temp_c": int(round(m.temps[1])),
        }

    def _samples_per_msg(self) -> int:
        return max(1, min(255, (self._max_payload() - 4) // self.schema.sample_size))

    def _stream_sample(self, data: bytes) -> None:
        if not (self.stream_enabled and self.link_sink is not None):
            self._pending_telem.clear()
            return
        if self.seq % self.stream_divider == 0:
            self._pending_telem.append(data)
        self._telem_age += 1
        if self._pending_telem and (len(self._pending_telem) >= self._samples_per_msg() or self._telem_age >= 3):
            self._emit(build_telem(self._pending_telem, self.schema.sample_size, seq=self._next_out_seq()))
            self._pending_telem = []
            self._telem_age = 0

    def _pump_dump(self) -> None:
        if self._dump is None:
            return
        per = self._samples_per_msg()
        for _ in range(20):
            if self._dump_pos >= len(self._dump):
                self._finish_dump(Status.OK)
                return
            chunk = self._dump[self._dump_pos : self._dump_pos + per]
            self._dump_pos += len(chunk)
            msg = build_telem(chunk, self.schema.sample_size, MsgType.DUMP_DATA,
                              seq=self._next_out_seq(), flags=HeaderFlag.REPLAY)
            self._emit(msg, self._dump_sink)

    def _finish_dump(self, status: int) -> None:
        sent = self._dump_seqs[: self._dump_pos]
        end = DumpEndPayload(count=len(sent), first_seq=sent[0] if sent else 0, last_seq=sent[-1] if sent else 0,
                             status=status)
        self._emit(make(MsgType.DUMP_END, end, seq=self._next_out_seq()), self._dump_sink)
        self._dump = None
        self._dump_sink = None

    # ---- snapshots used by the HTTP stub and INFO ------------------------------------
    def info_payload(self) -> InfoPayload:
        return InfoPayload(
            protocol_version=PROTOCOL_VERSION,
            sample_size=self.schema.sample_size,
            schema_hash=self.schema.hash,
            sample_rate_hz=self.schema.sample_rate_hz,
            param_count=len(self.params),
            ring_capacity=self.ring.maxlen or 0,
            ring_oldest_seq=self.ring_seqs[0] if self.ring_seqs else 0,
            ring_newest_seq=self.ring_seqs[-1] if self.ring_seqs else 0,
            uptime_ms=self.t_ms,
            link_mtu=self.link_mtu,
            reset_reason=1,
            ota_state=2 if self.ota is not None else 0,
            fw_version=self.fw_version,
            build_date="2026-11-28",
            name=self.name,
        )

    def status_payload(self) -> StatusPayload:
        return StatusPayload(
            t_ms=self.t_ms, free_heap=180_000, min_free_heap=150_000, free_psram=7_000_000,
            wifi_ip=int.from_bytes(bytes([127, 0, 0, 1]), "little") if self.wifi_on else 0,
            wifi_rssi=-55 if self.wifi_on else 0, wifi_state=2 if self.wifi_on else 0, gamepads=0, motors=2,
            loop_hz=2800, mode=self.model.mode, lease=int(self.lease_active), telem_dropped=self.telem_dropped,
        )

    def telemetry_blob(self, since: int, max_count: int) -> bytes:
        """``GET /api/telemetry`` body: samples with ``seq > since`` (at most ``max_count``)."""
        with self._lock:
            pairs = [(s, d) for s, d in zip(self.ring_seqs, self.ring) if s > since]
            if max_count > 0:
                pairs = pairs[:max_count]
            hdr = TelemetryBlobHeader(
                magic=TELEMETRY_BLOB_MAGIC, schema_hash=self.schema.hash, sample_size=self.schema.sample_size,
                count=len(pairs), oldest_seq=self.ring_seqs[0] if self.ring_seqs else 0,
                newest_seq=self.ring_seqs[-1] if self.ring_seqs else 0,
            )
            return hdr.pack() + b"".join(d for _, d in pairs)

    def events_json(self, since: int) -> list[dict[str, Any]]:
        with self._lock:
            return [e.to_json(self.schema) for e in self.events if e.index > since]

    def params_json(self) -> list[dict[str, Any]]:
        with self._lock:
            return [
                {"id": p.id, "name": p.name, "value": p.value, "min": p.min, "max": p.max, "def": p.default,
                 "flags": int(p.flags), "unit": p.unit}
                for p in self.params.defs
            ]

    def set_param(self, pid: int, value: float) -> tuple[int, Any]:
        """Apply a PARAM_SET; returns (status, ParamDef|None)."""
        p = self.params.by_id.get(pid)
        if p is None:
            return Status.UNKNOWN_PARAM, None
        if p.flags & ParamFlag.READONLY:
            return Status.NOT_ALLOWED, p
        if not math.isfinite(value):
            return Status.BAD_ARG, p
        p.value = p.clamp(value)
        self._add_event("param_set", float(p.id), p.value, p.name)
        return Status.OK, p

    def http_ota(self, image: bytes, sha_hex: str) -> tuple[bool, str]:
        """``POST /api/ota`` semantics: verify SHA-256, then 'reboot'."""
        with self._lock:
            if self.model.mode_name() != "idle" or self.lease_active:
                return False, "robot busy (not idle)"
            if hashlib.sha256(image).hexdigest() != sha_hex.strip().lower():
                self._add_event("ota_end", float(Status.FAILED), 0.0)
                return False, "sha256 mismatch"
            self._add_event("ota_begin", float(len(image)), 0.0)
            self._add_event("ota_end", 0.0, 0.0)
            self.fw_version = f"sim-ota-{sha_hex[:8]}"
            self._reboot_at = self.t_ms + 500
            return True, ""

    # ---- incoming --------------------------------------------------------------------
    def handle(self, data: bytes, reply: Sink | None = None) -> None:
        """Process one host->robot message. ``reply`` defaults to the BLE link sink."""
        try:
            msg = Message.decode(data)
        except Exception:
            return
        with self._lock:
            try:
                self._dispatch(msg, reply)
            except Exception:
                self._ack(msg, reply, Status.BAD_LENGTH)

    def _dispatch(self, msg: Message, reply: Sink | None) -> None:
        t = msg.type
        if t in MOTION_TYPES:
            if self.model.estopped:
                self._ack(msg, reply, Status.ESTOPPED)
                return
            self._take_lease()
        handler = _HANDLERS.get(t)
        if handler is None:
            self._ack(msg, reply, Status.UNKNOWN_TYPE)
            return
        handler(self, msg, reply)

    def _h_ping(self, msg: Message, reply: Sink | None) -> None:
        p = msg.body(PingPayload)
        self._reply(msg, reply, MsgType.PONG, PongPayload(host_ms=p.host_ms, robot_ms=self.t_ms))

    def _h_info(self, msg: Message, reply: Sink | None) -> None:
        self._reply(msg, reply, MsgType.INFO, self.info_payload())

    def _h_heartbeat(self, msg: Message, reply: Sink | None) -> None:
        pass  # lease refreshed in _dispatch

    def _h_stream(self, msg: Message, reply: Sink | None) -> None:
        c = msg.body(StreamConfigPayload)
        self.stream_enabled = bool(c.enable)
        self.stream_divider = c.divider or 2
        self.stream_logs = bool(c.logs)
        self._pending_telem = []
        self._ack(msg, reply)

    def _h_gamepad(self, msg: Message, reply: Sink | None) -> None:
        gp = msg.body(GamepadPayload)
        pressed = gp.buttons & ~self._prev_buttons
        misc_pressed = gp.misc & ~self._prev_misc
        self._prev_buttons, self._prev_misc = gp.buttons, gp.misc
        self.gamepad = gp
        if pressed & 0x04:  # X toggles nose-down balance
            if self.model.mode_name() == "idle":
                self.model.start_balance()
            elif self.model.mode_name() in ("nd_balancing", "nd_tipping"):
                self.model.stop_balance()
        if misc_pressed & 0x02:  # Select = self-right
            self.model.self_right()
        if not self.model.drive_override:
            fwd, turn = -gp.ly / 512.0, gp.rx / 512.0
            self.model.drive_cmd = [max(-1.0, min(1.0, fwd + turn)), max(-1.0, min(1.0, fwd - turn))]

    def _h_action(self, msg: Message, reply: Sink | None) -> None:
        a = msg.body(ActionPayload)
        try:
            act = Action(a.action)
        except ValueError:
            self._ack(msg, reply, Status.BAD_ARG)
            return
        m = self.model
        if act in MOTION_ACTIONS:
            if m.estopped:
                self._ack(msg, reply, Status.ESTOPPED)
                return
            self._take_lease()
        status = Status.OK
        if act == Action.ESTOP:
            self._add_event("estop", 0.0, 0.0)
            m.estop()
        elif act == Action.CLEAR_ESTOP:
            if m.estopped:
                m.clear_estop()
                self._add_event("estop_clear", 0.0, 0.0)
        elif act == Action.RELEASE:
            if self.lease_active:
                self._release_control("released")
        elif act == Action.BALANCE_START:
            status = m.start_balance()
        elif act == Action.BALANCE_STOP:
            status = m.stop_balance()
        elif act == Action.SELF_RIGHT:
            status = m.self_right()
        elif act == Action.ARMS_HOME:
            status = m.arms_home()
        elif act == Action.SET_ZERO:
            status = Status.OK if m.mode_name() == "idle" else Status.BUSY
        elif act == Action.MOTORS_OFF:
            m.abort("motors off")
        elif act == Action.BALANCE_ARM_OFFSET:
            m.arm_offset = (a.arg0, a.arg1)
        elif act == Action.WIFI_ENABLE:
            self.wifi_on = bool(a.arg0)
        if status == Status.OK:
            self._add_event("action", float(act), a.arg0)
        self._ack(msg, reply, status)

    def _h_arm_target(self, msg: Message, reply: Sink | None) -> None:
        t = msg.body(ArmTargetPayload)
        self.model.enable_motors()
        self.model.arm_override = (t.left, t.right)

    def _h_drive(self, msg: Message, reply: Sink | None) -> None:
        d = msg.body(DrivePayload)
        self.model.drive_override = True
        self.model.drive_cmd = [max(-1.0, min(1.0, d.left)), max(-1.0, min(1.0, d.right))]

    def _h_param_get(self, msg: Message, reply: Sink | None) -> None:
        p = self.params.by_id.get(msg.body(ParamGetPayload).id)
        if p is None:
            self._ack(msg, reply, Status.UNKNOWN_PARAM)
        else:
            self._reply(msg, reply, MsgType.PARAM_VALUE, self.params.payload(p))

    def _h_param_set(self, msg: Message, reply: Sink | None) -> None:
        s = msg.body(ParamSetPayload)
        status, p = self.set_param(s.id, s.value)
        if status != Status.OK:
            self._ack(msg, reply, status, s.id)
        else:
            self._reply(msg, reply, MsgType.PARAM_VALUE, self.params.payload(p))

    def _h_param_list(self, msg: Message, reply: Sink | None) -> None:
        start = msg.body(ParamGetPayload).id
        defs = [p for p in self.params.defs if p.id >= start]
        if not defs:
            self._ack(msg, reply, Status.UNKNOWN_PARAM)
            return
        for i, p in enumerate(defs):
            last = HeaderFlag.LAST if i == len(defs) - 1 else 0
            self._reply(msg, reply, MsgType.PARAM_VALUE, self.params.payload(p), flags=last)

    def _h_param_store(self, msg: Message, reply: Sink | None) -> None:
        op = msg.body(ParamStorePayload).op
        if op == ParamStoreOp.SAVE:
            self.params.save()
        elif op == ParamStoreOp.LOAD:
            self.params.load()
        elif op == ParamStoreOp.DEFAULTS:
            self.params.defaults()
        else:
            self._ack(msg, reply, Status.BAD_ARG)
            return
        self._ack(msg, reply)

    def _h_mark(self, msg: Message, reply: Sink | None) -> None:
        m = msg.body(MarkPayload)
        text = msg.tail_text(MarkPayload)[:48]
        ev = self._add_event("mark", float(m.code), 0.0, text)
        self._ack(msg, reply, Status.OK, ev.index)

    def _h_dump(self, msg: Message, reply: Sink | None) -> None:
        d = msg.body(DumpPayload)
        pairs = [(s, b) for s, b in zip(self.ring_seqs, self.ring) if s >= d.from_seq]
        if d.max_count:
            pairs = pairs[: d.max_count]
        self._dump_seqs = [s for s, _ in pairs]
        self._dump = [b for _, b in pairs]
        self._dump_pos = 0
        self._dump_sink = reply or self.link_sink

    def _h_dump_cancel(self, msg: Message, reply: Sink | None) -> None:
        if self._dump is not None:
            self._finish_dump(Status.BUSY)
        else:
            self._emit(make(MsgType.DUMP_END, DumpEndPayload(status=Status.OK), seq=self._next_out_seq()), reply)

    def _h_schema_get(self, msg: Message, reply: Sink | None) -> None:
        text = self.schema.canonical_json().encode("ascii")
        off = msg.body(SchemaGetPayload).offset
        if off > len(text):
            self._ack(msg, reply, Status.BAD_ARG)
            return
        n = self._max_payload() - SchemaChunkHeader.wire_size()
        self._reply(msg, reply, MsgType.SCHEMA_CHUNK, SchemaChunkHeader(offset=off, total=len(text)), text[off : off + n])

    def _h_reboot(self, msg: Message, reply: Sink | None) -> None:
        if msg.body(RebootPayload).magic != REBOOT_MAGIC:
            self._ack(msg, reply, Status.BAD_ARG)
            return
        self._ack(msg, reply)
        self._reboot_at = self.t_ms + 100

    def _do_reboot(self) -> None:
        sink, mtu = self.link_sink, self.link_mtu
        fw = self.fw_version
        self._boot()
        self.fw_version = fw
        if sink is not None:  # the bridge reconnects automatically
            self.connect_link(sink, mtu)

    def _h_events_get(self, msg: Message, reply: Sink | None) -> None:
        since = msg.body(EventsGetPayload).since_index
        n = 0
        for e in list(self.events):
            if e.index > since:
                p = EventPayload(index=e.index, t_ms=e.t_ms, code=e.code, a=e.a, b=e.b)
                self._reply(msg, reply, MsgType.EVENT, p, e.text)
                n += 1
        self._ack(msg, reply, Status.OK, n)

    # ---- OTA ------------------------------------------------------------------------
    def _h_ota_begin(self, msg: Message, reply: Sink | None) -> None:
        b = msg.body(OtaBeginPayload)
        if self.ota is not None:
            self._ack(msg, reply, Status.BUSY)
            return
        if self.model.mode_name() != "idle" or self.lease_active:
            self._ack(msg, reply, Status.NOT_ALLOWED)
            return
        if not 0 < b.size <= OTA_MAX_SIZE:
            self._ack(msg, reply, Status.BAD_ARG)
            return
        self.model.motors_off()
        self.model.set_mode("ota")
        self.ota = {"size": b.size, "sha": b.sha256, "buf": bytearray(), "last_ms": self.t_ms}
        self._add_event("ota_begin", float(b.size), 1.0)
        self._ack(msg, reply)

    def _h_ota_data(self, msg: Message, reply: Sink | None) -> None:
        d = msg.body(OtaDataPayload)
        data = msg.tail(OtaDataPayload)
        if self.ota is None:
            self._reply(msg, reply, MsgType.OTA_STATUS, OtaStatusPayload(received=0, status=Status.NOT_ALLOWED))
            return
        if d.offset in self.ota_drop_offsets:  # test hook: lose this write silently
            self.ota_drop_offsets.discard(d.offset)
            return
        buf: bytearray = self.ota["buf"]
        self.ota["last_ms"] = self.t_ms
        if d.offset != len(buf) or len(buf) + len(data) > self.ota["size"]:
            self._reply(msg, reply, MsgType.OTA_STATUS, OtaStatusPayload(received=len(buf), status=Status.BAD_ARG))
            return
        buf += data
        self._reply(msg, reply, MsgType.OTA_STATUS, OtaStatusPayload(received=len(buf), status=Status.OK))

    def _h_ota_end(self, msg: Message, reply: Sink | None) -> None:
        if self.ota is None:
            self._ack(msg, reply, Status.NOT_ALLOWED)
            return
        buf = bytes(self.ota["buf"])
        ok = len(buf) == self.ota["size"] and hashlib.sha256(buf).digest() == self.ota["sha"]
        self.ota = None
        self.model.set_mode("idle")
        self._add_event("ota_end", 0.0 if ok else float(Status.FAILED), 0.0)
        self._ack(msg, reply, Status.OK if ok else Status.FAILED)
        if ok:
            self.fw_version = f"sim-ota-{hashlib.sha256(buf).hexdigest()[:8]}"
            self._reboot_at = self.t_ms + 500

    def _h_ota_abort(self, msg: Message, reply: Sink | None) -> None:
        if self.ota is not None:
            self._ota_abort("host abort")
        self._ack(msg, reply)

    def _ota_abort(self, reason: str) -> None:
        self.ota = None
        self.model.set_mode("idle")
        self._add_event("ota_end", float(Status.FAILED), 0.0)


_HANDLERS: dict[int, Callable[[SimRobot, Message, Sink | None], None]] = {
    MsgType.PING: SimRobot._h_ping,
    MsgType.GET_INFO: SimRobot._h_info,
    MsgType.HEARTBEAT: SimRobot._h_heartbeat,
    MsgType.STREAM_CONFIG: SimRobot._h_stream,
    MsgType.GAMEPAD: SimRobot._h_gamepad,
    MsgType.ACTION: SimRobot._h_action,
    MsgType.ARM_TARGET: SimRobot._h_arm_target,
    MsgType.DRIVE: SimRobot._h_drive,
    MsgType.PARAM_GET: SimRobot._h_param_get,
    MsgType.PARAM_SET: SimRobot._h_param_set,
    MsgType.PARAM_LIST: SimRobot._h_param_list,
    MsgType.PARAM_STORE: SimRobot._h_param_store,
    MsgType.MARK: SimRobot._h_mark,
    MsgType.DUMP: SimRobot._h_dump,
    MsgType.DUMP_CANCEL: SimRobot._h_dump_cancel,
    MsgType.SCHEMA_GET: SimRobot._h_schema_get,
    MsgType.REBOOT: SimRobot._h_reboot,
    MsgType.EVENTS_GET: SimRobot._h_events_get,
    MsgType.OTA_BEGIN: SimRobot._h_ota_begin,
    MsgType.OTA_DATA: SimRobot._h_ota_data,
    MsgType.OTA_END: SimRobot._h_ota_end,
    MsgType.OTA_ABORT: SimRobot._h_ota_abort,
}

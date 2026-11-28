"""BLE link via the M5Stack Core2 bridge on a USB serial port (COBS frames, 921600 baud).

pyserial is imported lazily, only when a real port is opened. Tests inject a
fake port object through ``serial_factory``.
"""

from __future__ import annotations

import re
import threading
import time
from typing import Any, Callable, Protocol

from ..errors import LinkError
from ..framing import FrameDecoder, encode_frame
from ..protocol import BridgeStatusPayload, Message, MsgType, make
from .base import Transport
from .ports import list_ports

DEFAULT_BAUD = 921600


class SerialLike(Protocol):
    """The subset of ``serial.Serial`` this transport uses."""

    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def close(self) -> None: ...

    @property
    def in_waiting(self) -> int: ...


def _open_pyserial(port: str, baud: int) -> SerialLike:
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise LinkError(
            "pyserial is required for --via ble (pip install pyserial, or use "
            "~/.platformio/penv/bin/python which ships it)"
        ) from exc
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 0.05
    s.write_timeout = 2.0
    # Do not toggle DTR/RTS on open: on ESP32 boards that resets the chip.
    s.dtr = False
    s.rts = False
    try:
        s.open()
    except (OSError, serial.SerialException) as exc:
        if not is_pty(port):
            raise LinkError(f"cannot open {port}: {exc}") from exc
        # Pseudo-terminals (the simulator) reject non-standard baud rates; the rate is meaningless there.
        s.baudrate = 115200
        try:
            s.open()
        except (OSError, serial.SerialException) as exc2:
            raise LinkError(f"cannot open {port}: {exc2}") from exc2
    return s


def is_pty(port: str) -> bool:
    """True for pseudo-terminal slaves (macOS ``/dev/ttysNNN``, Linux ``/dev/pts/N``)."""
    return bool(re.match(r"^/dev/(ttys\d+|pts/\d+)$", port))


def auto_port() -> str:
    """The single likely bridge port, probing with BRIDGE_GET_STATUS when several exist."""
    ports = list_ports()
    if not ports:
        raise LinkError("no USB serial port found for the Core2 bridge; pass --port or set JRS_PORT")
    if len(ports) == 1:
        return ports[0].device
    for p in ports:
        if probe_bridge(p.device):
            return p.device
    names = ", ".join(p.device for p in ports)
    raise LinkError(f"several serial ports and none answered as a bridge ({names}); pass --port")


def probe_bridge(port: str, timeout: float = 1.5) -> bool:
    """True if a JRS bridge answers BRIDGE_GET_STATUS on ``port``."""
    try:
        t = SerialBridgeTransport(port, timeout=timeout).open()
    except LinkError:
        return False
    try:
        t.collect(make(MsgType.BRIDGE_GET_STATUS), {MsgType.BRIDGE_STATUS}, lambda m: True, timeout)
        return True
    except LinkError:
        return False
    finally:
        t.close()


class SerialBridgeTransport(Transport):
    """Host <-> Core2 bridge <-> (BLE) <-> robot."""

    kind = "ble"
    has_bridge = True

    def __init__(
        self,
        port: str | None = None,
        baud: int = DEFAULT_BAUD,
        timeout: float = 2.0,
        serial_factory: Callable[[str, int], SerialLike] | None = None,
    ) -> None:
        super().__init__(timeout)
        self.port = port
        self.baud = baud
        self._factory = serial_factory or _open_pyserial
        self._ser: SerialLike | None = None
        self._reader: threading.Thread | None = None
        self._stop = threading.Event()
        self._wlock = threading.Lock()
        self.decoder = FrameDecoder()
        self.bridge_status: BridgeStatusPayload | None = None
        self.bridge_status_time = 0.0
        self.mtu = 0

    def open(self) -> "SerialBridgeTransport":
        if self._ser is not None:
            return self
        if not self.port:
            self.port = auto_port()
        self._ser = self._factory(self.port, self.baud)
        self._stop.clear()
        self._reader = threading.Thread(target=self._read_loop, name=f"jrs-serial-{self.port}", daemon=True)
        self._reader.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._reader is not None and self._reader is not threading.current_thread():
            self._reader.join(timeout=1.0)
        if self._ser is not None:
            try:
                self._ser.close()
            except OSError:
                pass
        self._ser = None
        super().close()

    def _write(self, data: bytes) -> None:
        if self._ser is None:
            raise LinkError("serial port not open")
        frame = encode_frame(data)
        with self._wlock:
            try:
                self._ser.write(frame)
            except Exception as exc:  # pyserial raises SerialException / SerialTimeoutException
                raise LinkError(f"serial write failed: {exc}") from exc

    def _read_loop(self) -> None:
        ser = self._ser
        assert ser is not None
        while not self._stop.is_set():
            try:
                n = ser.in_waiting
                data = ser.read(n if n > 0 else 1)
            except Exception as exc:  # port unplugged, closed under us, ...
                if not self._stop.is_set():
                    self.router.close(LinkError(f"serial read failed: {exc}"))
                return
            if not data:
                continue
            for raw in self.decoder.feed(data):
                try:
                    msg = Message.decode(raw)
                except Exception:
                    continue
                self._observe(msg)
                self.router.dispatch(msg)

    def _observe(self, msg: Message) -> None:
        if msg.type == MsgType.BRIDGE_STATUS:
            try:
                self.bridge_status = msg.body(BridgeStatusPayload)
                self.bridge_status_time = time.monotonic()
                self.mtu = self.bridge_status.mtu
            except Exception:
                pass

    def stats(self) -> dict[str, Any]:
        return {
            "port": self.port,
            "frames": self.decoder.frames,
            "crc_errors": self.decoder.crc_errors,
            "overflows": self.decoder.overflows,
            "sent": self.sent,
            "unclaimed": self.router.unclaimed,
        }

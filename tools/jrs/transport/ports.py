"""Find the M5Stack Core2 bridge's USB serial port."""

from __future__ import annotations

import fnmatch
import glob
import sys
from dataclasses import dataclass

# USB-UART bridges used by the Core2 (and the robot's StickC Plus2).
KNOWN_VID_PID = {
    (0x10C4, 0xEA60): "CP210x",
    (0x1A86, 0x55D4): "CH9102",
    (0x1A86, 0x7523): "CH340",
    (0x1A86, 0x55D3): "CH343",
    (0x0403, 0x6001): "FTDI",
}

DEVICE_PATTERNS = (
    "/dev/cu.usbserial-*",
    "/dev/cu.wchusbserial*",
    "/dev/cu.SLAB_USBtoUART*",
    "/dev/cu.usbmodem*",
    "/dev/ttyUSB*",
    "/dev/ttyACM*",
)


@dataclass
class PortInfo:
    device: str
    description: str = ""
    chip: str = ""
    serial_number: str = ""

    def to_dict(self) -> dict[str, str]:
        return {"device": self.device, "description": self.description, "chip": self.chip, "serial": self.serial_number}


def _likely_name(device: str) -> bool:
    return any(fnmatch.fnmatch(device, p) for p in DEVICE_PATTERNS)


def list_ports(all_ports: bool = False) -> list[PortInfo]:
    """Likely bridge ports (CP210x / CH9102 USB-UARTs), most likely first.

    Uses ``serial.tools.list_ports`` when pyserial is installed, otherwise globs
    ``/dev``. ``all_ports=True`` returns every serial port pyserial knows about.
    """
    found: list[PortInfo] = []
    try:
        from serial.tools import list_ports as lp  # type: ignore[import-not-found]
    except ImportError:
        lp = None
    if lp is not None:
        for p in lp.comports():
            chip = KNOWN_VID_PID.get((p.vid or 0, p.pid or 0), "")
            if all_ports or chip or _likely_name(p.device):
                found.append(PortInfo(p.device, p.description or "", chip, p.serial_number or ""))
    else:
        for pattern in DEVICE_PATTERNS:
            for dev in sorted(glob.glob(pattern)):
                found.append(PortInfo(dev, "", ""))
    # macOS exposes both /dev/tty.* and /dev/cu.*; prefer cu.* (no DCD wait).
    if sys.platform == "darwin":
        found = [p for p in found if not p.device.startswith("/dev/tty.")] or found
    seen: set[str] = set()
    unique = []
    for p in sorted(found, key=lambda p: (not p.chip, p.device)):
        if p.device not in seen:
            seen.add(p.device)
            unique.append(p)
    return unique

"""``python -m jrs`` command line.

Every subcommand accepts ``--via ble|wifi|sim``, ``--port``, ``--host``,
``--timeout`` and ``--json``; ``JRS_VIA`` / ``JRS_PORT`` / ``JRS_HOST`` set defaults.
"""

from __future__ import annotations

import argparse
import sys

from .. import __version__
from ..errors import JrsError
from . import offline_cmds, robot_cmds
from .common import connection_parent, err

EPILOG = """examples:
  python -m jrs info --via wifi --host 192.168.1.42
  python -m jrs param set nd.kp 1.2
  python -m jrs stream --seconds 20 -o telemetry/runs/2026-11-28_2104_kp1.2.jsonl --summary
  python -m jrs ota --via wifi --host $UPLOAD_PORT .pio/build/m5stickc-plus2/firmware.bin
  python -m jrs telemetry summarize telemetry/legacy/2026-02-07_nose_down_balance.jsonl
  python -m jrs info --via sim          # built-in simulator, no hardware needed
"""


def build_parser() -> argparse.ArgumentParser:
    parent = connection_parent()
    ap = argparse.ArgumentParser(
        prog="python -m jrs",
        description="JumpRopeStick host tools: control, telemetry, OTA (BLE via Core2 bridge, or WiFi).",
        epilog=EPILOG,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--version", action="version", version=f"jrs {__version__}")
    sub = ap.add_subparsers(dest="cmd", required=True, metavar="<command>")
    robot_cmds.register(sub, parent)
    offline_cmds.register(sub, parent)
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return int(args.func(args) or 0)
    except KeyboardInterrupt:
        return 130
    except (JrsError, OSError, ValueError) as exc:
        err(str(exc))
        return 1

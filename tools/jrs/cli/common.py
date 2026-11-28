"""Shared CLI plumbing: connection options, output helpers."""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any, Callable

from ..client import Robot


def default_via() -> str:
    env = os.environ.get("JRS_VIA")
    if env:
        return env
    if os.environ.get("JRS_HOST") and not os.environ.get("JRS_PORT"):
        return "wifi"
    return "ble"


def connection_parent() -> argparse.ArgumentParser:
    """Options accepted by every subcommand (so they may follow the command name)."""
    p = argparse.ArgumentParser(add_help=False)
    g = p.add_argument_group("connection")
    g.add_argument("--via", choices=("ble", "wifi", "sim"), default=default_via(),
                   help="link: ble = Core2 bridge on USB serial, wifi = HTTP to the robot, sim = built-in simulator "
                        "(default: $JRS_VIA, else wifi if only $JRS_HOST is set, else ble)")
    g.add_argument("--port", default=os.environ.get("JRS_PORT"),
                   help="bridge serial port (default $JRS_PORT, else auto-detect)")
    g.add_argument("--host", default=os.environ.get("JRS_HOST"),
                   help="robot IP / hostname / http://ip[:port] for --via wifi (default $JRS_HOST)")
    g.add_argument("--timeout", type=float, default=2.0, help="reply timeout in seconds (default 2)")
    g.add_argument("--json", action="store_true", help="machine-readable JSON output")
    return p


def connect(args: argparse.Namespace) -> Robot:
    kw: dict[str, Any] = {}
    if args.via == "sim":
        kw["prefill_s"] = 2.0
    return Robot.connect(args.via, port=args.port, host=args.host, timeout=args.timeout, **kw)


def emit(args: argparse.Namespace, data: Any, text: Callable[[Any], str] | str | None = None) -> None:
    """Print ``data`` as JSON (``--json``) or as human text."""
    if getattr(args, "json", False) or text is None:
        print(json.dumps(data, indent=2, default=str))
    else:
        print(text(data) if callable(text) else text)


def err(msg: str) -> None:
    print(f"error: {msg}", file=sys.stderr)


def progress_printer(label: str, stream: Any = None) -> Callable[[int, int], None]:
    """Progress callback printing every ~5% (or every 500 items when the total is unknown)."""
    out = stream or sys.stderr
    state = {"last": -1}

    def cb(done: int, total: int) -> None:
        if total:
            pct = int(done * 100 / total)
            if pct // 5 != state["last"] // 5 or done == total:
                state["last"] = pct
                print(f"{label} {pct:3d}% ({done}/{total} bytes)" if label == "OTA" else f"{label} {pct:3d}% ({done}/{total})",
                      file=out, flush=True)
        elif done // 500 != state["last"] // 500:
            state["last"] = done
            print(f"{label} {done}", file=out, flush=True)

    return cb

"""Shared test helpers (stdlib only)."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from typing import Callable

REPO = Path(__file__).resolve().parents[2]
TOOLS = REPO / "tools"
INCLUDE = REPO / "shared" / "jrs_protocol" / "include"
SCHEMA_JSON = REPO / "shared" / "telemetry_schema.json"
SCHEMA_H = INCLUDE / "jrs" / "telemetry_schema.h"
PROTOCOL_H = INCLUDE / "jrs" / "protocol.h"
LEGACY_RAW = REPO / "telemetry" / "legacy" / "2026-02-07_nose_down_balance.raw.log"
LEGACY_JSONL = REPO / "telemetry" / "legacy" / "2026-02-07_nose_down_balance.jsonl"
LEGACY_SUMMARY = REPO / "telemetry" / "legacy" / "2026-02-07_nose_down_balance.summary.md"


def legacy_raw_path() -> Path:
    """The raw legacy log (moved from docs/balance.log)."""
    return LEGACY_RAW if LEGACY_RAW.exists() else REPO / "docs" / "balance.log"


class TempDirMixin(unittest.TestCase):
    def setUp(self) -> None:
        super().setUp()
        self.tmp = Path(tempfile.mkdtemp(prefix="jrs-test-"))
        self.addCleanup(shutil.rmtree, self.tmp, True)


def wait_until(pred: Callable[[], bool], timeout: float = 5.0, interval: float = 0.02) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(interval)
    return pred()


def run_cli(*args: str, timeout: float = 60.0, python: str | None = None) -> subprocess.CompletedProcess[str]:
    env = dict(os.environ)
    env["PYTHONPATH"] = str(TOOLS) + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    env.pop("JRS_VIA", None)
    env.pop("JRS_PORT", None)
    env.pop("JRS_HOST", None)
    env["JRS_CACHE"] = tempfile.gettempdir() + "/jrs-test-cache"
    return subprocess.run(
        [python or sys.executable, "-m", "jrs", *args],
        capture_output=True, text=True, timeout=timeout, env=env, cwd=str(REPO),
    )


def pyserial_python() -> str | None:
    """An interpreter with pyserial (this one, or PlatformIO's), or None."""
    try:
        import serial  # type: ignore[import-not-found]  # noqa: F401

        return sys.executable
    except ImportError:
        pass
    pio = Path.home() / ".platformio" / "penv" / "bin" / "python"
    if pio.exists():
        r = subprocess.run([str(pio), "-c", "import serial"], capture_output=True)
        if r.returncode == 0:
            return str(pio)
    return None


def threads_settle() -> None:
    """Give background threads a moment to exit (keeps tests independent)."""
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and any(t.name.startswith("jrs-") for t in threading.enumerate()):
        time.sleep(0.02)

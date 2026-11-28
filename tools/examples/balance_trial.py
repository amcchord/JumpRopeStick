#!/usr/bin/env python3
"""One closed-loop nose-down balance trial -- the template for an agent's experiment.

    PYTHONPATH=tools python3 tools/examples/balance_trial.py --sim --seconds 10 --set nd.kp=1.5
    PYTHONPATH=tools python3 tools/examples/balance_trial.py --via ble --seconds 15 --set nd.kp=1.2 --set nd.kd=1.8

Steps: connect -> snapshot params -> apply --set overrides -> record telemetry to
telemetry/runs/YYYY-MM-DD_HHMM_<label>.jsonl -> MARK -> BALANCE_START while a lease
keeper sends heartbeats -> run N seconds -> BALANCE_STOP -> wait for idle ->
release -> restore params -> print the run summary and a JSON metrics line.

Safety: Ctrl-C stops the balance gracefully; the robot also aborts on its own if
heartbeats stop (lease timeout). Keep a hand on the bridge's E-STOP button.
"""

from __future__ import annotations

import argparse
import contextlib
import datetime as dt
import json
import os
import re
import sys
import time
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # make `import jrs` work without PYTHONPATH

import jrs  # noqa: E402
from jrs.telemetry.jsonl import Run  # noqa: E402
from jrs.telemetry.metrics import run_metrics  # noqa: E402
from jrs.telemetry.summarize import summarize  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
RUNS = REPO / "telemetry" / "runs"


def parse_overrides(items: list[str]) -> dict[str, float]:
    out = {}
    for item in items:
        name, sep, value = item.partition("=")
        if not sep:
            raise SystemExit(f"--set expects NAME=VALUE, got {item!r}")
        out[name.strip()] = float(value)
    return out


def default_path(label: str, out_dir: Path = RUNS) -> Path:
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H%M")
    slug = re.sub(r"[^A-Za-z0-9.+-]+", "_", label).strip("_") or "trial"
    path = out_dir / f"{stamp}_{slug}.jsonl"
    n = 2
    while path.exists():
        path = out_dir / f"{stamp}_{slug}_{n}.jsonl"
        n += 1
    return path


def run_trial(
    robot: jrs.Robot,
    seconds: float,
    overrides: dict[str, float] | None = None,
    out_path: Path | None = None,
    label: str = "balance_trial",
    restore: bool = True,
    settle: float = 1.0,
) -> dict[str, Any]:
    """Run one trial and return ``{"path", "params", "metrics"}``."""
    overrides = overrides or {}
    robot.ensure_schema()
    before = robot.param_values()
    applied = {name: robot.set_param(name, v).value for name, v in overrides.items()}
    for name, v in overrides.items():
        if applied[name] != v:
            print(f"note: {name}={v} clamped to {applied[name]}", file=sys.stderr)
    out_path = out_path or default_path(label)
    notes = f"{label}: " + (" ".join(f"{k}={v:g}" for k, v in applied.items()) or "defaults") + f", {seconds:g} s"
    try:
        with robot.recorder(out_path, notes=notes, logs=True) as rec:
            time.sleep(settle)  # some idle context before the trial
            robot.mark(f"{label} start")
            with robot.lease() as lease:
                robot.balance_start()
                t_end = time.monotonic() + seconds
                try:
                    while time.monotonic() < t_end:
                        if lease.estopped.is_set():
                            print("robot is e-stopped; ending trial", file=sys.stderr)
                            break
                        time.sleep(0.1)
                finally:
                    with contextlib.suppress(jrs.JrsError):
                        robot.balance_stop()
                        robot.wait_for_mode(("idle", "estop"), timeout=5.0)
            robot.mark(f"{label} end")
            time.sleep(settle)
            print(f"recorded {rec.samples} samples -> {out_path}", file=sys.stderr)
    finally:
        if restore and overrides:
            for name in overrides:
                with contextlib.suppress(jrs.JrsError):
                    robot.set_param(name, before[name])
    run = Run.load(out_path)
    return {"path": str(out_path), "params": applied, "metrics": run_metrics(run), "run": run}


def add_connection_args(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--via", choices=("ble", "wifi", "sim"), default=os.environ.get("JRS_VIA", "ble"))
    ap.add_argument("--port", default=os.environ.get("JRS_PORT"))
    ap.add_argument("--host", default=os.environ.get("JRS_HOST"))
    ap.add_argument("--sim", action="store_true", help="use the built-in simulator (same as --via sim)")
    ap.add_argument("--speed", type=float, default=1.0, help="simulator speed factor (<= 4 keeps the lease alive)")


def connect(args: argparse.Namespace) -> jrs.Robot:
    if args.sim or args.via == "sim":
        return jrs.Robot.connect("sim", speed=args.speed, prefill_s=1.0)
    return jrs.Robot.connect(args.via, port=args.port, host=args.host)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_connection_args(ap)
    ap.add_argument("--seconds", type=float, default=10.0, help="balance duration (wall clock)")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="param override (repeatable)")
    ap.add_argument("--label", default=None, help="file label (default: balance_<overrides>)")
    ap.add_argument("-o", "--output", type=Path, help="JSONL path (default telemetry/runs/<stamp>_<label>.jsonl)")
    ap.add_argument("--keep-params", action="store_true", help="do not restore params afterwards")
    ap.add_argument("--quiet", action="store_true", help="print only the metrics JSON")
    args = ap.parse_args(argv)

    overrides = parse_overrides(args.set)
    label = args.label or ("balance_" + "_".join(f"{k.split('.')[-1]}{v:g}" for k, v in overrides.items())).rstrip("_")
    if label == "balance":
        label = "balance_trial"
    with connect(args) as robot:
        if robot.via == "sim" and not args.label:
            label = "sim_" + label
        info = robot.info()
        print(f"connected via {robot.via}: {info.name} fw {info.fw_version}", file=sys.stderr)
        result = run_trial(robot, args.seconds, overrides, args.output, label, restore=not args.keep_params)
    if not args.quiet:
        print(summarize(result["run"]))
    print(json.dumps({"path": result["path"], "params": result["params"], **result["metrics"]}))
    return 0


if __name__ == "__main__":
    sys.exit(main())

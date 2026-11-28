"""CLI commands that work on files (``telemetry ...``) or run the simulator (``sim``)."""

from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from pathlib import Path

from ..telemetry.csv_export import write_csv
from ..telemetry.jsonl import Run, RunWriter
from ..telemetry.legacy import convert_legacy
from ..telemetry.summarize import summarize
from .common import emit


def register(sub: argparse._SubParsersAction, parent: argparse.ArgumentParser) -> None:
    p = sub.add_parser("telemetry", help="offline telemetry tools: summarize | to-csv | convert-legacy")
    tsub = p.add_subparsers(dest="tcmd", required=True, metavar="{summarize,to-csv,convert-legacy}")

    q = tsub.add_parser("summarize", parents=[parent], help="Markdown digest of a JSONL run (read this first)")
    q.add_argument("file")
    q.add_argument("-o", "--output", help="write the Markdown here instead of stdout")
    q.set_defaults(func=cmd_summarize)

    q = tsub.add_parser("to-csv", parents=[parent], help="samples -> CSV (flags as flag_<name> 0/1 columns)")
    q.add_argument("file")
    q.add_argument("-o", "--output", help="CSV path (default: <file>.csv; '-' = stdout)")
    q.set_defaults(func=cmd_to_csv)

    q = tsub.add_parser("convert-legacy", parents=[parent], help="legacy log capture -> JSONL")
    q.add_argument("file", help="raw log (e.g. telemetry/legacy/2026-02-07_nose_down_balance.raw.log)")
    q.add_argument("-o", "--output", help="JSONL path (default: <file without .raw.log/.log>.jsonl)")
    q.add_argument("--summary", nargs="?", const="auto", help="also write a summary (default <output>.summary.md)")
    q.add_argument("--created-utc", help="override header created_utc (for reproducible output)")
    q.set_defaults(func=cmd_convert_legacy)

    p = sub.add_parser("sim", parents=[parent], help="run the simulated robot on a pty (fake bridge) and/or HTTP")
    p.add_argument("--pty", action="store_true", help="serve a fake Core2 bridge on a pseudo-terminal (prints the path)")
    p.add_argument("--http", type=int, metavar="PORT", help="serve the WiFi HTTP API on 127.0.0.1:PORT")
    p.add_argument("--speed", type=float, default=1.0, help="simulation speed factor")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--prefill", type=float, default=5.0, help="seconds of telemetry history at start")
    p.add_argument("--seconds", type=float, default=None, help="exit after this long (default: until Ctrl-C)")
    p.set_defaults(func=cmd_sim)


def _sibling(base: Path, suffix: str) -> Path:
    """``runs/x_kp1.2`` + ``.csv`` -> ``runs/x_kp1.2.csv`` (``with_suffix`` would eat ``.2``)."""
    return base.with_name(base.name + suffix)


def _base(path: Path) -> Path:
    """``runs/x.jsonl.gz`` -> ``runs/x``."""
    name = re.sub(r"\.jsonl(\.gz)?$", "", path.name)
    return path.with_name(name)


def _stem(path: Path) -> Path:
    name = re.sub(r"(\.raw)?\.(log|txt)$", "", path.name)
    return path.with_name(name)


def cmd_summarize(args: argparse.Namespace) -> int:
    run = Run.load(args.file)
    text = summarize(run)
    if args.output:
        Path(args.output).write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0


def cmd_to_csv(args: argparse.Namespace) -> int:
    run = Run.load(args.file)
    if args.output == "-":
        n = write_csv(run, sys.stdout)
        return 0
    out = Path(args.output) if args.output else _sibling(_base(Path(args.file)), ".csv")
    with open(out, "w", encoding="utf-8", newline="") as fh:
        n = write_csv(run, fh)
    emit(args, {"output": str(out), "rows": n}, f"wrote {out} ({n} rows)")
    return 0


def cmd_convert_legacy(args: argparse.Namespace) -> int:
    src = Path(args.file)
    out = Path(args.output) if args.output else _sibling(_stem(src), ".jsonl")
    with open(src, encoding="utf-8", errors="replace") as fh:
        res = convert_legacy(fh, source_file=src.name, created_utc=args.created_utc)
    with RunWriter(out, res.header) as w:
        w.write_many(res.records)
    footer = w.footer or {}
    stats = {**res.stats, "output": str(out), "gaps": footer.get("gaps")}
    if args.summary:
        md = Path(args.summary) if args.summary != "auto" else _sibling(_base(out), ".summary.md")
        md.write_text(summarize(Run.load(out)), encoding="utf-8")
        stats["summary"] = str(md)
    emit(args, stats, lambda d: (
        f"{src} -> {out}: {d['lines_in']} lines in, {d['duplicates_removed']} duplicates removed, "
        f"{d['samples']} samples, {d['events']} events, {d['logs']} logs"
        + (f"; summary {d['summary']}" if d.get("summary") else "")))
    return 0


def cmd_sim(args: argparse.Namespace) -> int:
    from ..sim import SimHttpServer, SimRobot

    if not args.pty and args.http is None:
        raise SystemExit("sim needs --pty and/or --http PORT")
    robot = SimRobot(seed=args.seed, speed=args.speed, prefill_s=args.prefill)
    servers: list[object] = []
    try:
        if args.pty:
            from ..sim.pty_server import PtyBridgeServer

            pty = PtyBridgeServer(robot).start()
            servers.append(pty)
            print(f"pty: {pty.path}", flush=True)
            print(f"  try: python -m jrs info --via ble --port {pty.path}", file=sys.stderr, flush=True)
        if args.http is not None:
            http = SimHttpServer(robot, port=args.http).start()
            servers.append(http)
            print(f"http: {http.url}", flush=True)
            print(f"  try: python -m jrs info --via wifi --host {http.url}", file=sys.stderr, flush=True)
        stop = threading.Event()
        try:
            stop.wait(args.seconds) if args.seconds else _wait_forever()
        except KeyboardInterrupt:
            pass
    finally:
        for s in servers:
            s.close()  # type: ignore[attr-defined]
        robot.close()
    return 0


def _wait_forever() -> None:
    while True:
        time.sleep(3600)

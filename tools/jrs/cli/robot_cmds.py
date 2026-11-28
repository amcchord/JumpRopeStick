"""CLI commands that talk to a robot (or the bridge)."""

from __future__ import annotations

import argparse
import contextlib
import sys
import time
from pathlib import Path
from typing import Any

from ..protocol import Action, parse_action
from ..telemetry.jsonl import dumps
from ..telemetry.summarize import summarize_file
from ..transport.ports import list_ports
from .common import connect, emit, progress_printer


def register(sub: argparse._SubParsersAction, parent: argparse.ArgumentParser) -> None:
    p = sub.add_parser("ports", parents=[parent], help="list likely Core2 bridge serial ports")
    p.add_argument("--all", action="store_true", help="list every serial port")
    p.set_defaults(func=cmd_ports)

    p = sub.add_parser("bridge", parents=[parent], help="Core2 bridge: status | scan | connect [name] | disconnect")
    p.add_argument("op", choices=("status", "scan", "connect", "disconnect"))
    p.add_argument("name", nargs="?", default="",
                   help="connect: exact robot name (case-insensitive) or BLE address; omit = first JRS robot")
    p.set_defaults(func=cmd_bridge)

    p = sub.add_parser("info", parents=[parent], help="robot INFO (firmware, schema hash, telemetry ring)")
    p.set_defaults(func=cmd_info)

    p = sub.add_parser("ping", parents=[parent], help="round-trip time")
    p.add_argument("-n", "--count", type=int, default=5)
    p.set_defaults(func=cmd_ping)

    p = sub.add_parser("param", parents=[parent], help="runtime params: list | get | set | save | load | defaults")
    p.add_argument("op", choices=("list", "get", "set", "save", "load", "defaults"))
    p.add_argument("name", nargs="?", help="param name (get/set) or prefix filter (list)")
    p.add_argument("value", nargs="?", type=float, help="value for set")
    p.set_defaults(func=cmd_param)

    names = ", ".join(a.name.lower() for a in Action if a)
    p = sub.add_parser("action", parents=[parent], help=f"run an ACTION ({names})")
    p.add_argument("name", help="action name or id")
    p.add_argument("arg0", nargs="?", type=float, default=0.0)
    p.add_argument("arg1", nargs="?", type=float, default=0.0)
    p.add_argument("--hold", type=float, default=0.0, metavar="S",
                   help="keep the control lease (heartbeats) for S seconds, then release; without it a motion "
                        "action is aborted when the lease times out (~0.5 s)")
    p.set_defaults(func=cmd_action)

    for name, act, text in (("estop", Action.ESTOP, "latch the e-stop (motors slack, drive neutral)"),
                            ("clear-estop", Action.CLEAR_ESTOP, "clear the e-stop latch"),
                            ("release", Action.RELEASE, "drop the control lease")):
        p = sub.add_parser(name, parents=[parent], help=text)
        p.set_defaults(func=cmd_simple_action, action_id=act)

    p = sub.add_parser("mark", parents=[parent], help="annotate the robot's event log (EV_MARK)")
    p.add_argument("text")
    p.add_argument("--code", type=int, default=0)
    p.set_defaults(func=cmd_mark)

    p = sub.add_parser("events", parents=[parent], help="retained robot events")
    p.add_argument("--since", type=int, default=0)
    p.set_defaults(func=cmd_events)

    p = sub.add_parser("stream", parents=[parent], help="live telemetry -> JSONL (stdout or -o file)")
    p.add_argument("--seconds", type=float, default=None, help="duration (default: until Ctrl-C)")
    p.add_argument("-o", "--output", help="write a JSONL run file (e.g. telemetry/runs/YYYY-MM-DD_HHMM_topic.jsonl)")
    p.add_argument("--divider", type=int, default=1, help="send every Nth 100 Hz sample")
    p.add_argument("--logs", action="store_true", help="also stream robot log lines")
    p.add_argument("--status", action="store_true", help="include 1 Hz STATUS records on stdout")
    p.add_argument("--notes", help="notes for the JSONL header")
    p.add_argument("--summary", action="store_true", help="print the Markdown summary when done (needs -o)")
    p.set_defaults(func=cmd_stream)

    p = sub.add_parser("download", parents=[parent], help="download the robot's ~60 s telemetry ring -> JSONL")
    p.add_argument("-o", "--output", help="JSONL file (default: stdout)")
    p.add_argument("--from-seq", type=int, default=0)
    p.add_argument("--max", type=int, default=0, help="max samples (0 = all)")
    p.add_argument("--notes")
    p.add_argument("--summary", action="store_true", help="print the Markdown summary when done (needs -o)")
    p.set_defaults(func=cmd_download)

    p = sub.add_parser("ota", parents=[parent], help="flash firmware over the link (BLE) or HTTP (WiFi)")
    p.add_argument("firmware", help="firmware .bin")
    p.add_argument("--wait", type=float, default=0.0, metavar="S", help="wait up to S seconds for the robot to return")
    p.set_defaults(func=cmd_ota)


def cmd_ports(args: argparse.Namespace) -> int:
    ports = list_ports(all_ports=args.all)
    emit(args, [p.to_dict() for p in ports],
         lambda d: "\n".join(f"{p['device']}\t{p['chip'] or '-'}\t{p['description']}" for p in d) or "no ports found")
    return 0


def cmd_bridge(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        if args.op == "status":
            st = robot.bridge_status()
            emit(args, st.to_dict(), lambda d: "\n".join(f"{k}: {v}" for k, v in d.items()))
        elif args.op == "scan":
            found = robot.bridge_scan()
            emit(args, found, lambda d: "\n".join(f"{r['name']}\t{r['addr']}\t{r['rssi']} dBm" for r in d) or "none")
        elif args.op == "connect":
            st = robot.bridge_connect(args.name or "", timeout=max(args.timeout, 15.0))
            data = st.to_dict() if st else {}
            emit(args, data, lambda d: f"bridge connected to {d.get('robot_name')} ({d.get('addr')}), "
                                       f"MTU {d.get('mtu')}, RSSI {d.get('rssi')} dBm")
        else:
            robot.bridge_disconnect()
            emit(args, {"ok": True}, "bridge disconnected")
    return 0


def cmd_info(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        info = robot.info().to_dict()
        info["via"] = robot.via
        info["host_schema_hash"] = robot.schema.hash_hex
        emit(args, info, lambda d: "\n".join(f"{k}: {v}" for k, v in d.items()))
    return 0


def cmd_ping(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        rtts = []
        for _ in range(max(1, args.count)):
            rtts.append(robot.ping() * 1000)
            time.sleep(0.05)
        data = {"count": len(rtts), "min_ms": min(rtts), "avg_ms": sum(rtts) / len(rtts), "max_ms": max(rtts)}
        emit(args, data, lambda d: f"{d['count']} pings: min {d['min_ms']:.1f} / avg {d['avg_ms']:.1f} / "
                                   f"max {d['max_ms']:.1f} ms")
    return 0


def _param_line(p: dict[str, Any]) -> str:
    flags = ",".join(p["flags"])
    return f"{p['name']:<22} {p['value']:>10g} {p['unit']:<6} [{p['min']:g} .. {p['max']:g}] def {p['default']:g} {flags}"


def cmd_param(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        if args.op == "list":
            ps = [p.to_dict() for p in robot.params() if p.name.startswith(args.name or "")]
            emit(args, ps, lambda d: "\n".join(_param_line(p) for p in d))
        elif args.op == "get":
            if not args.name:
                raise SystemExit("param get needs a name")
            emit(args, robot.param(args.name).to_dict(), _param_line)
        elif args.op == "set":
            if not args.name or args.value is None:
                raise SystemExit("param set needs NAME VALUE")
            p = robot.set_param(args.name, args.value).to_dict()
            emit(args, p, lambda d: _param_line(d) + ("" if d["value"] == args.value else "  (clamped)"))
        else:
            robot.store_params(args.op)
            emit(args, {"ok": True, "op": args.op}, f"params: {args.op} done")
    return 0


def cmd_action(args: argparse.Namespace) -> int:
    act = parse_action(args.name)
    with connect(args) as robot:
        if args.hold > 0:
            with robot.lease():
                value = robot.action(act, args.arg0, args.arg1)
                time.sleep(args.hold)
        else:
            value = robot.action(act, args.arg0, args.arg1)
        name = act.name.lower() if isinstance(act, Action) else str(act)
        emit(args, {"ok": True, "action": name, "value": value}, f"{name}: ok")
    return 0


def cmd_simple_action(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        robot.action(args.action_id)
        emit(args, {"ok": True, "action": Action(args.action_id).name.lower()}, f"{Action(args.action_id).name.lower()}: ok")
    return 0


def cmd_mark(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        value = robot.mark(args.text, args.code)
        emit(args, {"ok": True, "value": value}, "marked")
    return 0


def cmd_events(args: argparse.Namespace) -> int:
    with connect(args) as robot:
        evs = robot.events(args.since)
        emit(args, evs, lambda d: "\n".join(dumps(e) for e in d))
    return 0


def cmd_stream(args: argparse.Namespace) -> int:
    if args.summary and not args.output:
        raise SystemExit("--summary needs -o")
    with connect(args) as robot:
        n = 0
        last_report = time.monotonic()
        t0 = last_report
        gen = robot.stream(args.seconds, divider=args.divider, logs=args.logs, record=args.output,
                           notes=args.notes, include_status=args.status)
        try:
            with contextlib.closing(gen):
                for rec in gen:
                    if args.output:
                        if rec["type"] == "sample":
                            n += 1
                            now = time.monotonic()
                            if now - last_report >= 1.0:
                                last_report = now
                                print(f"{now - t0:6.1f} s  {n} samples  mode={rec.get('mode')} "
                                      f"pitch_rad={rec.get('pitch_rad')}", file=sys.stderr, flush=True)
                    else:
                        print(dumps(rec), flush=False)
        except KeyboardInterrupt:
            pass
        sys.stdout.flush()
    if args.output:
        print(f"wrote {args.output}", file=sys.stderr)
        if args.summary:
            print(summarize_file(args.output))
    return 0


def cmd_download(args: argparse.Namespace) -> int:
    if args.summary and not args.output:
        raise SystemExit("--summary needs -o")
    with connect(args) as robot:
        if args.output:
            samples = robot.download(args.output, from_seq=args.from_seq, max_count=args.max, notes=args.notes,
                                     progress=progress_printer("download"))
            seqs = (samples[0]["seq"], samples[-1]["seq"]) if samples else (None, None)
            emit(args, {"output": args.output, "samples": len(samples), "first_seq": seqs[0], "last_seq": seqs[1]},
                 f"wrote {args.output}: {len(samples)} samples (seq {seqs[0]}..{seqs[1]})")
            if args.summary:
                print(summarize_file(args.output))
        else:
            for s in robot.download(from_seq=args.from_seq, max_count=args.max):
                print(dumps(s))
    return 0


def cmd_ota(args: argparse.Namespace) -> int:
    path = Path(args.firmware)
    if not path.is_file():
        raise SystemExit(f"firmware not found: {path}")
    size = path.stat().st_size
    print(f"OTA {path.name} ({size} bytes) via {args.via}" + (f" to {args.host}" if args.via == "wifi" else ""),
          file=sys.stderr, flush=True)
    with connect(args) as robot:
        result = robot.ota(path, progress_printer("OTA"), wait=args.wait)
    emit(args, result, lambda d: f"OTA complete: {d['size']} bytes, sha256 {d['sha256'][:16]}..., robot rebooting"
         + (f"; now running {d['fw_version']}" if d.get("fw_version") else ""))
    return 0

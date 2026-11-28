#!/usr/bin/env python3
"""Sweep one parameter: one balance trial per value, then a results table.

    PYTHONPATH=tools python3 tools/examples/param_sweep.py nd.kp 0.5 1 2 4 --sim --seconds 8
    PYTHONPATH=tools python3 tools/examples/param_sweep.py nd.kd 1.0 1.5 2.0 --via ble --seconds 12 --set nd.kp=1.2

Every trial is recorded to telemetry/runs/ (see balance_trial.py); params are
restored at the end. The Markdown table goes to stdout, so an agent can paste it
into its notes; ``--json`` prints one JSON object per trial instead.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from balance_trial import RUNS, add_connection_args, connect, default_path, parse_overrides, run_trial  # noqa: E402

COLUMNS = ("balanced_s", "bal_err_rms_rad", "bal_err_max_abs_rad", "engaged", "lost", "time_to_engage_s",
           "peak_abs_tau_nm", "gaps")


def fmt(v: object) -> str:
    if v is None:
        return "-"
    return f"{v:g}" if isinstance(v, float) else str(v)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("param", help="param name, e.g. nd.kp")
    ap.add_argument("values", nargs="+", type=float)
    add_connection_args(ap)
    ap.add_argument("--seconds", type=float, default=10.0, help="balance duration per trial (wall clock)")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="fixed overrides for every trial")
    ap.add_argument("--pause", type=float, default=2.0, help="rest between trials (s)")
    ap.add_argument("--out-dir", type=Path, default=RUNS, help="where trial JSONL files go (default telemetry/runs)")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    fixed = parse_overrides(args.set)
    rows = []
    with connect(args) as robot:
        original = {name: robot.param(name).value for name in (args.param, *fixed)}
        try:
            for i, value in enumerate(args.values):
                if i:
                    time.sleep(args.pause)
                label = ("sim_" if robot.via == "sim" else "") + f"sweep_{args.param.split('.')[-1]}{value:g}"
                print(f"[{i + 1}/{len(args.values)}] {args.param}={value:g}", file=sys.stderr)
                res = run_trial(robot, args.seconds, {**fixed, args.param: value}, default_path(label, args.out_dir),
                                label=label, restore=False)
                row = {"value": res["params"][args.param], "path": res["path"], **res["metrics"]}
                rows.append(row)
                if args.json:
                    print(json.dumps(row), flush=True)
        finally:
            for name, v in original.items():
                robot.set_param(name, v)
    if not args.json:
        print(f"| {args.param} | " + " | ".join(COLUMNS) + " | file |")
        print("|" + "---|" * (len(COLUMNS) + 2))
        for r in rows:
            print(f"| {fmt(r['value'])} | " + " | ".join(fmt(r[c]) for c in COLUMNS) + f" | {Path(r['path']).name} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())

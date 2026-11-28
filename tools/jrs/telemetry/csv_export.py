"""JSONL run -> CSV (samples only; flags expanded to ``flag_<name>`` 0/1 columns; enums as names)."""

from __future__ import annotations

import csv
from typing import IO, Any

from ..schema import Schema, default_schema
from .jsonl import Run

SKIP = {"type", "flags"}


def csv_columns(run: Run, schema: Schema | None = None) -> tuple[list[str], list[str]]:
    """``(value_columns, flag_names)`` for the samples in ``run``."""
    schema = schema or default_schema()
    known_flags = set(schema.flags.values())
    present: dict[str, None] = {}
    has_flags = False
    extra_flags: dict[str, None] = {}
    for s in run.samples:
        for k, v in s.items():
            if k == "flags":
                has_flags = True
                for f in v or ():
                    if f not in known_flags:
                        extra_flags[f] = None
            elif k not in SKIP:
                present.setdefault(k, None)
    ordered = [n for n in schema.field_names if n in present]
    ordered += [k for k in present if k not in ordered]
    flags = ([schema.flags[b] for b in sorted(schema.flags)] + list(extra_flags)) if has_flags else []
    return ordered, flags


def write_csv(run: Run, out: IO[str], schema: Schema | None = None) -> int:
    """Write samples as CSV; returns the number of rows. Missing values are empty cells."""
    cols, flags = csv_columns(run, schema)
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(cols + [f"flag_{f}" for f in flags])
    n = 0
    for s in run.samples:
        row: list[Any] = ["" if s.get(c) is None else s[c] for c in cols]
        row = [("true" if v else "false") if isinstance(v, bool) else v for v in row]
        if flags:
            have = s.get("flags")
            if have is None:
                row += [""] * len(flags)
            else:
                set_ = set(have)
                row += [1 if f in set_ else 0 for f in flags]
        writer.writerow(row)
        n += 1
    return n

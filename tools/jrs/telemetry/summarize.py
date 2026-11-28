"""Compact Markdown digest of a JSONL run -- the intended first read for an LLM.

Reports duration, gaps, the mode timeline, per-mode statistics, temperatures,
events and faults in a few hundred tokens. Read the JSONL itself only for the
window you care about (``Run.window(t0_ms, t1_ms)``).
"""

from __future__ import annotations

import math
import os
from collections import Counter
from pathlib import Path
from typing import Any, Iterable, Sequence

from .jsonl import Run

FAULT_EVENTS = ("estop", "lease_timeout", "link_disconnect", "motor_fault", "tip_timeout", "balance_lost")


def _num(v: Any) -> float | None:
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def _vals(samples: Iterable[dict[str, Any]], key: str) -> list[float]:
    out = []
    for s in samples:
        v = _num(s.get(key))
        if v is not None:
            out.append(v)
    return out


def _f3(x: float) -> str:
    s = f"{x:.3f}"
    return "0.000" if s == "-0.000" else s


def _stats(v: Sequence[float]) -> str:
    if not v:
        return "-"
    mean = sum(v) / len(v)
    rms = math.sqrt(sum(x * x for x in v) / len(v))
    return f"{_f3(mean)} / {_f3(rms)} / {_f3(min(v))} / {_f3(max(v))}"


def _rms(v: Sequence[float]) -> str:
    return _f3(math.sqrt(sum(x * x for x in v) / len(v))) if v else "-"


def _pair(a: str, b: str) -> str:
    return "-" if a == "-" and b == "-" else f"{a} / {b}"


def _segments(samples: list[dict[str, Any]], t_end: int) -> list[tuple[str, int, int, int]]:
    """``[(mode, start_ms, end_ms, n_samples)]`` from consecutive samples with the same mode."""
    segs: list[list[Any]] = []
    for s in samples:
        mode = s.get("mode")
        t = s.get("t_ms")
        if mode is None or not isinstance(t, int):
            continue
        if segs and segs[-1][0] == mode:
            segs[-1][3] += 1
        else:
            if segs:
                segs[-1][2] = t
            segs.append([str(mode), t, t, 1])
    if segs:
        segs[-1][2] = max(segs[-1][1], t_end)
    return [tuple(x) for x in segs]  # type: ignore[misc]


def _event_segments(
    events: list[dict[str, Any]], samples: list[dict[str, Any]], t_start: int, t_end: int
) -> list[tuple[str, int, int, int]]:
    """Timeline from ``mode_change`` events (exact transition times); [] if there are none."""
    mc = sorted((e for e in events if e.get("name") == "mode_change" and isinstance(e.get("t_ms"), int) and e.get("new")),
                key=lambda e: e["t_ms"])
    if not mc:
        return []
    bounds: list[tuple[str, int]] = []
    first = mc[0].get("old")
    if first is not None and mc[0]["t_ms"] > t_start:
        bounds.append((str(first), t_start))
    for e in mc:
        if bounds and bounds[-1][1] == e["t_ms"]:
            bounds[-1] = (str(e["new"]), e["t_ms"])
        else:
            bounds.append((str(e["new"]), e["t_ms"]))
    segs = []
    for i, (mode, start) in enumerate(bounds):
        end = bounds[i + 1][1] if i + 1 < len(bounds) else max(start, t_end)
        n = sum(1 for s in samples if isinstance(s.get("t_ms"), int) and start <= s["t_ms"] < end)
        segs.append((mode, start, end, n))
    return segs


def _event_detail(e: dict[str, Any]) -> str:
    name = e.get("name", "?")
    if name == "mode_change":
        return f"{e.get('old')}->{e.get('new')}"
    if name in ("balance_engaged", "balance_lost", "tip_timeout") and _num(e.get("a")) is not None:
        return f"pitch_rad={float(e['a']):.3f}"
    if name == "param_set":
        return f"{e.get('text', e.get('a'))}={e.get('b')}"
    if name == "mark":
        return repr(e.get("text", ""))
    if name == "action" and _num(e.get("a")) is not None:
        from ..protocol import Action

        try:
            return Action(int(e["a"])).name.lower()
        except ValueError:
            return str(e["a"])
    if name in ("motor_init", "motor_fault") and _num(e.get("a")) is not None:
        return f"can_id={int(e['a'])}" + (f" bits=0x{int(e['b']):02X}" if name == "motor_fault" else "")
    return e.get("text", "") or ""


def _collapse(items: list[str]) -> list[str]:
    """``["a", "a", "b"]`` -> ``["a x2", "b"]`` (order kept)."""
    counts = Counter(items)
    out, seen = [], set()
    for it in items:
        if it not in seen:
            seen.add(it)
            out.append(it if counts[it] == 1 else f"{it} x{counts[it]}")
    return out


KEY_PARAMS = ("nd.kp", "nd.ki", "nd.kd")


def summarize(run: Run, title: str | None = None, max_segments: int = 16, max_events: int = 24) -> str:
    """Markdown summary of ``run``."""
    h = run.header
    samples = run.samples
    lines: list[str] = []
    w = lines.append
    name = title or (Path(run.path).name if run.path else "run")
    w(f"# Run summary: {name}")
    robot = h.get("robot") or {}
    meta = [f"source={h.get('source', '?')}"]
    if robot.get("name"):
        meta.append(f"robot={robot['name']}")
    if robot.get("fw_version"):
        meta.append(f"fw={robot['fw_version']}")
    meta.append(f"schema={h.get('schema_hash', '?')}")
    if h.get("created_utc"):
        meta.append(f"created={h['created_utc']}")
    w(" ".join(meta))
    if h.get("notes"):
        notes = str(h["notes"])
        w(f"notes: {notes if len(notes) <= 240 else notes[:237] + '...'}")

    times = [r["t_ms"] for r in (*samples, *run.events, *run.logs) if isinstance(r.get("t_ms"), int)]
    t0 = min(times) if times else 0
    t1 = max(times) if times else 0
    partial = any(s.get("partial") for s in samples)
    rate = h.get("sample_rate_hz")
    seqs = [s["seq"] for s in samples if isinstance(s.get("seq"), int)]
    gaps = run.gaps()
    w("")
    desc = f"- Duration {(t1 - t0) / 1000:.2f} s (t_ms {t0}-{t1}), {len(samples)} samples"
    if partial:
        desc += " (partial, legacy log lines)"
    elif rate:
        desc += f" @ {rate:g} Hz"
    if seqs:
        desc += f", seq {seqs[0]}-{seqs[-1]}"
    w(desc)
    if seqs:
        dropped = sum(g.missing or 0 for g in gaps)
        gap_line = f"- Gaps: {len(gaps)} ({dropped} samples missing)"
    else:
        gap_line = f"- Gaps (>= 1 s without samples): {len(gaps)}"
    if gaps:
        gap_line += "; " + "; ".join(g.describe(t0) for g in gaps[:4]) + ("; ..." if len(gaps) > 4 else "")
    w(gap_line)
    params = h.get("params") or {}
    if params:
        changed = h.get("params_changed") or {}
        shown = {k: params[k] for k in KEY_PARAMS if k in params}
        shown.update(changed)
        if not shown:
            shown = dict(list(params.items())[:8])
        text = " ".join(f"{k}={v:g}" if isinstance(v, (int, float)) else f"{k}={v}" for k, v in shown.items())
        note = f"; non-default: {', '.join(changed)}" if changed else "; others at defaults" if "params_changed" in h else ""
        w(f"- Params: {text}{note} ({len(params)} in header)")
    w("- t_s below is seconds from the first record.")

    # ---- mode timeline -------------------------------------------------------------
    segs = _event_segments(run.events, samples, t0, t1) or _segments(samples, t1)
    if segs:
        w("")
        w(f"## Mode timeline ({len(segs)} segments)")
        parts = [f"{(s - t0) / 1000:.2f} {m} ({(e - s) / 1000:.2f}s)" for m, s, e, _ in segs]
        if len(parts) > max_segments:
            keep_head = max_segments - 5
            parts = parts[:keep_head] + [f"... {len(parts) - max_segments} more ..."] + parts[-5:]
        w(" -> ".join(parts))

        # ---- per-mode stats ------------------------------------------------------------
        by_mode: dict[str, list[dict[str, Any]]] = {}
        dur: Counter[str] = Counter()
        count: Counter[str] = Counter()
        for m, s, e, _ in segs:
            dur[m] += e - s
            count[m] += 1
        for s in samples:
            if s.get("mode") is not None:
                by_mode.setdefault(str(s["mode"]), []).append(s)
        w("")
        w("## Per-mode stats (mean / rms / min / max)")
        w("| mode | segs | time_s | n | pitch_rad | bal_err_rad | arm_trk_rms_rad L/R | peak_abs_tau_nm L/R | drive_abs_mean L/R |")
        w("|---|---|---|---|---|---|---|---|---|")
        for m in sorted(by_mode, key=lambda k: -dur[k]):
            ss = by_mode[m]
            bal = _vals((x for x in ss if m == "nd_balancing" or x.get("bal_err_rad")), "bal_err_rad")
            trk = []
            for side in ("l", "r"):
                errs = [
                    float(x[f"arm_{side}_tgt_rad"]) - float(x[f"arm_{side}_pos_rad"])
                    for x in ss
                    if _num(x.get(f"arm_{side}_tgt_rad")) is not None and _num(x.get(f"arm_{side}_pos_rad")) is not None
                ]
                trk.append(_rms(errs))
            tau = [f"{max(abs(v) for v in vs):.2f}" if vs else "-" for vs in
                   (_vals(ss, "arm_l_tau_nm"), _vals(ss, "arm_r_tau_nm"))]
            drv = [f"{sum(abs(v) for v in vs) / len(vs):.2f}" if vs else "-" for vs in
                   (_vals(ss, "drive_l"), _vals(ss, "drive_r"))]
            w(f"| {m} | {count[m]} | {dur[m] / 1000:.2f} | {len(ss)} | {_stats(_vals(ss, 'pitch_rad'))} | "
              f"{_stats(bal)} | {_pair(*trk)} | {_pair(*tau)} | {_pair(*drv)} |")

    # ---- thermal / power / timing ---------------------------------------------------------
    extra = []
    for side in ("l", "r"):
        t = _vals(samples, f"arm_{side}_temp_c")
        if t:
            extra.append(f"arm_{side}_temp_c {t[0]:.0f}->{t[-1]:.0f} (max {max(t):.0f})")
    vb = [v for v in _vals(samples, "vbus_v") if v > 0]
    if vb:
        extra.append(f"vbus_v {vb[0]:.2f}->{vb[-1]:.2f} (min {min(vb):.2f})")
    lm = sorted(_vals(samples, "loop_max_us"))
    if lm:
        extra.append(f"loop_max_us p50 {lm[len(lm) // 2]:.0f} max {lm[-1]:.0f}")
    if extra:
        w("")
        w("## Thermal, power, timing")
        w("; ".join(extra))

    # ---- events ------------------------------------------------------------------------------
    if run.events:
        w("")
        w(f"## Events ({len(run.events)})")
        groups: list[tuple[Any, list[str]]] = []
        ordered = sorted(run.events, key=lambda e: e.get("t_ms") if isinstance(e.get("t_ms"), int) else 0)
        for e in ordered:
            detail = _event_detail(e)
            name = "mode" if e.get("name") == "mode_change" else str(e.get("name"))
            item = name + (f" {detail}" if detail else "")
            t = e.get("t_ms")
            if groups and groups[-1][0] == t:
                groups[-1][1].append(item)
            else:
                groups.append((t, [item]))
        groups = [(t, _collapse(items)) for t, items in groups]
        shown = groups if len(groups) <= max_events else groups[: max_events - 4] + groups[-4:]
        for i, (t, items) in enumerate(shown):
            if len(groups) > max_events and i == max_events - 4:
                w(f"- ... {len(groups) - max_events} more ...")
            ts = f"{(t - t0) / 1000:.2f}" if isinstance(t, int) else "?"
            w(f"- {ts} " + "; ".join(items))

    # ---- faults ---------------------------------------------------------------------------------
    faults = []
    names = Counter(str(e.get("name")) for e in run.events)
    for n in FAULT_EVENTS:
        if names.get(n):
            faults.append(f"{n} x{names[n]}")
    for side in ("l", "r"):
        bits = [int(v) for v in _vals(samples, f"arm_{side}_fault") if v]
        if bits:
            ored = 0
            for b in bits:
                ored |= b
            faults.append(f"arm_{side}_fault bits 0x{ored:02X} in {len(bits)} samples")
    flag_counts: Counter[str] = Counter()
    for s in samples:
        for f in s.get("flags") or ():
            if f in ("estop", "arm_l_stale", "arm_r_stale"):
                flag_counts[f] += 1
    faults += [f"flag {k} in {v} samples" for k, v in flag_counts.items()]
    bad_logs = [lg for lg in run.logs if str(lg.get("level", "")).upper() in ("WARN", "ERROR")]
    if bad_logs:
        faults.append(f"{len(bad_logs)} WARN/ERROR log lines, first: [{bad_logs[0].get('tag')}] {bad_logs[0].get('text')}")
    w("")
    w("## Faults / warnings")
    w("- " + ("; ".join(faults) if faults else "none"))

    if run.logs:
        tags = Counter(str(lg.get("tag") or "-") for lg in run.logs)
        w("")
        w(f"## Logs: {len(run.logs)} lines (" + ", ".join(f"{k} {v}" for k, v in tags.most_common(6)) + ")")
    return "\n".join(lines) + "\n"


def summarize_file(path: str | os.PathLike[str], **kw: Any) -> str:
    return summarize(Run.load(path), **kw)

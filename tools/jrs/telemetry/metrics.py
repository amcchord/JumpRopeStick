"""Scalar metrics of a run, for comparing closed-loop trials (e.g. parameter sweeps)."""

from __future__ import annotations

import math
from typing import Any

from .jsonl import Run


def run_metrics(run: Run) -> dict[str, Any]:
    """Headline numbers: time balanced, balance error, losses, peak torque, gaps.

    ``balanced_s`` comes from the mode timeline (mode_change events, else sample modes);
    ``bal_err_rms_rad`` is over samples in ``nd_balancing``.
    """
    samples = run.samples
    bal = [s for s in samples if s.get("mode") == "nd_balancing"]
    errs = [float(s["bal_err_rad"]) for s in bal if isinstance(s.get("bal_err_rad"), (int, float))]
    period_ms = 1000.0 / float(run.header.get("sample_rate_hz") or 100)
    balanced_s = len(bal) * period_ms / 1000.0 if not any(s.get("partial") for s in samples) else None
    names = [e.get("name") for e in run.events]
    taus = [abs(float(s[k])) for s in samples for k in ("arm_l_tau_nm", "arm_r_tau_nm")
            if isinstance(s.get(k), (int, float))]
    t = [s["t_ms"] for s in samples if isinstance(s.get("t_ms"), int)]
    first_engaged = next((e["t_ms"] for e in run.events if e.get("name") == "balance_engaged"), None)
    return {
        "samples": len(samples),
        "duration_s": round((t[-1] - t[0]) / 1000.0, 3) if t else 0.0,
        "balanced_s": None if balanced_s is None else round(balanced_s, 2),
        "bal_err_rms_rad": round(math.sqrt(sum(e * e for e in errs) / len(errs)), 4) if errs else None,
        "bal_err_max_abs_rad": round(max(abs(e) for e in errs), 4) if errs else None,
        "engaged": names.count("balance_engaged"),
        "lost": names.count("balance_lost"),
        "tip_timeouts": names.count("tip_timeout"),
        "time_to_engage_s": round((first_engaged - t[0]) / 1000.0, 2) if first_engaged and t else None,
        "peak_abs_tau_nm": round(max(taus), 2) if taus else None,
        "gaps": len(run.gaps()),
    }

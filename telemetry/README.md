# Telemetry datasets

Standardized robot telemetry, one JSONL run per file. The format (record types,
field names, units, sign conventions, enums and flags) is defined in
[docs/telemetry.md](../docs/telemetry.md); the sample layout is
[shared/telemetry_schema.json](../shared/telemetry_schema.json). This file only
covers where data lives and how to produce and read it.

## Layout

```text
telemetry/
├── legacy/                                   pre-protocol log captures, converted
│   ├── 2026-02-07_nose_down_balance.raw.log      original web-log capture (was docs/balance.log)
│   ├── 2026-02-07_nose_down_balance.jsonl        converted run (partial samples, events, logs)
│   └── 2026-02-07_nose_down_balance.summary.md   `jrs telemetry summarize` output
└── runs/                                     new captures from the robot (or the simulator)
    └── YYYY-MM-DD_HHMM_<topic>.jsonl[.gz]        + optional <same name>.summary.md
```

Naming for `runs/`: local start time, then a short topic slug with the
parameters that matter, e.g. `2026-11-28_2104_balance_kp1.2.jsonl`,
`2026-11-28_2130_sweep_kd2.jsonl`. Simulator runs start their topic with `sim_`
(the examples do this automatically) and normally should not be committed.
A full-rate run is about 0.8 kB per sample (~5 MB per minute); commit large runs
gzipped (`gzip -k file.jsonl`); every `jrs` reader accepts `*.jsonl.gz`. Commit
runs that are evidence for a decision, together with their summary.

## Capturing

All commands run from the repo root with `PYTHONPATH=tools` (or use
`~/.platformio/penv/bin/python`, which ships pyserial for `--via ble`).

```bash
python3 -m jrs stream --via ble --seconds 30 --logs \
    -o telemetry/runs/$(date +%Y-%m-%d_%H%M)_balance_kp1.2.jsonl --notes "kp=1.2 on carpet" --summary
python3 -m jrs download --via wifi --host 192.168.1.42 \
    -o telemetry/runs/$(date +%Y-%m-%d_%H%M)_last60s.jsonl          # robot's ~60 s ring buffer
python3 tools/examples/balance_trial.py --via ble --seconds 15 --set nd.kp=1.2   # scripted trial
python3 tools/examples/param_sweep.py nd.kp 0.8 1.0 1.2 1.5 --via ble --seconds 12
```

Add `--via sim` (CLI) or `--sim` (examples) to try any of this without hardware.
Every capture's header records the robot firmware, schema hash, notes, and a
snapshot of all runtime params (`params`, plus `params_changed` for values that
differ from the firmware defaults).

## Reading a run (people and LLM agents)

1. **Summary first.** `python3 -m jrs telemetry summarize <run.jsonl>` prints a
   few hundred tokens of Markdown: duration, gaps, mode timeline, per-mode
   pitch / balance-error / arm-tracking / torque / drive stats, temperatures,
   events and faults. Committed runs keep it next to the data as `*.summary.md`.
2. **Then slice.** Pick the window you care about from the timeline (times are
   seconds from the first record) and read only those records, e.g.
   `jrs.telemetry.Run.load(path).window(t0_ms, t1_ms)` in Python, or the
   matching lines of the JSONL. Events (`mode_change`, `balance_lost`, `mark`, ...)
   are the best anchors.
3. **Tables.** `python3 -m jrs telemetry to-csv <run.jsonl>` writes samples as CSV
   (flags become `flag_<name>` 0/1 columns, enums stay names) for spreadsheets/pandas.
4. **Compare trials** with `jrs.telemetry.metrics.run_metrics(Run.load(path))`
   (time balanced, `bal_err` RMS, losses, peak torque, gaps).

Reminders from the conventions: angles are radians unless the name ends in
`_deg`; pitch 0 is level and -pi/2 (-1.5708) is nose straight down (the balance
setpoint); arm values are in "target space" (right arm sign-flipped); `seq`
jumps mean dropped samples.

## Legacy captures

`legacy/` holds telemetry from before the link protocol existed, when the robot
printed periodic log lines. The converter keeps every line: IMU, `NoseDown BAL:`
and `Drive PPM` lines become `partial` samples (standard names, degrees converted
to radians, legacy-only fields `bal_nom_l_rad`, `bal_nom_r_rad`, `bal_sens`,
`ppm_l_us`, `ppm_r_us`); NoseDown/SelfRight state-machine lines become
`mode_change` events (plus `balance_engaged` / `balance_lost` / `tip_timeout`);
everything else becomes `log` records. Duplicate lines from overlapping web-log
captures are removed and records are sorted by time. Sample `mode` is inferred
from the state-machine lines. Legacy samples have no `seq`, so gaps are reported
as pauses of 1 s or more.

`2026-02-07_nose_down_balance`: 3036 lines in, 2691 duplicates removed ->
211 samples, 21 events, 123 log records covering 42 s, with five
engage / lose-balance cycles.

Regenerate (byte-identical, also checked by `tools/run_tests.sh`):

```bash
PYTHONPATH=tools python3 -m jrs telemetry convert-legacy \
    telemetry/legacy/2026-02-07_nose_down_balance.raw.log --summary --created-utc 2026-11-28T00:00:00Z
```

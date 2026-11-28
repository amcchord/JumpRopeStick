# Telemetry Format

Telemetry has one schema and two representations:

| Representation | Where | Purpose |
|----------------|-------|---------|
| **Binary sample** (130 bytes, packed LE) | robot ring buffer, BLE `TELEM`/`DUMP_DATA`, WiFi `GET /api/telemetry` | compact, fixed-rate, cheap to record |
| **JSONL run file** (`*.jsonl`) | host disk, `telemetry/` | canonical archive format; easy for people, scripts and LLMs |

The schema lives in [`shared/telemetry_schema.json`](../shared/telemetry_schema.json).
It generates the C++ struct (`jrs/telemetry_schema.h`, via
`tools/codegen/gen_telemetry_schema.py`) and is read directly by the Python
tools, so a field added in one place appears everywhere. Each schema has a
32-bit hash (`SCHEMA_HASH`, FNV-1a of the canonical JSON) that the robot
reports in `INFO`; host tools refuse to decode samples whose hash they do not
know and fetch the schema from the robot instead.

## Conventions

* **Units are in the field name**: `pitch_rad`, `pitch_rate_rad_s`,
  `accel_x_g`, `gyro_z_dps`, `arm_l_pos_rad`, `arm_l_tau_nm`, `vbus_v`,
  `t_ms`. Unitless fields have no suffix (`drive_l` is −1..1).
* **Angles are radians** unless the name ends in `_deg`.
* **Pitch**: 0 = level, negative = nose down, −π/2 (−1.5708) = nose straight down
  (the nose-down balance setpoint), +π/2 = nose up.
* **Arm "target space"**: the right motor is mounted mirrored, so firmware
  negates it. All `arm_*` fields are in target space, where a symmetric pose
  reads the same on both arms. Reference poses: Front (0, 0), Up (−1.79, −1.79),
  Back (−3.54, −3.54), Stand-on-arms (0.65, −4.25), Down (1.37, −1.37).
* **Time**: `t_ms` is robot uptime. `seq` increases by 1 per 100 Hz control
  tick; a jump in `seq` means samples were dropped (never re-ordered).
* Enums (`mode`, `input`) are integers on the wire and **names** in JSONL.
  `flags` is a bitfield on the wire and a **list of names** in JSONL.

## JSONL run files

One JSON object per line. The first line is always a `header`.

```json
{"type":"header","format":"jrs-telemetry","version":1,"schema_hash":"6B2C7583","source":"ble","created_utc":"2026-11-28T21:04:00Z","robot":{"fw_version":"v0.3.0-12-gabc123","name":"JRS-1A2B"},"sample_rate_hz":100,"fields":{"pitch_rad":{"unit":"rad","desc":"Pitch estimate..."}},"notes":"trial 7: nd.kp=1.2"}
{"type":"sample","seq":1200,"t_ms":12001,"mode":"nd_balancing","input":"link","flags":["gamepad_connected","link_connected","link_control","arm_l_enabled","arm_r_enabled","can_ok"],"pitch_rad":-1.5612,"pitch_rate_rad_s":0.0841,"bal_err_rad":-0.0096,"arm_l_tgt_rad":-5.3,"arm_l_pos_rad":-5.2981}
{"type":"event","index":42,"t_ms":12010,"name":"mode_change","a":21,"b":22,"old":"nd_tipping","new":"nd_balancing"}
{"type":"log","t_ms":12011,"level":"INFO","tag":"NoseDown","text":"Pitch 61.2 deg confirmed -- PID engaged"}
{"type":"footer","samples":6000,"first_seq":1200,"last_seq":7199,"gaps":0,"dropped":0}
```

Record types:

| `type` | Fields |
|--------|--------|
| `header` | `format`, `version` (schema_version), `schema_hash` (hex), `source` (`ble`, `wifi`, `legacy-log`, `sim`), `created_utc`, `robot` (INFO fields when known), `sample_rate_hz`, `fields` (name → unit/desc), optional `notes`, `params` (name → value snapshot at start, when known) |
| `sample` | every schema field; floats rounded to 4 decimals. Legacy conversions may contain only a subset and set `"partial": true`. |
| `event` | `index`, `t_ms`, `name` (from schema `events`), `a`, `b`, optional `text`; `mode_change` adds `old`/`new` names |
| `log` | `t_ms`, `level`, `tag`, `text` |
| `footer` | `samples`, `first_seq`, `last_seq`, `gaps`, `dropped` |

Readers must ignore unknown keys and unknown record types.

## Host tools

```bash
jrs stream    --via ble  --seconds 20 -o runs/trial7.jsonl   # live record
jrs download  --via wifi --host 192.168.1.42 -o runs/last60s.jsonl
jrs telemetry summarize runs/trial7.jsonl     # Markdown digest: modes, stats, events
jrs telemetry to-csv    runs/trial7.jsonl     # samples only, flags expanded to 0/1 columns
jrs telemetry convert-legacy telemetry/legacy/2026-02-07_nose_down_balance.raw.log -o out.jsonl
```

`summarize` is the intended first read for an LLM: it reports duration, gaps,
the mode timeline, per-mode statistics (pitch error RMS, arm tracking error,
torque peaks, drive usage) and the event list, in a few hundred tokens.
Read the full JSONL only for the window you care about.

## Legacy logs

Before this format existed, telemetry was printed as log lines (see
`telemetry/legacy/`, e.g. `2026-02-07_nose_down_balance.raw.log`). `convert-legacy` parses them into the same JSONL:
`IMU`, `NoseDown BAL:` and `Drive PPM` lines become `partial` samples with
standard field names (degrees converted to radians), state-machine messages
become `mode_change` events, and everything else becomes `log` records.
Duplicate lines from overlapping web-log captures are removed and records are
sorted by `t_ms`.

Legacy-only fields (not in the live schema) keep descriptive names:
`bal_nom_l_rad`, `bal_nom_r_rad`, `bal_sens`, `ppm_l_us`, `ppm_r_us`.

## Changing the schema

1. Edit `shared/telemetry_schema.json` (append fields; keep names unit-suffixed).
2. Run `python3 tools/codegen/gen_telemetry_schema.py` and commit the regenerated header.
3. Fill the new field in the robot's telemetry recorder.
4. Run `tools/run_tests.sh` — tests fail if the header is stale or if a sample
   no longer fits the minimum link MTU.

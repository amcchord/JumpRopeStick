# AGENTS.md — JumpRopeStick

Instructions for any agent (Claude Code, Codex, …) working in this repository.
The workspace-wide rules in `~/Development/AGENTS.md` also apply; this file is
more specific and wins inside this repo.

## What this project is

A two-wheeled robot with two RobStride arm motors, controlled by an
M5StickC Plus 2 (ESP32). Current development goals, in order:

1. Robust **nose-down balance** mode.
2. **Moving the arms while balancing**.
3. **Jumping** from balance.

Agents help by running closed-loop experiments: tune params over the BLE link,
start a trial, record telemetry, analyse it, repeat.

## Start every session

1. Read [WORKBOOK.md](WORKBOOK.md) and [docs/progress/CURRENT.md](docs/progress/CURRENT.md),
   the newest entry in [JOURNAL.md](docs/progress/JOURNAL.md), and relevant
   [DECISIONS.md](docs/progress/DECISIONS.md) entries.
2. `git status --short --branch` and `git worktree list`. Existing changes
   belong to the user unless proven otherwise.
3. The repo root is the **control/integration checkout**. Parallel task
   checkouts live in `worktrees/<task-slug>/` (gitignored) on their own
   branches — never as sibling directories of the repo.

## Layout

| Path | What |
|------|------|
| `main/` | Robot firmware (ESP-IDF `main` component, Arduino as a component). `main/core/` = portable, Arduino-free logic that is unit-tested on the host. |
| `components/` | Bluepad32, BTstack, Arduino (git submodule), console helpers. Vendored — avoid edits. |
| `bridge/` | M5Stack Core2 firmware: USB serial ⇄ BLE bridge with on-screen E-STOP. Own PlatformIO project. |
| `shared/jrs_protocol/` | Header-only wire contract shared by robot, bridge and tests. |
| `shared/telemetry_schema.json` | Telemetry sample schema — **source of truth**. |
| `tools/jrs/` | Python host package + CLI (`python -m jrs`) for control, telemetry, OTA. |
| `tools/codegen/` | Generators (telemetry header). |
| `tests/native/` | Host C++ tests (CMake). `tests/python/` Python tests (unittest). |
| `telemetry/` | Standardized telemetry runs (JSONL) and converted legacy logs. |
| `docs/` | Specs ([protocol](docs/protocol.md), [telemetry](docs/telemetry.md)), hardware notes, progress records, runbook. |

## Commands

```bash
tools/run_tests.sh                      # codegen check + native C++ + Python tests (fast, no hardware)
tools/run_tests.sh --firmware           # ...plus robot and bridge firmware builds
~/.platformio/penv/bin/pio run -e m5stickc-plus2            # robot build
~/.platformio/penv/bin/pio run -d bridge                    # bridge build
PYTHONPATH=tools python3 -m jrs --help                      # host CLI
```

Flashing, OTA, and bridge procedures: [docs/operations/RUNBOOK.md](docs/operations/RUNBOOK.md).

## Safety rules (physical hardware)

The robot has two high-torque arm motors (RS-02, 17 N·m) and drive wheels.

* **Never command motion on real hardware** (`action`, `gamepad`, `arm`,
  `drive`, balance trials, param changes that move arms) unless the user has
  said, in the current task, that the robot is set up for it. Reading
  telemetry, `info`, `ping`, and `param list` are always fine.
* Prefer a short lease and keep the bridge's on-screen **E-STOP** in reach.
  Scripts must release control (`ACT_RELEASE`) and stop streaming on exit,
  including on exceptions (use the client's lease context manager).
* OTA only when the robot is idle; the firmware enforces this, don't work
  around it. The first flash after a partition-table change must be over USB.
* Don't change motor current/speed limits or balance safety limits
  (`nd.max_arm_offset`, `nd.out_limit`, timeouts) without saying so explicitly
  in your summary.

## Change rules

* **Protocol** (`shared/jrs_protocol/`): payload sizes are pinned by
  `static_assert`. Additive changes only unless you bump `PROTOCOL_VERSION`;
  update [docs/protocol.md](docs/protocol.md) and the Python mirror
  (`tools/jrs/protocol.py`) in the same change.
* **Telemetry**: edit `shared/telemetry_schema.json`, run
  `python3 tools/codegen/gen_telemetry_schema.py`, fill the field in the robot
  recorder, run the tests. Field names carry units (`_rad`, `_g`, `_dps`, `_nm`…).
* **Params**: ids are append-only — never renumber or reuse an id. Defaults
  must match the documented tuning baseline; record tuning changes in the
  journal with the telemetry run that justified them.
* Robot control code must never block the main loop (no `delay()` in new
  code paths, no flash writes while motors are active).
* Keep `main/core/` free of Arduino/ESP-IDF headers so it stays testable;
  robot core uses `namespace jrs::robot`, bridge core `jrs::bridge`.
* Secrets: WiFi credentials live in gitignored `main/secrets.h`
  (template: `main/secrets.example.h`). Never commit credentials.

## Telemetry for agents

Save runs to `telemetry/runs/YYYY-MM-DD_HHMM_<topic>.jsonl`. Read
`python -m jrs telemetry summarize <run>` first; open the JSONL only for the
time window you need. Reference poses and sign conventions are in
[docs/telemetry.md](docs/telemetry.md).

## Records and handoff

The integration owner updates `docs/progress/CURRENT.md` and appends to
`JOURNAL.md`; parallel agents return a handoff (branch, commits, changed areas,
checks run, risks, hardware actions taken, next step) instead of editing
shared progress files. Commit messages end with the agent attribution line
your harness specifies.

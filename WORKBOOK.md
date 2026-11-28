# JumpRopeStick Workbook

Navigation page for ongoing work. A new session should be able to resume from
here without chat history.

## Quick resume

1. [Current status](docs/progress/CURRENT.md) — what is true now, next safe action.
2. Latest [journal](docs/progress/JOURNAL.md) entry.
3. [Decisions](docs/progress/DECISIONS.md) that affect the task.
4. `git status --short --branch` and `git worktree list`.
5. Procedures: [runbook](docs/operations/RUNBOOK.md).

## Goals

| Goal | Status |
|------|--------|
| Dev platform: OTA, BLE control link via Core2 bridge, standard telemetry | built, awaiting hardware bring-up |
| Robust nose-down balance | next — closed-loop tuning over the link |
| Arm motion while balancing | planned (`nd.offset_l/r`, `ACT_BALANCE_ARM_OFFSET` hooks exist) |
| Jumping from balance | planned |

## System map

```text
 host (person / script / LLM agent)
   │  python -m jrs ...   (tools/jrs)
   ├── USB serial 921600, COBS frames ──▶ M5Stack Core2 bridge (bridge/) ──BLE──┐
   └── WiFi HTTP /api/* ──────────────────────────────────────────────────────┐ │
                                                                              ▼ ▼
                                      robot: M5StickC Plus 2 (main/)
                                        CPU0: BTstack (gamepads + BLE link), drive task
                                        CPU1: control loop 100 Hz (IMU, arms, balance), telemetry ring
                                        CAN → 2× RobStride RS-02 arms; PPM → wheel ESCs
```

Specs: [protocol](docs/protocol.md) · [telemetry](docs/telemetry.md) ·
[architecture](docs/architecture.md) · [hardware](docs/hardware.md) ·
[motors](docs/robstride_motors.md) · [controllers](docs/controllers.md)

## Important commands

```bash
tools/run_tests.sh [--firmware]                        # all host checks (+ firmware builds)
~/.platformio/penv/bin/pio run -e m5stickc-plus2 -t upload   # robot over USB
~/.platformio/penv/bin/pio run -d bridge -t upload           # Core2 bridge over USB
PYTHONPATH=tools python3 -m jrs info --via ble               # talk to the robot via the bridge
PYTHONPATH=tools python3 -m jrs telemetry summarize telemetry/legacy/*.jsonl
```

## Local organization

| Path | Purpose | Versioned? |
|------|---------|-----------|
| `worktrees/<task>/` | linked checkout per parallel task | no |
| `telemetry/runs/` | captured runs (JSONL) worth keeping | yes (small) |
| `telemetry/legacy/` | converted pre-standard logs | yes |
| `build/`, `.pio/`, `bridge/.pio/` | build output | no |
| `main/secrets.h` | WiFi credentials | no |

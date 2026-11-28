# Current State

_Updated 2026-11-28._

## Objective

Bring up the new development platform on hardware: OTA, the BLE link through the Core2
bridge, and standard telemetry. Then start closed-loop work on robust nose-down
balance.

## Baseline

* Branch `claude/dev-platform` contains all platform work, merged from the three task branches.
  `tools/run_tests.sh --firmware` is green.
* Nothing has run on hardware yet. The robot still runs the old firmware
  with the old single-app partition table.

## Next safe action

1. Attach the robot by USB and flash it (RUNBOOK §4). This first flash **must** be USB. Confirm
   that gamepad control, arms, Y/B/A, Select and X behave as before.
2. Attach the Core2 and flash it (RUNBOOK §5). Confirm it connects, then confirm `jrs info`,
   `jrs ping` and the on-screen E-STOP.

## Hardware bring-up checklist

| # | Check | Pass criteria |
|---|-------|---------------|
| 1 | USB flash robot | Boot log shows `ota_0`, ring sizes, free heap > ~15 KB after init, PSRAM allocations OK, BLE advertising `JRS-XXXX` |
| 2 | Regression | Gamepad pairs and drives; arm jog/trim/presets; Y/B/A modes; Select self-right; X nose-down; web dashboard and settings (saved settings survived) |
| 3 | Bridge flash and connect | Screen goes SCANNING, then CONNECTING, then CONNECTED; MTU 517; `jrs bridge status` and `jrs info` match |
| 4 | Coexistence | With the bridge connected **and** a gamepad driving: gamepad input rate (log "BT input rate") is not worse than before; no BLE drops. If gamepad lag appears, try `CONFIG_BTDM_CTRL_AUTO_LATENCY=y` (see JOURNAL) |
| 5 | Telemetry | `jrs stream --divider 1` shows no seq gaps (STATUS `telem_dropped` stays 0); `jrs download` returns about 60 s |
| 6 | E-stop | Bridge button A and `jrs estop` both slacken the arms and neutralise the wheels; the gamepad is blocked; one `estop` event; motion gets `ESTOPPED`; after clear, arms stay slack until input |
| 7 | Lease | Kill a script while it holds the lease: within about 0.5 s the arms go slack and a `lease_timeout` event appears. A gamepad press revokes a live lease |
| 8 | WiFi OTA | `pio run -e m5stickc-plus2-ota -t upload --upload-port http://<ip>` boots the other slot and is marked valid after about 15 s |
| 9 | Rollback | Power-cycle within 15 s of booting a new image: it returns to the old slot |
| 10 | BLE OTA | `jrs ota .pio/build/m5stickc-plus2/firmware.bin` works without WiFi; note the duration |
| 11 | Balance via link | Robot set up safely: `tools/examples/balance_trial.py --via ble --seconds 10`; `bal_*` fields populated; engaged/lost events |
| 12 | Zeroing | Power-on boot auto-zeroes with the arms in front. After `jrs` REBOOT or an OTA reboot the zero is **kept** (log: "zero kept: not a power-on reset") and Front is still front |
| 13 | BLE gamepad + bridge | With a BLE gamepad connected alongside the bridge, the bridge keeps its link, ACKs and telemetry |
| 14 | OTA guard | `POST /api/ota` (or `jrs ota`) while the wheels move or a state machine runs is refused (409 / `NOT_ALLOWED`) |
| 15 | Balance rate | Compare balance feel at the new IMU-rate control with `jrs param set nd.legacy_rate 1` (old per-loop behaviour); record both runs |

## Risks and open questions

* One radio is shared by BR/EDR gamepads, Bluepad32's continuous LE scan, the
  BLE link, and WiFi. BLE throughput at divider 1 is about 13.5 KB/s. Turn WiFi off
  (`jrs param set wifi.enabled 0`) if the radio is congested.
* Flash erase during OTA stalls both CPU caches, which pauses BT and the drive task.
  OTA is refused unless the robot is idle, and the arms go slack before it starts.
* Pitch is `atan2(-ay, ax)`, which wraps at ±π. During the legacy balance attempts
  the robot repeatedly went past nose-down. The "lost balance" check catches this, but a
  wrap-safe pitch estimate (complementary filter with gyro) is a good first
  improvement for robust balance.
* The BLE link is unauthenticated (DECISIONS D10). Supervised use only.
* The balance controller now runs at the IMU rate (D11). It is the only intentional
  control-behaviour change; `nd.legacy_rate = 1` restores the old behaviour.
* Opening the bridge's serial port is expected not to reset the Core2, because the host
  tools deassert DTR and RTS. This needs confirming on hardware.

## Owners

Integration and records: the coordinator session. Hardware actions: Austin.

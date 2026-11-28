# Journal

Append-only session history, newest at the bottom.

## 2026-11-28 — Development platform: OTA, BLE link via Core2 bridge, standard telemetry

**Scope.** Clean up the project and prepare it for closed-loop development of
balance, arm motion while balancing, and jumping. Add OTA, BLE control and
telemetry through an M5Stack Core2 bridge, a standard telemetry format with
download over WiFi and BLE, and conversion of past telemetry.

**Work and branches.** The integration branch is `claude/dev-platform` in the root checkout.
Parallel worktrees were merged as follows:
* `claude/robot-firmware`: BTstack GATT link, link dispatcher, OTA with
  rollback, params registry, input arbitration with lease and e-stop, telemetry
  recorder, and a behaviour-preserving split of `sketch.cpp`.
* `claude/bridge-core2`: Core2 USB-serial ⇄ BLE bridge with status screen
  and on-screen E-STOP.
* `claude/host-tools`: `jrs` Python package and CLI, simulator, JSONL
  tooling, and legacy log conversion.

Foundation (coordinator): shared wire contract `shared/jrs_protocol`, the
telemetry schema JSON with its code generator, the native test harness, project
`AGENTS.md`, the workbook, decisions, the runbook, and the end-to-end link harness.

**Toolchain fixes (local machine).**
* The baseline didn't build: `.DS_Store` files crashed the ESP-IDF component
  manager. They were deleted.
* esptool 5.0.0-dev1 is incompatible with click 8.3, so click is pinned to 8.1.8
  in `~/.platformio/penv`.
* Installing the bridge's platform replaced the cached
  `framework-arduinoespressif32` package (3.3.8 → 3.2.1). The robot (ESP-IDF
  framework) is unaffected.

**Config changes.**
* The partition table now has two 3 MB OTA slots, otadata and a storage
  partition. NVS kept its offset.
* `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`.
* The stale generated `sdkconfig.m5stickc-plus2` was regenerated from defaults. Effective changes:
  * rollback on;
  * `BTDM_CTRL_AUTO_LATENCY` y→n (what `sdkconfig.defaults` always asked for;
    previous builds ran with y);
  * `HTTPD_WS_SUPPORT` y→n (unused).
* WiFi credentials moved to gitignored `main/secrets.h`.

**Telemetry standardization.**
* `docs/balance.log` → `telemetry/legacy/2026-02-07_nose_down_balance.{raw.log,jsonl,summary.md}`.
* 3036 lines in, 2691 duplicates removed, giving 211 partial samples, 21 events and 123 logs over 42 s.
* The legacy run engaged balance and then lost it 5 times. Pitch in the legacy log wraps at ±π while
  falling past nose-down. That is worth remembering when tuning (see CURRENT).

**Verification.**
* `tools/run_tests.sh --firmware` passes:
  * codegen check;
  * 13 native C++ suites (framing, robot core, bridge core);
  * 138 Python tests (all pass, none skipped, under PlatformIO's Python with pyserial), including 11 end-to-end tests through the **real** bridge
    router and robot link session (`tests/native/harness/link_harness.cpp`);
  * robot and bridge firmware builds.
* The e2e tests confirm the firmware param defaults equal the historic `config.h` constants,
  100 Hz gap-free streaming, lease keep-alive and timeout abort, and the e-stop latch, reject and clear.

| Image | Size |
|-------|------|
| Robot | 1.63 MB app, 52% of the 3 MB slot; static RAM 122 KB |
| Bridge | 906 KB flash, 80 KB static RAM |

**Pre-flash review.** An independent read-only review of the robot firmware
found 1 critical and 7 major issues, all fixed in `f6a0bc2` (DECISIONS D10, D11):
* Auto-zero after software resets.
* Unguarded REBOOT, and OTA starting while motors were energised, plus a WiFi erase race.
* BLE gamepads hijacking the link connection.
* A missed e-stop edge, and e-stops not cutting the wheels immediately.
* The slack hold releasing on held input.
* The human-takeover press leaking through.
* Unchecked ARM_TARGET values.
* Loop-rate-dependent balance math.

New native tests cover each fix.

**Reproducibility.** Floating library ranges resolved differently in a fresh env
(M5GFX 0.3.0 vs 0.2.19 on the robot), so versions are now pinned exactly:
* robot: M5GFX 0.2.19 via its git tag (no longer on the registry), M5Unified 0.2.13, ArduinoJson 7.4.2;
* bridge: M5GFX 0.3.0, M5Unified 0.2.29, NimBLE-Arduino 2.6.0.

The USB and OTA envs now produce identical images (1,630,464 B, 52% of a slot).

**Not verified (no hardware attached).** Radio coexistence and throughput,
real motors and IMU, on-device OTA and rollback, the Core2 screen and buttons.
The checklist is in CURRENT.md.

**Production actions.** None. Nothing was flashed. Commits are local until pushed.

**Next.** Push; then first USB flash of the robot and the bridge, then the hardware checklist.

# Architecture

## System

```
 ┌──────────── host computer ────────────┐
 │ person / script / LLM agent           │
 │   python -m jrs …   (tools/jrs)       │
 └──┬─────────────────────────────┬──────┘
    │ USB serial 921600           │ WiFi HTTP (:80)
    │ COBS+CRC frames             │ /api/link, /api/telemetry, /api/ota, dashboard
 ┌──▼──────────────────────┐      │
 │ M5Stack Core2 bridge    │      │
 │ (bridge/)               │      │
 │ router, NimBLE central, │      │
 │ status screen, E-STOP   │      │
 └──┬──────────────────────┘      │
    │ BLE GATT (JRS service)      │
 ┌──▼─────────────────────────────▼─────────────────────────────┐
 │ robot: M5StickC Plus 2 (ESP32-PICO-V3-02, 8 MB flash, 2 MB PSRAM) │
 │  CPU0: BTstack run loop (Bluepad32 gamepads + JRS GATT server),   │
 │        drive task (100 Hz wheel PPM)                              │
 │  CPU1: Arduino loop (control @ 100 Hz, link dispatch, WiFi, UI)   │
 │  CAN 1 Mbps → 2× RobStride RS-02 arms;  LEDC PPM → 2 wheel ESCs   │
 └───────────────────────────────────────────────────────────────────┘
```

One binary message protocol ([protocol.md](protocol.md)) is used on all
transports. Telemetry has one schema ([telemetry.md](telemetry.md)).

## Robot firmware (`main/`)

The framework is ESP-IDF with Arduino as a component. This is required because Bluepad32
replaces the ESP32 Bluetooth host stack with BTstack. `main.c` starts BTstack on
CPU0. Bluepad32's Arduino platform then runs `setup()`/`loop()` on CPU1.

### Main loop (CPU1, `sketch.cpp`)

The loop is single-threaded and polled. Each module exposes plain functions and
there is no event bus:

1. `M5.update()` and `g_controllerManager.update()`: buttons and gamepads (Bluepad32).
2. `linkServicePoll()`: drain host messages from BLE and WiFi into the
   dispatcher. Then `robotControlPreUpdate()`, which handles lease expiry, e-stop, OTA
   effects, and selects the **active input** (link lease, else the first physical
   gamepad, else "disconnected").
3. `updateIMU()`: 100 Hz pitch, pitch rate, and upside-down detection.
4. `processTrim()`, `processSelfRight()`, `processNoseDown()`, then stick control or the
   link `ARM_TARGET` override. These are the original state machines, moved into
   modules unchanged, with two differences: tuning constants are read from runtime params, and the
   nose-down PID, arm commands and tipping confirmation run once per 100 Hz IMU tick instead of
   every loop iteration (`nd.legacy_rate = 1` restores the old behaviour; see DECISIONS D11).
5. `robotControlPostUpdate()`: mode tracking, events, and one telemetry sample
   per IMU tick into the PSRAM ring.
6. CAN poll, WiFi upkeep, display (5 Hz), `linkServicePump()` (TELEM, STATUS,
   EVENT, LOG, DUMP pacing), and `otaService()`.

### Modules

| Module | Files | Role |
|--------|-------|------|
| Controller manager | `controller_manager.*` | Bluepad32 wrapper and the active-input snapshot (physical or link virtual gamepad) |
| Drive manager | `drive_manager.*` | FreeRTOS task on CPU0, 100 Hz: expo, slow mode, smoothing, PPM out; honours link DRIVE overrides |
| Motor manager | `motor_manager.*`, `robstride_protocol.h` | TWAI/CAN RobStride driver: scan, enable, PP position, feedback |
| IMU | `imu.*` | pitch = atan2(−ay, ax), gyro pitch rate, upside-down hysteresis |
| Arm control | `arm_control.*` | trim, Sys zero, stick jog/spread, presets, R2 targets, Y/B/A modes, ground slap |
| Self-right / nose-down | `self_right.*`, `nose_down.*` | Select and X state machines (balance PID, gain scheduling, ramp) |
| Robot control | `robot_control.*`, `robot_platform.*` | mode, e-stop/lease/OTA effects, slack hold, telemetry recorder, events |
| BLE link | `ble_link.*`, `jrs_link.gatt(.h)` | BTstack GATT server; RX ring (BTstack→CPU1), TX queue (CPU1→BTstack) |
| Link service / Web API | `link_service.*`, `web_api.*` | link sessions for BLE and WiFi; `/api/*` endpoints |
| OTA manager | `ota_manager.*` | shared OTA session (WiFi or link); the control loop prepares each OTA start (motion-idle check, motors stopped) before any flash erase; SHA-256 check; rollback confirmation when idle |
| Web server | `web_server.*`, `web_ui.h`, `web_config.h`, `web_log.h` | dashboard (polls `/status` at 4 Hz), settings, log viewer |
| Settings | `settings_manager.*` | NVS button presets and motor tuning (web settings page) |
| WiFi / display / log | `wifi_manager.*`, `display_manager.*`, `debug_log.*`, `loop_stats.*` | |
| **Portable core** | `core/robot_*` | params registry, telemetry and event rings, control arbiter (lease/e-stop), link dispatcher, OTA session. No Arduino/IDF headers; unit-tested natively. |

### Threads and shared state

| Context | Core | Touches |
|---------|------|---------|
| BTstack run loop | CPU0 | Bluepad32, ATT server. Only this thread calls BTstack APIs; CPU1 hands work over with `btstack_run_loop_execute_on_main_thread`. |
| drive task | CPU0 | reads the active-input snapshot and override flags; writes LEDC |
| loopTask (Arduino) | CPU1 | all control, CAN, the link dispatcher, the telemetry ring writer |
| httpd task | — | WiFi handlers. `/api/link` messages are handed to the loop task, which runs them through a link session and returns the replies. Read endpoints copy from the lock-protected telemetry and event rings. `POST /api/params` sets param values directly; these are single 32-bit floats read by the loop. This follows the same pattern as the pre-existing `/settingsdata` handler. |

### Memory

Internal heap is tight (about 20 KB free at runtime with WiFi, BTstack and
the display). The large buffers live in PSRAM: the telemetry ring (6000 × 130 B),
the event ring, the BLE queues, and the HTTP and OTA buffers. Flash holds two 3 MB app slots
(`partitions.csv`); the app is about 1.66 MB.

## Bridge firmware (`bridge/`)

This is a separate PlatformIO project (Arduino framework, NimBLE-Arduino, M5Unified).
The link task owns USB serial and the router. The BLE task owns all blocking NimBLE calls.
`loop()` draws the UI from a 100 ms snapshot. Notifications go through a
lock-free ring. Portable routing, e-stop and telemetry-peek logic lives in
`bridge/src/core/` and is unit-tested natively. See `bridge/README.md`.

## Host tools (`tools/jrs/`)

These use the Python standard library plus optional pyserial. The layers are: framing/protocol/schema →
transports (serial bridge, WiFi, in-process simulator) → `jrs.Robot` client
(params, actions, lease keeper, stream/record, download, OTA) → CLI and
examples. A simulator implements the robot side of the protocol for offline work.

## Testing

| Layer | How |
|-------|-----|
| Wire contract | `static_assert`s; Python ↔ C++ cross-check (sizes, offsets, encoded frames) |
| Telemetry schema | generated header must be fresh (`gen_telemetry_schema.py --check`) |
| Robot core / bridge core | native C++ tests (`tests/native/robot_*`, `bridge_*`) |
| Host tools | `tests/python` against the simulator, a WiFi HTTP stub, and a pty |
| **End to end** | `tests/native/harness/link_harness.cpp` links the **real** bridge router and robot link session behind the bridge's serial framing; `tests/python/test_e2e_harness.py` drives it with the real client |
| Firmware | `tools/run_tests.sh --firmware` builds both images |

Not covered without hardware: radio behaviour (BLE/WiFi/BR-EDR coexistence,
throughput), real motors and IMU, flash/OTA on the device, and the
Core2 screen and buttons. See the hardware checklist in
[progress/CURRENT.md](progress/CURRENT.md).

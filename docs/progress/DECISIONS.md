# Decisions

Durable technical and operating choices. Newest last. Each entry: context,
decision, alternatives, consequences, and when to revisit.

## D1 — Robot BLE service runs on BTstack (2026-11-28)

**Context.** Bluepad32 replaces the ESP32 Bluetooth stack with BTstack to host
gamepads. We need a BLE link for scripted control and telemetry.
**Decision.** Implement the robot's GATT server with BTstack's `att_server`
alongside Bluepad32 (Bluepad32 itself ships a BTstack GATT service, so the
pattern is proven). Bluepad32's own BLE service stays disabled.
**Alternatives.** NimBLE/Bluedroid (impossible: one controller, one host stack);
a second radio (more hardware); WiFi only (unreliable in practice).
**Consequences.** All BTstack calls are marshalled onto the BTstack thread;
BLE peripheral + BR/EDR gamepad + WiFi share one radio via coexistence.
**Revisit** if BLE throughput or gamepad latency is unacceptable on hardware.

## D2 — One binary message protocol on every transport (2026-11-28)

**Decision.** `shared/jrs_protocol` defines 4-byte-header binary messages used
unchanged over BLE (one message per write/notify), USB serial to the bridge
(COBS + CRC-16 frames), and WiFi (`POST /api/link`). The Core2 bridge is a
router, not a translator.
**Alternatives.** JSON over BLE (too large at 100 Hz), per-transport APIs
(drift).
**Consequences.** Host tools behave identically over BLE and WiFi; the bridge
needs no changes when robot commands are added.

## D3 — Telemetry schema is JSON; JSONL is the archive format (2026-11-28)

**Decision.** `shared/telemetry_schema.json` is the single source of truth.
A generator emits the packed C++ struct; Python reads the JSON. Samples are
binary on the robot and on the wire; runs are stored as JSONL with unit-suffixed
field names, enum/flag names, and a header record. Legacy log captures are
converted into the same format.
**Alternatives.** Hand-maintained structs in two languages; CSV archives
(lose events/metadata); protobuf (toolchain weight on ESP32).
**Consequences.** Adding a field = edit JSON, regenerate, fill it in. Tests
fail if the generated header is stale.

## D4 — OTA with two app slots, rollback, shared session (2026-11-28)

**Decision.** 8 MB flash: two 3 MB OTA slots, otadata, NVS kept at its old
offset (settings survive). Bootloader app rollback on; the app marks itself
valid after a healthy run. WiFi (`POST /api/ota`) and BLE (`OTA_*` messages)
feed the same OTA session, allowed only when the robot is idle.
**Consequences.** The first flash after this change must be over USB
(partition table + bootloader). PlatformIO OTA env uses `upload_protocol =
custom` calling `python -m jrs ota` (bare IPs in `upload_port` trigger a
PlatformIO espota auto-switch, so pass `http://<ip>`).

## D5 — Control lease, human override, latched e-stop (2026-11-28)

**Decision.** Link motion commands take a lease (default 500 ms, refreshed by
heartbeats). Lease loss behaves exactly like a gamepad disconnect (state
machines abort, arm motors go slack). Any physical gamepad button revokes the
lease. `ACT_ESTOP` latches until explicitly cleared; the Core2 has an on-screen
E-STOP that works without a host.
**Consequences.** Scripts must heartbeat; a crashed script stops the robot.

## D6 — Keep the robot project at the repository root (2026-11-28)

**Decision.** The robot's ESP-IDF/PlatformIO project stays at the root
(`main/`, `components/`, `platformio.ini`); the bridge is a separate
PlatformIO project in `bridge/`; shared code in `shared/`.
**Alternatives.** Move robot to `firmware/robot/` (symmetrical, but breaks the
submodule path, existing build caches, and IDE config for little gain).
**Revisit** if a third firmware target appears.

## D7 — Runtime params registry (2026-11-28)

**Decision.** Balance/self-right/drive/link tuning constants become runtime
params with stable ids and dotted names, settable over the link and WiFi.
Defaults equal the historical `config.h` values; changes are not persisted
until an explicit save.
**Consequences.** Closed-loop tuning needs no reflashing; a reboot always
returns to known defaults unless someone saved.

## D8 — WiFi credentials out of git (2026-11-28)

**Decision.** `main/secrets.h` (gitignored) holds WiFi credentials; template in
`main/secrets.example.h`. Builds without it still work (WiFi stays off).
Note: the previous credentials remain in public git history — rotate the WiFi
password if that matters.

## D9 — Local toolchain fix: click 8.1.8 in PlatformIO's Python (2026-11-28)

**Context.** The bundled esptool (5.0.0-dev1) crashes with click ≥ 8.2
(`ParamType.get_metavar() missing … 'ctx'`), failing every build at the image
step. **Decision.** `~/.platformio/penv/bin/pip install "click==8.1.8"`.
**Revisit** when the pioarduino platform ships a newer esptool.

## D10 — Pre-flash safety review outcomes (2026-11-28)

An independent review of the robot firmware before the first flash produced these fixes:
* Arms auto-zero only on power-on reset. Software, panic and watchdog resets keep the motors' existing zero.
* REBOOT and OTA require "motion idle". The WiFi OTA begin is handed to the control loop before any flash erase.
* The link ignores BLE gamepad (central-role) connections.
* E-stop effects are counted, not edge-detected, and force the drive to neutral without smoothing.
* The slack hold releases only on new input.
* A human takeover swallows the revoking press.
* ARM_TARGET is range-checked.
* The nose-down controller math runs per 100 Hz IMU tick.

**Accepted, by design:**
* Params can change live during balance; this is what closed-loop tuning needs.
* WiFi `/api/params` works alongside a BLE lease.
* The BLE link is **unauthenticated**: any BLE central in range can connect while the bridge is away. This is acceptable for a supervised development robot. Revisit (pairing or a shared-secret ARM command) before unsupervised use.

## D11 — Nose-down control runs at the IMU rate (2026-11-28)

**Context.** The balance PID, `commandArms` and the tipping confirm counter ran
on every main-loop iteration (about 1–2.8 kHz, varying with load), while the code assumed
100 Hz (`dt = 0.01`; "confirm count 10 ≈ 100 ms"). With link streaming the loop
rate, and so the effective integral gain, would change depending on whether you were measuring.
**Decision.** Gate them on the 100 Hz IMU tick, which is the documented intent. `nd.legacy_rate = 1`
restores the per-iteration behaviour for A/B comparison.
**Consequences.** The integral now accumulates at its nominal rate. Its authority is tiny
anyway (`nd.ki × nd.i_limit` = 0.03 rad). Tipping confirmation now takes the intended
100 ms instead of about 5–10 ms. CAN traffic during balance drops by about 10×.

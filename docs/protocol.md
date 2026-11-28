# JRS Link Protocol (v1)

The link protocol lets a host computer (a person, a script, or an LLM agent)
command the robot and receive telemetry **over Bluetooth LE through an M5Stack
Core2 bridge**, or **directly over WiFi**. The same binary messages are used on
every transport, so host tools behave identically either way.

```
 host computer ──USB serial (COBS frames)──▶ Core2 bridge ──BLE GATT──▶ robot (M5StickC Plus2)
 host computer ──────────────── WiFi HTTP (/api/link, /api/telemetry, /api/ota) ─────────▶ robot
```

Source of truth for the wire format: [`shared/jrs_protocol/include/jrs/protocol.h`](../shared/jrs_protocol/include/jrs/protocol.h)
(message types, payload structs, status codes) and
[`framing.h`](../shared/jrs_protocol/include/jrs/framing.h) (serial framing).
Telemetry sample layout: [`shared/telemetry_schema.json`](../shared/telemetry_schema.json),
see [telemetry.md](telemetry.md). If this document and the headers disagree,
the headers win — fix this document.

## 1. Messages

A message is a 4-byte header followed by a payload:

| Offset | Size | Field   | Notes |
|-------:|-----:|---------|-------|
| 0      | 1    | `type`  | `MsgType` |
| 1      | 1    | `flags` | `HF_REPLY` 0x01, `HF_REPLAY` 0x02, `HF_LAST` 0x04 |
| 2      | 2    | `seq`   | Requests: sender-chosen. Replies: echo the request `seq`. |
| 4      | n    | payload | Packed little-endian struct, optionally followed by *tail text* |

Messages are at most `MAX_MESSAGE` = 512 bytes and never larger than the
transport allows (BLE: negotiated ATT MTU − 3).

Type ranges route messages without parsing payloads:

| Range       | Direction                   | Bridge behaviour |
|-------------|-----------------------------|------------------|
| 0x01–0x3F   | host → robot                | forward over BLE |
| 0x40–0x7F   | robot → host                | forward to serial |
| 0x80–0xBF   | host → bridge (local)       | handle locally |
| 0xC0–0xFF   | bridge → host (local)       | generated locally |

## 2. Transports

### 2.1 BLE (robot ⇄ bridge)

* Robot = GATT server / peripheral, implemented on **BTstack** (the same stack
  Bluepad32 uses for gamepads; no second Bluetooth stack). Bridge = central (NimBLE).
* Service `4A520001-B1E5-4C0A-9F3E-6D6A72730000`
  * RX `…0002…` host→robot: Write / Write Without Response. One message per write.
  * TX `…0003…` robot→host: Notify. One message per notification.
* Advertising: flags + 128-bit service UUID; scan response carries the name
  `JRS-XXXX` (last two bytes of the robot's BT address).
* One client at a time. The bridge requests ATT MTU 517 and a 11.25–15 ms
  connection interval. The robot needs MTU ≥ `MIN_LINK_MTU` (160) to stream telemetry.

### 2.2 USB serial (host ⇄ bridge)

* 921600 baud, 8N1, over the Core2's USB-UART.
* Frame = `0x00 ‖ COBS(message ‖ CRC16_LE(message)) ‖ 0x00`,
  CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Receivers drop frames that fail
  COBS/CRC and ignore empty frames, so boot-ROM noise and resets are harmless.

### 2.3 WiFi HTTP (host ⇄ robot)

All endpoints are on port 80 next to the existing dashboard.

| Method & path | Body / query | Response |
|---------------|--------------|----------|
| `POST /api/link` | one or more `[u16 len][message]` | `[u16 len][message]…` — all *synchronous* replies (ACK, INFO, PONG, PARAM_VALUE, SCHEMA_CHUNK, EVENT replays). Streams (TELEM, STATUS, LOG) are not returned here. |
| `GET /api/info` | — | JSON version of `InfoPayload` + WiFi/BLE state |
| `GET /api/telemetry?since=<seq>&max=<n>` | — | binary: `TelemetryBlobHeader` (below) + `count` samples with `seq > since` |
| `GET /api/telemetry/schema` | — | canonical schema JSON (identical to `telemetry::SCHEMA_JSON`) |
| `GET /api/events?since=<index>` | — | JSON array of retained events with `index > since` |
| `GET /api/params` | — | JSON array of params |
| `POST /api/params` | JSON `{"nd.kp": 1.2, ...}` | JSON array of updated params |
| `POST /api/ota` | raw `.bin`; header `X-OTA-SHA256: <hex>` | JSON `{"ok":true}` then reboot |

`TelemetryBlobHeader` (24 bytes, little-endian):
`u32 magic = 0x3154524A ("JRT1")`, `u32 schema_hash`, `u16 sample_size`,
`u16 reserved`, `u32 count`, `u32 oldest_seq`, `u32 newest_seq`.

## 3. Robot behaviour

### 3.1 Control lease (deadman)

Motion commands — `GAMEPAD`, `ARM_TARGET`, `DRIVE`, `HEARTBEAT`, and motion
`ACTION`s — **take or refresh the control lease**. While the lease is held the
robot's active input is the link (a virtual gamepad, neutral unless `GAMEPAD`
says otherwise), so every existing gamepad behaviour (drive, arms, X = balance,
Select = self-right, …) is available to a script.

* Lease timeout: param `link.lease_ms` (default 500 ms). Hosts send `HEARTBEAT`
  (or any motion command) at ≥ 5 Hz.
* On lease expiry, BLE disconnect, or `ACT_RELEASE`: virtual input becomes
  *disconnected*. The robot then reacts exactly as to a physical gamepad
  disconnect: running state machines abort and arm motors are stopped (slack).
  An `EV_LEASE_TIMEOUT` / `EV_LINK_DISCONNECT` event is recorded.
* A human always wins: any button pressed on a connected physical gamepad
  revokes the lease (input switches back to the gamepad).
* `ARM_TARGET` and `DRIVE` are direct overrides on top of the virtual gamepad;
  they persist until the lease ends or `ACT_ARMS_HOME`/`ACT_RELEASE`.

### 3.2 E-stop

`ACT_ESTOP` (also the bridge's on-screen E-STOP button) latches: arm motors are
stopped (slack), drive goes neutral, balance/self-right state machines abort,
mode becomes `estop`, and every motion command is rejected with `ST_ESTOPPED`
until `ACT_CLEAR_ESTOP`. The latch also blocks the physical gamepad.

### 3.3 Streams

* `STREAM_CONFIG{enable, divider, logs}` starts/stops live `TELEM`. Each `TELEM`
  carries `TelemHeader{count, sample_size}` + `count` samples, packing as many
  samples as fit in the MTU. Samples are recorded at 100 Hz; `divider` N sends
  every Nth one. If the TX queue is full the robot drops samples (seq gaps;
  `StatusPayload.telem_dropped` counts them) — it never blocks control.
* `STATUS` is sent at 1 Hz while a link client is connected.
* `EVENT`s are sent live while connected (low rate). `EVENTS_GET` replays the
  retained event ring.
* `LOG` lines are forwarded only when `STREAM_CONFIG.logs = 1`.

### 3.4 Telemetry download (`DUMP`)

The robot keeps the last ~60 s of samples in a PSRAM ring. `DUMP{from_seq,
max_count}` replays them as `DUMP_DATA` (flag `HF_REPLAY`, same layout as
`TELEM`), paced by link throughput, then `DUMP_END{count, first_seq, last_seq,
status}`. `DUMP_CANCEL` stops early. Hosts should pause live streaming while
dumping. Over WiFi use `GET /api/telemetry` instead.

### 3.5 Parameters

Runtime-tunable values (balance PID gains, poses, timings, drive shaping, link
timeouts…) live in one registry with stable numeric ids and dotted names
(`nd.kp`, `nd.tip_l`, `drive.expo`, `link.lease_ms`, …).
`PARAM_LIST` returns every param as `PARAM_VALUE` (last one has `HF_LAST`);
`PARAM_SET` clamps to `[min, max]`, applies immediately, records
`EV_PARAM_SET`, and replies with the applied value. Values are **not**
persisted until `PARAM_STORE{SAVE}`; `PARAM_STORE{DEFAULTS}` restores
compiled defaults. Defaults equal the historical `config.h` constants.

### 3.6 OTA over the link

1. `OTA_BEGIN{size, sha256}` — allowed only when the robot is idle (mode
   `idle`, no state machine running). The robot stops the arm motors, enters
   mode `ota`, and replies `ACK(ST_OK)` or `ACK(ST_NOT_ALLOWED/ST_BUSY)`.
2. `OTA_DATA{offset}` + bytes — `offset` must equal bytes received so far.
   Every chunk is answered with `OTA_STATUS{received, status}`; on a mismatch the
   status is `ST_BAD_ARG` and `received` tells the host where to resume.
   Hosts keep a small window (≤ 4 chunks) in flight.
3. `OTA_END` — the robot checks size and SHA-256, sets the boot partition,
   replies `ACK(ST_OK)`, and reboots ~0.5 s later. Failure → `ACK(ST_FAILED)`,
   robot returns to idle on the old firmware.
4. No data for 10 s, `OTA_ABORT`, or link loss aborts the session.

The bootloader has app rollback enabled: a new image that fails to reach a
healthy state (main loop running ~15 s) is rolled back on the next reset.

## 4. Bridge behaviour (M5Stack Core2)

* Boots, scans for the JRS service, connects to the first robot (or the name
  saved via `BRIDGE_CONNECT`), subscribes to TX, requests MTU 517, and
  reconnects automatically with backoff.
* Forwards 0x01–0x3F host messages to the robot unchanged; if not connected it
  answers `BRIDGE_ACK{for_type, ST_NOT_CONNECTED}`. Forwards every robot
  notification to the host unchanged.
* Sends `BRIDGE_STATUS` at 1 Hz and on request.
* Screen: link state, robot name/RSSI/MTU, robot mode, pitch, bus voltage,
  message rates. Touch buttons: **A = E-STOP** (sends `ACT_ESTOP`, works with
  no host attached), **B (hold 1 s) = clear E-stop**, **C = next screen / reconnect**.

## 5. Typical host sessions

```text
# Closed-loop balance trial (pseudo-code; see tools/jrs and tools/examples)
GET_INFO                     -> INFO (check schema_hash)
PARAM_SET nd.kp=1.2          -> PARAM_VALUE
STREAM_CONFIG enable, div=1  -> ACK
MARK "trial 7 start"         -> ACK
ACTION BALANCE_START         -> ACK        (lease taken)
HEARTBEAT every 100 ms ...   (TELEM / EVENT / STATUS stream in)
ACTION BALANCE_STOP          -> ACK
ACTION RELEASE               -> ACK
STREAM_CONFIG disable        -> ACK
```

## 6. Versioning rules

* Payload struct sizes are pinned with `static_assert`s. Changing a struct,
  a type code, or semantics is a protocol break: bump `PROTOCOL_VERSION`.
* New message types and new trailing fields guarded by length checks are
  compatible additions.
* Telemetry layout changes are versioned separately by the schema hash
  (`telemetry::SCHEMA_HASH`); hosts fetch the schema when hashes differ.

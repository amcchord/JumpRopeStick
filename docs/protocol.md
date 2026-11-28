# JRS Link Protocol (v1)

The link protocol lets a host computer — a person, a script, or an LLM agent —
command the robot and receive telemetry **over Bluetooth LE through an M5Stack
Core2 bridge**, or **directly over WiFi**. Every transport uses the same binary
messages, so host tools behave identically either way.

```
 host computer ──USB serial (COBS frames)──▶ Core2 bridge ──BLE GATT──▶ robot (M5StickC Plus2)
 host computer ──────────────── WiFi HTTP (/api/link, /api/telemetry, /api/ota) ─────────▶ robot
```

The wire format is defined in [`shared/jrs_protocol/include/jrs/protocol.h`](../shared/jrs_protocol/include/jrs/protocol.h)
(message types, payload structs, status codes) and
[`framing.h`](../shared/jrs_protocol/include/jrs/framing.h) (serial framing).
The telemetry sample layout is [`shared/telemetry_schema.json`](../shared/telemetry_schema.json);
see [telemetry.md](telemetry.md). The Python mirror is `tools/jrs/protocol.py`.
Cross-language tests keep them identical. If this document and the headers
disagree, the headers are correct; fix this document.

## 1. Messages

A message is a 4-byte header followed by a payload:

| Offset | Size | Field   | Notes |
|-------:|-----:|---------|-------|
| 0      | 1    | `type`  | `MsgType` |
| 1      | 1    | `flags` | `HF_REPLY` 0x01, `HF_REPLAY` 0x02, `HF_LAST` 0x04 |
| 2      | 2    | `seq`   | Requests: chosen by the sender. Replies: echo the request `seq`. |
| 4      | n    | payload | Packed little-endian struct, optionally followed by *tail text* |

A message is at most `MAX_MESSAGE` = 512 bytes and never larger than the
transport allows. On BLE the limit is the negotiated ATT MTU − 3. OTA data
chunks are therefore at most `MAX_OTA_CHUNK` = 504 bytes.

Type ranges let the bridge route a message without parsing its payload:

| Range       | Direction                   | Bridge behaviour |
|-------------|-----------------------------|------------------|
| 0x01–0x3F   | host → robot                | forward over BLE |
| 0x40–0x7F   | robot → host                | forward to serial |
| 0x80–0xBF   | host → bridge (local)       | handle locally |
| 0xC0–0xFF   | bridge → host (local)       | generated locally |

**Sequence numbers.** Hosts use `seq` 1–0xFEFF. Values 0xFF00–0xFFFF are
reserved for messages the bridge originates: its 1 Hz status, logs, the
on-screen E-STOP/clear, and the `GET_INFO` it sends after every connect. The
robot's replies to those come back with the same seq. Hosts must treat them
as stream traffic, never as answers to their own requests.

## 2. Transports

### 2.1 BLE (robot ⇄ bridge)

* The robot is the GATT server (peripheral), implemented on **BTstack**, the
  same stack Bluepad32 uses for gamepads. There is no second Bluetooth stack.
  The bridge is the central (NimBLE).
* Service `4A520001-B1E5-4C0A-9F3E-6D6A72730000`:
  * RX `…0002…`, host→robot: Write / Write Without Response, one message per
    write. The bridge always uses Write Without Response.
  * TX `…0003…`, robot→host: Notify, one message per notification.
* Advertising carries the flags and the 128-bit service UUID. The scan response carries the name
  `JRS-XXXX`, made from the last two bytes of the robot's BT address.
* One client at a time, and only a connection in which the robot is the
  **peripheral** becomes the link. Bluepad32's own central-role BLE gamepad
  connections are ignored. The bridge requests ATT MTU 517, a 11.25–15 ms
  connection interval, LE data length 251, and a 2 s supervision timeout. The robot
  needs MTU ≥ `MIN_LINK_MTU` (160) to stream telemetry.
* **No pairing or bonding.** The link needs no security. Bluepad32 also
  disconnects any LE peer that completes pairing but is not a gamepad.

### 2.2 USB serial (host ⇄ bridge)

* 921600 baud, 8N1, over the Core2's USB-UART. Open the port with DTR and RTS
  deasserted, otherwise opening it may reset the Core2.
* Frame = `0x00 ‖ COBS(message ‖ CRC16_LE(message)) ‖ 0x00`, using
  CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Receivers drop frames that fail
  COBS/CRC and ignore empty frames, so boot-ROM noise and resets are harmless.
  The port carries frames only; nothing else is printed on it.

### 2.3 WiFi HTTP (host ⇄ robot)

All endpoints are on port 80, next to the existing dashboard (`/`, `/status`,
`/settings`, `/log`).

| Method & path | Body / query | Response |
|---------------|--------------|----------|
| `POST /api/link` | one or more `[u16 LE len][message]`, ≤ 4096 bytes | `[u16 LE len][message]…` with all *synchronous* replies (ACK, INFO, PONG, PARAM_VALUE, SCHEMA_CHUNK, EVENT replays). HTTP 504 if the replies don't complete within 2 s. Streams are not available here: `STREAM_CONFIG` and `DUMP` get `ACK(ST_NOT_ALLOWED)`. |
| `GET /api/info` | — | JSON with the `InfoPayload` fields (struct names), plus `schema_hash_hex`, `running_partition`, `mode`, `lease`, `estop`, `wifi{}` and `ble{}`. Here `link_mtu` is 0; the BLE MTU is in `ble.mtu`. |
| `GET /api/telemetry?since=<seq>&max=<n>` | default `max` 600; `max=0` returns all retained | binary: `TelemetryBlobHeader` (below), then `count` samples with `seq > since`. A sample overwritten mid-download is sent zeroed (seq 0). |
| `GET /api/telemetry/schema` | — | canonical schema JSON (identical to `telemetry::SCHEMA_JSON`) |
| `GET /api/events?since=<index>` | — | JSON array of `{index, t_ms, code, name, a, b, text}` with `index > since` |
| `GET /api/params` | — | JSON array of `{id, name, value, min, max, def, flags, unit}` |
| `POST /api/params` | JSON `{"nd.kp": 1.2, ...}` | the same array shape for the params that were applied. Rejected names are listed in the `X-JRS-Rejected` header. HTTP 400 if nothing applied. |
| `POST /api/ota` | raw `.bin`; header `X-OTA-SHA256: <hex>` | JSON `{"ok":true}`, then a reboot. 400 = bad image or SHA; 409 = robot not idle. |

`TelemetryBlobHeader` (24 bytes, little-endian):
`u32 magic = 0x3154524A ("JRT1")`, `u32 schema_hash`, `u16 sample_size`,
`u16 reserved`, `u32 count`, `u32 oldest_seq`, `u32 newest_seq`.

## 3. Robot behaviour

### 3.1 Control lease (deadman)

Motion commands take or refresh the **control lease**: `GAMEPAD`, `ARM_TARGET`, `DRIVE`, `HEARTBEAT`, and the motion
`ACTION`s. While the lease is held, the robot's active input is the link: a
virtual gamepad that is neutral unless `GAMEPAD` says otherwise. Every existing
gamepad behaviour is therefore available to a script (drive, arms, X = balance,
Select = self-right, …).

* Lease timeout is the param `link.lease_ms` (default 500 ms). Hosts send `HEARTBEAT`,
  or any motion command, at 5 Hz or faster.
* On lease expiry, BLE disconnect, or `ACT_RELEASE`, the virtual input becomes
  *disconnected*. The robot then reacts exactly as it does to a physical gamepad
  disconnect: running state machines abort and the arm motors go slack.
  An `EV_LEASE_TIMEOUT` or `EV_LINK_DISCONNECT` event is recorded. The arms then
  stay slack until the next arm input or arm command (the "slack hold"). The same
  hold applies after `ACT_MOTORS_OFF`, clearing an e-stop, and the end of an OTA.
* **A human always wins.** A *new* button press on a connected physical gamepad
  revokes the lease and input switches to the gamepad, with no disconnect pulse,
  so a running state machine continues under the human's control. The buttons
  held at takeover are masked until released, so the takeover press doesn't
  also trigger L1, Y, X, trim and so on. Side effect: a held R1 keeps slow mode until it is
  pressed again. If an `ARM_TARGET` override was active, the arms keep holding
  the last commanded pose. The link cannot retake the lease until the gamepad has
  been idle for `link.holdoff_ms` (default 2000 ms).
* The slack hold releases only on a **neutral → active** change of arm input,
  never on input that was already held. `ACT_MOTORS_OFF` also clears the link's
  virtual gamepad.
* `ARM_TARGET` and `DRIVE` are direct overrides on top of the virtual gamepad.
  They persist until the lease ends or until `ACT_ARMS_HOME` / `ACT_RELEASE`.
  An `ARM_TARGET` with a non-finite value or |value| > `link.arm_limit_rad`
  (default 6.5 rad) is rejected with `ACK(ST_BAD_ARG)`. It is the only
  fire-and-forget command that ACKs a bad value.
* Fire-and-forget motion commands normally get no reply. When one is rejected, the
  robot answers `ACK{for_type, status}` echoing its seq:
  * `ST_ESTOPPED` while e-stopped, at most 10 per second.
  * `ST_BUSY` if another transport holds the lease or an OTA is running.
  * `ST_NOT_ALLOWED` during the human holdoff.

### 3.2 E-stop

`ACT_ESTOP` latches, and so does the bridge's on-screen E-STOP. The latch:
* slackens the arm motors and sets the drive to neutral;
* aborts the balance and self-right state machines and drops the lease;
* sets the mode to `estop`;
* rejects every motion command with `ST_ESTOPPED` until `ACT_CLEAR_ESTOP`.

It blocks the physical gamepad too. Every latch is applied, even if a CLEAR
arrives in the same poll. While e-stopped or in OTA, and for at least 100 ms after every latch, the wheels are held at
exactly neutral, bypassing drive smoothing. Repeats are idempotent: one `EV_ESTOP` per
latch. `EV_ESTOP.a` is the source: 1 = bridge screen (seq ≥ 0xFF00 or
`arg0 == 1`), 0 = link.

### 3.3 Streams

* `STREAM_CONFIG{enable, divider, logs}` starts and stops live `TELEM`. Each `TELEM`
  carries `TelemHeader{count, sample_size}` followed by `count` samples, packed as many
  as fit the MTU (3 at MTU 517). A partial message is flushed after 30 ms.
  Samples are recorded at 100 Hz. Divider N sends the samples with
  `seq % N == 0`. If the TX queue is full the robot drops samples rather than
  block control; the drops show as seq gaps and are counted in
  `StatusPayload.telem_dropped`.
* Sample `seq` and event `index` start at 1, so `since = 0` means everything.
* `STATUS` is sent at 1 Hz while a link client is connected. Live `EVENT`s are sent
  as they occur. `EVENTS_GET` replays the retained event ring; its final ACK
  carries `HF_LAST`.
* `LOG` lines are forwarded only when `STREAM_CONFIG.logs = 1`.

### 3.4 Telemetry download (`DUMP`)

The robot keeps the last 60 s (6000 samples) in a PSRAM ring.
`DUMP{from_seq, max_count}` replays them as `DUMP_DATA`, which has the same layout as `TELEM` and the
`HF_REPLAY` flag. The replay is paced by link throughput and ends with `DUMP_END{count, first_seq,
last_seq, status}`, which has `HF_LAST`. `DUMP_CANCEL` stops early (`DUMP_END` with `ST_BUSY`).
A second `DUMP`, `PARAM_LIST` or `EVENTS_GET` while one is running gets
`ST_BUSY`. Over WiFi, use `GET /api/telemetry` instead.

### 3.5 Parameters and actions

Runtime-tunable values live in one registry with stable numeric ids and dotted
names: balance PID gains, poses, timings, drive shaping, link timeouts and
others (`nd.kp`, `nd.tip_l`, `drive.expo`, `link.lease_ms`, …). Ids are append-only.
`PARAM_LIST` returns every param as a `PARAM_VALUE`; the last one has `HF_LAST`.
`PARAM_SET` clamps to `[min, max]`, applies immediately, records `EV_PARAM_SET`,
and replies with the applied value.

Values are **not** persisted until `PARAM_STORE{SAVE}`. A SAVE is refused while anything moves, because flash writes stall the CPU.
`PARAM_STORE{DEFAULTS}` restores the compiled defaults, which equal the
historical `config.h` constants. `motor.*` params proxy the web settings
(SettingsManager).

ACTION results:

| Action | Rejected with |
|--------|---------------|
| `BALANCE_START` | `NOT_ALLOWED` unless nose-down is idle; `BUSY` while self-righting |
| `BALANCE_STOP` | `NOT_ALLOWED` unless balancing |
| `SELF_RIGHT`, `SET_ZERO`, `ARMS_HOME` | `BUSY` while any state machine runs |
| `MOTORS_OFF` | — (also aborts state machines) |
| any motion action | `ST_ESTOPPED` while latched |

### 3.6 Motion idle, reboot and OTA

**Motion idle** means: no state machine running, both wheel outputs within ±0.02, and both arm
velocities below about 0.3 rad/s. The control loop computes it and publishes it for every task.

* `REBOOT` is refused with `ST_BUSY` during OTA, `ST_ESTOPPED` while latched (clear the e-stop first),
  and `ST_NOT_ALLOWED` unless motion idle.
* After any reset other than power-on (software, OTA, panic or watchdog) the arms
  are **not** auto-zeroed: the motors kept power and kept their zero.
* For 500 ms before any scheduled reboot the robot is in mode `ota` with all input blocked.

#### OTA over the link

1. `OTA_BEGIN{size, sha256}` requires motion idle (e-stopped is fine). It is refused while a reboot is
   pending. The control loop then slackens the arm motors (arms that were holding
   a pose drop), forces the wheels neutral, and enters mode `ota`. Only then is flash
   erased. The reply is `ACK(ST_OK)`, or `ACK(ST_NOT_ALLOWED)` / `ACK(ST_BUSY)` if it can't start.
   WiFi `POST /api/ota` goes through the same hand-off and answers 409 if the robot isn't idle.
2. `OTA_DATA{offset}` + bytes (≤ 504). `offset` must equal the number of bytes received so far.
   Every chunk is answered with `OTA_STATUS{received, status}`. On a mismatch the
   status is `ST_BAD_ARG`, and `received` tells the host where to resume.
   Hosts keep at most 4 chunks in flight and halve that window on a bridge `ST_BUSY`.
3. `OTA_END`: the robot checks the size and SHA-256, sets the boot partition,
   replies `ACK(ST_OK)`, and reboots about 0.5 s later. On failure it replies `ACK(ST_FAILED)` and the
   robot returns to idle on the old firmware.
4. The session aborts after 10 s with no data, on `OTA_ABORT`, or when the BLE link drops. Only the
   transport that began a session may send its DATA and END.

The bootloader has app rollback enabled. A new image is marked valid once it has run
for at least 15 s and the robot is idle with the wheels neutral; the marking writes flash, so it waits for a safe moment.
Until then, a reset rolls back to the previous image.

## 4. Bridge behaviour (M5Stack Core2)

* On boot the bridge scans for the JRS service and connects to the first robot, or to the target
  saved by `BRIDGE_CONNECT`. It then subscribes to TX, requests MTU 517, and
  reconnects automatically: backoff starts at 250 ms, doubles up to 5 s, and resets after
  a link that lasted 10 s.
* It forwards 0x01–0x3F host messages to the robot unchanged and every 0x40–0x7F robot
  notification to the host unchanged. Robot notifications outside that range are dropped.
  When a host→robot message can't be delivered, it answers `BRIDGE_ACK{for_type, status, value}`:
  * `ST_NOT_CONNECTED` when there is no link.
  * `ST_BUSY` under BLE back-pressure (retry or slow down).
  * `ST_BAD_LENGTH` when the message is larger than the MTU allows (`value` = the maximum length).
* `BRIDGE_STATUS` is sent at 1 Hz, on request, and whenever the link goes up or down.
* `BRIDGE_CONNECT{tail: filter}` is acked as soon as it is accepted; the connection
  follows, so poll `BRIDGE_STATUS` until the state is `BL_CONNECTED`. The filter is an exact robot
  name (case-insensitive) or a BLE address, and it is saved in NVS.
  `BRIDGE_DISCONNECT` pauses auto-connect until the next connect, a C hold, or a reboot.
* `BRIDGE_SCAN` (about 3 s) lists JRS robots only, with the connected one first. It replies with
  `BRIDGE_SCAN_RESULT`s, then a `BRIDGE_ACK` whose value is the count and whose flags include `HF_LAST`.
  It returns `ST_BUSY` during a connect attempt or another scan.
* Screen: link state, robot name/RSSI/MTU, robot mode, pitch, bus voltage, and
  message rates. If the robot's `schema_hash` differs from the bridge's, the screen stops decoding samples.
  Touch buttons:
  * **A = E-STOP.** Resent every 250 ms until the robot confirms it, and queued if there is no
    link, so it works with no host attached.
  * **B held 1 s = clear the e-stop.** Only sent while a robot is connected.
  * **C = next screen; C held 1 s = force a reconnect.**

## 5. Typical host session

```text
# Closed-loop balance trial (see tools/examples/balance_trial.py)
GET_INFO                     -> INFO (check schema_hash)
PARAM_SET nd.kp=1.2          -> PARAM_VALUE
STREAM_CONFIG enable, div=1  -> ACK
MARK "trial 7 start"         -> ACK
ACTION BALANCE_START         -> ACK        (lease taken)
HEARTBEAT every 100 ms ...   (TELEM / EVENT / STATUS stream in)
ACTION BALANCE_STOP          -> ACK
(wait for mode idle)
ACTION RELEASE               -> ACK
STREAM_CONFIG disable        -> ACK
```

## 6. Versioning rules

* Payload struct sizes are pinned with `static_assert`s. Changing a struct, a type code, or
  semantics is a protocol break: bump `PROTOCOL_VERSION`.
* New message types, and new trailing fields guarded by length checks, are
  compatible additions.
* Telemetry layout changes are versioned separately by the schema hash
  (`telemetry::SCHEMA_HASH`). Hosts fetch the schema when the hashes differ.

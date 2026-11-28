# JRS bridge — M5Stack Core2 USB ⇄ BLE

The Core2 plugs into the host computer over USB and relays [link protocol](../docs/protocol.md)
messages between the host (USB serial) and the robot (BLE GATT), so a script or LLM agent can
drive the robot and receive telemetry without WiFi. It also has its own **E-STOP** button that
works with no host attached.

```
host ──USB serial 921600 8N1, COBS+CRC frames──▶ Core2 bridge ──BLE (NimBLE central)──▶ robot (JRS-XXXX)
```

## Build and flash

```bash
# from the repo root (or a worktree root)
~/.platformio/penv/bin/pio run -d bridge                     # build
~/.platformio/penv/bin/pio run -d bridge -t upload \
    --upload-port /dev/cu.usbserial-XXXX                     # flash (macOS: ls /dev/cu.*)
tools/run_tests.sh                                           # native tests incl. bridge core
```

* Platform: pioarduino `54.03.21` (Arduino-ESP32 3.2.1 / ESP-IDF 5.4, same release as the robot),
  board `m5stack-core2`, `default_16MB.csv`, libs M5Unified 0.2.x + NimBLE-Arduino 2.x.
* The Core2 enumerates as CP2104 (`/dev/cu.SLAB_USBtoUART` or `/dev/cu.usbserial-*`) or CH9102
  (`/dev/cu.wchusbserial*` / `/dev/cu.usbserial-*`).
* `pio device monitor` shows binary noise — the port carries frames only. Use
  `bridge/tools/bridge_probe.py` (needs `pip install pyserial`) or the `jrs` host tools.

## Serial link (host side)

| Item | Value |
|------|-------|
| Line | 921600 baud, 8N1, no flow control |
| Frame | `0x00 ‖ COBS(message ‖ CRC16_LE) ‖ 0x00` (CRC-16/CCITT-FALSE) — `shared/jrs_protocol/include/jrs/framing.h` |
| Content | **protocol frames only**. Every logger (ESP-IDF, Arduino, NimBLE, M5Unified, newlib stdout, ROM `ets_printf`) is silenced; diagnostics are `BRIDGE_LOG` frames. Only the ROM boot banner at reset (115200 baud garbage) appears; receivers drop it as bad frames. |
| Buffers | RX 8 KB, TX 16 KB. A frame that does not fit the TX buffer is dropped whole (counted), never written partially. |
| Reset | Opening the port can pulse DTR/RTS and reset the ESP32 (auto-program circuit). Hosts should set `dtr=False, rts=False` before `open()` (the probe does). After a reset the bridge reconnects to the robot in ~1–3 s. |

## What the bridge does with each message

| Type range | From | Bridge action |
|------------|------|---------------|
| `0x01–0x3F` | host | Written unchanged to the robot RX characteristic (write without response). Not connected → `BRIDGE_ACK{for_type, ST_NOT_CONNECTED}`. Longer than ATT MTU − 3 → `BRIDGE_ACK{for_type, ST_BAD_LENGTH, value = max length}`. BLE stack out of buffers after 4 × 1 ms retries → `BRIDGE_ACK{for_type, ST_BUSY}`. All three are counted in `dropped`. |
| `0x40–0x7F` | robot | Every notification forwarded unchanged to serial (also peeked for the screen). |
| `0x80–0xBF` | host | Handled locally (below). Unknown local types → `BRIDGE_ACK{type, ST_UNKNOWN_TYPE}`. |
| anything else | host | Dropped and counted, no reply. Robot notifications outside `0x40–0x7F` are dropped too. |

Local commands (replies echo the request `seq` and set `HF_REPLY`):

| Command | Reply | Notes |
|---------|-------|-------|
| `BRIDGE_GET_STATUS` | `BRIDGE_STATUS` | |
| `BRIDGE_CONNECT` + tail text | `BRIDGE_ACK` | Filter: `""` = first JRS robot, `JRS-1A2B` = that name (case-insensitive, exact), `aa:bb:cc:dd:ee:ff` = that address. Max 31 chars, printable ASCII (else `ST_BAD_ARG`). Saved in NVS, re-enables auto-connect, switches robot if the connected one does not match. The ACK means *accepted*; watch `BRIDGE_STATUS.state` for `BL_CONNECTED`. |
| `BRIDGE_DISCONNECT` | `BRIDGE_ACK` | Drops the link **and pauses auto-connect** until `BRIDGE_CONNECT`, a C-button hold, or a reboot. |
| `BRIDGE_SCAN` | `BRIDGE_SCAN_RESULT`* then `BRIDGE_ACK{BRIDGE_SCAN, status, value = count}` with `HF_LAST` | ~3 s active scan, JRS robots only (service UUID or `JRS-` name), de-duplicated, max 16. The connected robot (which stops advertising) is listed first. `ST_BUSY` while a connect attempt or another scan is running. |

Unsolicited bridge messages:

* `BRIDGE_STATUS` every 1 s, plus immediately when the link comes up or goes down.
* `BRIDGE_LOG` lines (`[Tag] text`): boot, connect/disconnect (with reason), scans, e-stop
  events, and a once-per-second drop summary when messages are lost for reasons other than
  "not connected".

**Reserved sequence numbers.** Messages the bridge originates use `seq` `0xFF00–0xFFFF`:
unsolicited `BRIDGE_STATUS`/`BRIDGE_LOG`, the `ACTION` e-stop/clear it sends from its buttons
(with `arg0 = 1.0` = "bridge screen" source), and one `GET_INFO` right after each connect (so the
screen knows the robot firmware and telemetry `schema_hash`; on a hash mismatch the screen stops
decoding TELEM samples). The robot's replies carry the same seq and are forwarded to the host
like everything else. **Host tools should use request seqs below
`0xFF00` and ignore robot replies with seq ≥ `0xFF00`.**

## BLE behaviour

* Active scan for service `4A520001-…` / name prefix `JRS-`; connects to the first match or the
  saved filter. Connection request: interval 11.25–15 ms, latency 0, supervision timeout 2 s;
  MTU 517 requested, LE data length 251; robot parameter-update requests are accepted.
* Discovers RX/TX, requires RX write-without-response and TX notify, subscribes to TX.
* Reconnect: backoff 250 ms → 0.5 → 1 → 2 → 4 → 5 s (cap); reset after a link that lasted ≥ 10 s.
  While searching, scans run in 5 s windows back to back.
* RSSI and connection interval polled every 1 s.

## Buttons (touch strip under the screen)

| Button | Action |
|--------|--------|
| **A** (left, red) tap | **E-STOP**: `ACTION{ACT_ESTOP}` to the robot immediately and every 250 ms until the robot ACKs or reports e-stop. With no link it stays *pending* and is sent as soon as a robot connects. Big red banner + vibration. Works with no host. |
| **B** (middle) hold 1 s | **Clear e-stop**: `ACTION{ACT_CLEAR_ESTOP}`, retried up to 8× until ACKed or the robot leaves e-stop. Only sent while connected (never queued for later); also cancels a pending e-stop. The bar fills while holding. |
| **C** (right) tap | Next screen (LINK ↔ STATS). |
| **C** hold 1 s | Force reconnect: drop the link, re-enable auto-connect, rescan. |

## Screen legend

**LINK screen**

* Header colour = link state: grey IDLE (auto-connect off), blue SCANNING, amber CONNECTING,
  green CONNECTED. Right side: robot name, or the target filter while searching.
* Second line: RSSI, negotiated MTU, connection interval (or what it is searching for).
* `mode` (schema name, red when `estop`), chips `E-STOP` / `LEASE` (a link client holds the
  control lease) / `PAD` (physical gamepad) / `CAN`.
* `pitch` in degrees and `bus` voltage come from live `TELEM` — they show `--` until a host
  enables streaming (`STREAM_CONFIG`); mode/lease/pad come from the robot's 1 Hz `STATUS`.
* E-stop banner replaces the robot block: *sent – waiting for robot*, *confirmed by robot*,
  *NO LINK – sends when robot connects*, *robot e-stopped – hold B 1 s to clear*, amber *CLEARING*.
* `host>robot` / `robot>host` message rates, `drop` / `crc` totals, host indicator (green =
  valid frame from the host in the last 1.5 s), bridge uptime (or the result of a clear).

**STATS screen**: forwarded/dropped counters by cause, CRC errors, notification-queue peak,
BLE connect/disconnect/failure counts and last disconnect reason, target filter, robot firmware
(after any `GET_INFO`), bridge version, free heap/PSRAM, and the last 6 `BRIDGE_LOG` lines.

## Design notes

* **Tasks** (all app tasks on core 1; NimBLE host + controller on core 0):
  `link` (prio 5) owns the router, e-stop logic and the serial port; `ble` (prio 4) does every
  blocking NimBLE call (scan, connect, discovery, subscribe, RSSI); `loop()` (prio 1) draws the
  screen and reads the buttons. The UI only reads a snapshot the link task publishes every 100 ms.
* **Robot → host**: the notify callback (NimBLE host task) copies each notification into a
  lock-free SPSC ring (64 × 512 B) and wakes the link task, which frames it to serial. Ring full
  → dropped + counted (`ring` on the STATS screen).
* **Host → robot**: the link task writes with `ble_gattc_write_no_rsp_flat` using cached
  handles (thread-safe, no NimBLE object lifetime issues), never above MTU − 3.
* Portable logic lives in `src/core/` (`jrs::bridge`, no Arduino/NimBLE) and is unit-tested by
  `tests/native/bridge_*_test.cpp`.

## Troubleshooting

| Symptom | Check |
|---------|-------|
| Header stays blue (SCANNING) | Robot powered and advertising? Already connected to another central (one client at a time)? Saved filter wrong — STATS screen shows `target`; send `BRIDGE_CONNECT ""` or use the probe's `connect`. |
| Header grey (IDLE) | Auto-connect was paused by `BRIDGE_DISCONNECT`: hold C 1 s or send `BRIDGE_CONNECT`. |
| Connects then drops repeatedly | STATS: last disconnect reason (0x208 = supervision timeout → range/interference; 0x213 = robot closed). `BRIDGE_LOG` says which setup step failed (service/characteristics/subscribe). |
| `pitch --` while connected | No live TELEM: the host must send `STREAM_CONFIG{enable=1}` (probe: `stream`). |
| Host gets `ST_BAD_LENGTH` | Message > MTU − 3; check MTU on screen (robot needs ≥ 160 to stream). |
| `drop` rising, `ser` cause | Serial TX saturated (921600 ≈ 90 KB/s); lower the TELEM rate (`divider`) or pause streaming during `DUMP`. |
| `crc` rising | Host framing bug or another program also has the port open. A few at boot/reset are normal. |
| Bridge resets when the host opens the port | DTR/RTS auto-reset; open with `dtr=False, rts=False`. |

## Runbook snippet (for docs/operations/RUNBOOK.md)

```text
Bridge (M5Stack Core2) — flash and verify
1. pio run -d bridge -t upload --upload-port /dev/cu.usbserial-XXXX
2. Screen: splash, then blue SCANNING -> amber CONNECTING -> green CONNECTED with robot name.
3. python3 bridge/tools/bridge_probe.py /dev/cu.usbserial-XXXX status   -> CONNECTED, mtu 517 (or the robot's max)
4. python3 bridge/tools/bridge_probe.py /dev/cu.usbserial-XXXX ping     -> PONG with rtt
5. E-stop check: tap A -> red banner -> "confirmed by robot"; robot mode estop. Hold B 1 s -> "e-stop cleared".
Read-only diagnostics: probe "monitor 10" (BRIDGE_STATUS/LOG stream), STATS screen (tap C).
```

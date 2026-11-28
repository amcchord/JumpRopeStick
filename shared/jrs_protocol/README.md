# jrs_protocol — shared wire contract

Header-only C++17 library shared by the robot firmware (`main/`), the M5Stack
Core2 bridge (`bridge/`), and the native tests (`tests/native/`). The Python
host tools (`tools/jrs/`) mirror it and are cross-checked by tests.

| Header | Contents |
|--------|----------|
| `include/jrs/protocol.h` | message types, header, payload structs, status/action codes, BLE UUIDs |
| `include/jrs/framing.h` | COBS + CRC-16 serial framing and a streaming `FrameDecoder` |
| `include/jrs/telemetry_schema.h` | **generated** from `shared/telemetry_schema.json` — do not edit |

How each consumer includes it:

* Robot (ESP-IDF): `main/CMakeLists.txt` adds `../shared/jrs_protocol/include`.
* Bridge (PlatformIO Arduino): `bridge/platformio.ini` adds `-I../shared/jrs_protocol/include`.
* Native tests: `tests/native/CMakeLists.txt`.

Rules: no Arduino/ESP-IDF includes, no heap allocation, every wire struct packed
and pinned with `static_assert`. Spec: [docs/protocol.md](../../docs/protocol.md),
[docs/telemetry.md](../../docs/telemetry.md).

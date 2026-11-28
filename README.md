# JumpRopeStick

A Bluetooth gamepad-controlled robot with articulated arms, running on an M5StickC Plus 2 (ESP32). Features CAN bus motor control for dual robot arms, servo-driven wheels, IMU-based self-righting and nose-down balancing, a WiFi web dashboard, and an on-device status display.

It is also a development platform for closed-loop experiments. A host script or LLM agent can do all of the following without WiFi:
* tune balance parameters at runtime;
* start trials and record standardized telemetry;
* flash new firmware.

It does this through an **M5Stack Core2 BLE bridge** plugged into the computer.
Current goals: robust nose-down balance, then arm motion while balancing, then jumping.

```
host (python -m jrs)  ──USB──▶  Core2 bridge  ──BLE──▶  robot       (or WiFi HTTP straight to the robot)
```

## Quick Start

```bash
git clone --recursive https://github.com/amcchord/JumpRopeStick.git && cd JumpRopeStick
cp main/secrets.example.h main/secrets.h            # WiFi credentials (optional)
tools/run_tests.sh                                  # host-side tests, no hardware needed
~/.platformio/penv/bin/pio run -e m5stickc-plus2 -t upload    # robot, over USB
~/.platformio/penv/bin/pio run -d bridge -t upload            # Core2 bridge, over USB
PYTHONPATH=tools python3 -m jrs info                # talk to the robot through the bridge
```

Step-by-step procedures, including the first flash, OTA, rollback and recovery, are in
[docs/operations/RUNBOOK.md](docs/operations/RUNBOOK.md). Agents should start with
[AGENTS.md](AGENTS.md).

## Features

- **Bluetooth Gamepad Control** -- Connect up to 4 controllers simultaneously via Bluepad32 (optimized for 8BitDo Pro 3)
- **CAN Bus Arm Motors** -- Dual RobStride RS-02 motors in position-profiled mode for precise arm positioning
- **Servo PPM Wheel Drive** -- Tank-style driving with expo curve, configurable slow mode (30% default), and exponential smoothing
- **IMU Tricks** -- Upside-down detection with automatic drive inversion, self-righting sequence, and nose-down PID balance
- **WiFi Web Dashboard** -- Real-time status page (polls `/status` at 4 Hz), log viewer, and a settings page for tuning motor parameters and button presets (persisted to NVS flash)
- **On-Device Display** -- 1.14" TFT LCD showing WiFi status, controller inputs, motor state, and system info at 5 Hz
- **Configurable Button Presets** -- Y/B/A buttons support four modes: Position hold, Forward 360, Backward 360, and Ground Slap
- **Home Preset Cycling** -- Four arm home positions (Front, Up, Back, L-Front/R-Back) with R2 trigger interpolation to target poses
- **BLE Control Link** -- BTstack GATT service next to the Bluepad32 gamepad host. A Core2 bridge forwards a compact binary protocol between USB serial and BLE ([docs/protocol.md](docs/protocol.md))
- **Safety for scripted control** -- Control lease with a 500 ms deadman, "human wins" gamepad override, latched e-stop (including an on-screen E-STOP on the bridge)
- **Runtime Params** -- Balance PID, poses, timings, and drive shaping are tunable over BLE or WiFi without reflashing; saved only on request
- **Standard Telemetry** -- 100 Hz, 43-field samples with units in the field names; a 60 s on-robot ring; live stream or download over BLE or WiFi; JSONL archive format and Markdown summaries for LLMs ([docs/telemetry.md](docs/telemetry.md))
- **OTA Updates** -- Two app slots with bootloader rollback; update over WiFi (`pio run -e m5stickc-plus2-ota -t upload`) or over BLE via the bridge

## Hardware

| Component | Details |
|-----------|---------|
| **MCU** | M5StickC Plus 2 (ESP32-PICO-V3-02, dual-core Xtensa LX6 @ 240 MHz) |
| **Flash / PSRAM** | 8 MB / 2 MB |
| **Display** | 1.14" TFT LCD, 135x240, ST7789V2 (SPI, RGB565) |
| **IMU** | MPU6886 (3-axis accelerometer + 3-axis gyroscope, I2C) |
| **Controller** | 8BitDo Pro 3 (Bluetooth Classic, TMR joysticks, Hall Effect triggers) |
| **Arm Motors** | RobStride RS-02 x2 (17 Nm max torque, 44 rad/s max speed, CAN bus) |
| **CAN Transceiver** | M5Stack Mini CAN Unit (TJA1051T, HY2.0-4P Grove connector) |
| **Wheel ESCs** | Standard RC ESCs driven via 50 Hz servo PPM |

### Pin Assignments

| Pin | Function | Notes |
|-----|----------|-------|
| G4 | HOLD | Must set HIGH to keep device powered on |
| G25 | Servo PPM Left Wheel | External header |
| G26 | Servo PPM Right Wheel | External header |
| G32 | CAN TX (TWAI) | Grove port yellow wire to Mini CAN Unit |
| G33 | CAN RX (TWAI) | Grove port white wire from Mini CAN Unit |
| G21 | I2C SDA | MPU6886 IMU + BM8563 RTC |
| G22 | I2C SCL | MPU6886 IMU + BM8563 RTC |
| G37 | Button A | Active LOW |
| G39 | Button B | Active LOW |
| G35 | Button C (Power) | Press >2 s to power on, >6 s to power off |

### CAN Bus Wiring

```
M5StickC Plus 2          Mini CAN Unit (TJA1051T)       RobStride Motor
  HY2.0-4P Port
  G32 (Yellow) -------> CAN_TX -----> CAN H ---------> CAN H
  G33 (White)  -------> CAN_RX -----> CAN L ---------> CAN L
  5V  (Red)    -------> VCC
  GND (Black)  -------> GND -------> GND -------------> GND
```

## Controls Reference

All controls are for the primary (first connected) gamepad.

### Driving

| Input | Action |
|-------|--------|
| Right stick Y | Forward / reverse drive |
| Right stick X | Steering (tank mix) |
| R1 (shoulder) | Hold for full speed (default is 30% slow mode) |

### Arm Control

| Input | Action |
|-------|--------|
| Left stick Y | Jog both arms forward / backward (velocity mode, up to 3 rad/s) |
| Left stick X | Spread arms apart -- positional difference between left and right (up to +/- PI rad) |
| R2 trigger | Interpolate from current home preset toward its trigger target |
| D-pad Up/Down | Fine-trim left arm position (+/- 0.01 rad per step, repeats while held) |
| D-pad Right/Left | Fine-trim right arm position (+/- 0.01 rad per step, repeats while held) |
| L1 | Cycle home presets: Front, Up, Back, L-Front/R-Back |
| L3 (stick click) | Smart return to nearest home position (direction-aware) |
| Sys | Set mechanical zero on both motors at current position |

### Button Presets (Y / B / A)

Each button can be configured to one of four modes via the web dashboard:

| Mode | Behavior |
|------|----------|
| **Position** | Hold button to move arms to a saved position; release to return |
| **Forward 360** | Single press adds a full forward rotation (+2 PI rad) |
| **Backward 360** | Single press adds a full backward rotation (-2 PI rad) |
| **Ground Slap** | Rapid 3-cycle oscillation of arms (+/- 0.10 rad) |

Default presets: Y = Up (-1.79 rad), B = Back (-3.54 rad), A = Front (0.0 rad).

### Special Moves

| Input | Action |
|-------|--------|
| Select | Self-righting sequence (arms sweep to push robot upright) |
| X | Toggle nose-down PID balance (tips forward onto nose, then balances with arms) |

## Architecture

JumpRopeStick runs on a dual-core ESP32 with a clear division of responsibilities:

- **CPU0** -- BTstack run loop (Bluepad32 gamepad host + the JRS BLE GATT server) and the drive FreeRTOS task (servo PPM output at 100 Hz)
- **CPU1** -- Main application loop (Arduino `setup()` / `loop()`): 100 Hz control, link dispatch, telemetry recording, WiFi, display

The main loop polls each module sequentially with no event bus or callback system between modules. This keeps the architecture simple and deterministic. Details, threading and memory: [docs/architecture.md](docs/architecture.md).

### Modules

| Module | File(s) | Purpose |
|--------|---------|---------|
| **Controller Manager** | `controller_manager.h/.cpp` | Bluepad32 wrapper, multi-controller state, dead zone, input normalization |
| **Drive Manager** | `drive_manager.h/.cpp` | Servo PPM output on a dedicated FreeRTOS task (CPU0, 100 Hz) with expo curve and smoothing |
| **Motor Manager** | `motor_manager.h/.cpp` | CAN bus (TWAI) driver for RobStride motors -- scan, enable, position commands, status polling |
| **Display Manager** | `display_manager.h/.cpp` | On-device LCD rendering via M5Unified double-buffered sprites at 5 Hz |
| **WiFi Manager** | `wifi_manager.h/.cpp` | Auto-connect and reconnect with exponential backoff (1 s to 30 s) |
| **Web Server** | `web_server.h/.cpp`, `web_ui.h` | HTTP server on port 80: dashboard (polls `/status` at 4 Hz), settings, log viewer, `/api/*` |
| **Settings Manager** | `settings_manager.h/.cpp` | NVS-persisted user settings (button presets, motor tuning parameters) |
| **RobStride Protocol** | `robstride_protocol.h` | CAN frame ID encoding, parameter addresses, and protocol constants |
| **Debug Log** | `debug_log.h/.cpp` | Severity-leveled serial logging (ERROR / WARN / INFO / DEBUG) |
| **IMU** | `imu.h/.cpp` | 100 Hz pitch / gyro rate / upside-down detection |
| **Arm Control** | `arm_control.h/.cpp` | D-pad trim, Sys zero, stick jog/spread, presets, R2 targets, Y/B/A actions, ground slap |
| **Self-Right / Nose-Down** | `self_right.h/.cpp`, `nose_down.h/.cpp` | Select and X state machines (balance PID) |
| **Robot Control** | `robot_control.h/.cpp` | Mode, e-stop / lease / OTA effects, active input (gamepad or link), telemetry recorder |
| **BLE Link** | `ble_link.h/.cpp`, `jrs_link.gatt` | BTstack GATT server for the Core2 bridge (next to Bluepad32) |
| **Link Service** | `link_service.h/.cpp`, `web_api.h/.cpp` | Link dispatcher over BLE and WiFi (`/api/*`) |
| **OTA Manager** | `ota_manager.h/.cpp` | Firmware updates over WiFi or the link, rollback confirmation |
| **Portable core** | `core/robot_*.h/.cpp` | Params registry, telemetry/event rings, dispatcher, lease, OTA session (host-tested in `tests/native`) |

## Project Structure

```
JumpRopeStick/
├── AGENTS.md / CLAUDE.md          # Rules for coding agents (start here)
├── WORKBOOK.md                    # Project map; docs/progress/ has current state, journal, decisions
├── main/                          # Robot firmware (ESP-IDF "main" component, Arduino as a component)
│   ├── main.c                     # Bluepad32/BTstack init (CPU0)
│   ├── sketch.cpp                 # Arduino setup/loop (CPU1) -- thin orchestrator
│   ├── core/                      # Portable robot logic (no Arduino/IDF; host-tested)
│   ├── imu, arm_control, self_right, nose_down, robot_control  # control modules
│   ├── ble_link, link_service, web_api, ota_manager            # BLE/WiFi link + OTA
│   ├── jrs_link.gatt(.h)          # BTstack GATT database (generated header committed)
│   ├── config.h, secrets.example.h
│   └── controller/drive/motor/display/wifi/web/settings managers, debug_log
├── bridge/                        # M5Stack Core2 BLE bridge firmware (own PlatformIO project)
├── shared/
│   ├── jrs_protocol/              # Header-only wire contract (robot, bridge, tests)
│   └── telemetry_schema.json      # Telemetry schema -- source of truth
├── tools/
│   ├── jrs/                       # Python host package + CLI (python -m jrs)
│   ├── examples/                  # balance_trial.py, param_sweep.py (closed-loop templates)
│   ├── codegen/                   # telemetry header generator
│   └── run_tests.sh               # all host-side checks
├── tests/native/, tests/python/   # C++ and Python tests (incl. end-to-end link harness)
├── telemetry/                     # Standardized runs (JSONL) + converted legacy logs
├── components/                    # Bluepad32, BTstack, Arduino (submodule), console helpers
├── docs/                          # protocol, telemetry, architecture, hardware, motors, controllers,
│                                  # operations/RUNBOOK.md, progress/
├── platformio.ini                 # m5stickc-plus2 (USB) and m5stickc-plus2-ota (WiFi OTA) envs
├── sdkconfig.defaults
└── partitions.csv                 # 2 x 3 MB OTA slots + rollback
```

## Building and Flashing

### Prerequisites

- [PlatformIO](https://platformio.org/) (CLI or IDE plugin)
- USB-C cable connected to the M5StickC Plus 2

### Clone

The project uses git submodules for Bluepad32, BTstack, and the Arduino ESP-IDF component. Clone with `--recursive`:

```bash
git clone --recursive https://github.com/amcchord/JumpRopeStick.git
cd JumpRopeStick
```

If you already cloned without `--recursive`:

```bash
git submodule update --init --recursive
```

### Build and Upload

```bash
# Build
pio run

# Upload firmware
pio run -t upload

# Monitor serial output (115200 baud)
pio device monitor
```

### Firmware Updates (OTA) and Partitions

The flash has two 3 MB app slots (`ota_0`, `ota_1`) with bootloader rollback.
**The first flash after switching to this partition table must be over USB**
(`pio run -e m5stickc-plus2 -t upload`); it writes the bootloader, partition
table and `otadata`. NVS keeps its old offset, so saved settings survive.

After that, update over WiFi with the host tool:

```bash
pio run -e m5stickc-plus2-ota -t upload --upload-port http://<robot-ip>
# = PYTHONPATH=tools python -m jrs ota --via wifi --host http://<robot-ip> .pio/build/m5stickc-plus2-ota/firmware.bin
```

Always pass `http://<ip>`: a bare IP (or `*.local`) in `upload_port` makes
PlatformIO silently switch to `espota`. OTA is only accepted while the robot
is idle (no state machine running); it stops the arm motors and blocks input.
A new image that does not run its main loop for ~15 s is rolled back on the
next reset. If `sdkconfig.m5stickc-plus2` predates
`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, delete it so the defaults apply.

### Runtime Params and the Link

Balance, self-right, drive and link tuning values are runtime params
(`main/core/robot_params.cpp`, defaults = `config.h`). They can be read and
set over the BLE link (Core2 bridge) or WiFi (`GET/POST /api/params`) and are
only written to NVS by `PARAM_STORE SAVE`. Protocol: [docs/protocol.md](docs/protocol.md),
telemetry: [docs/telemetry.md](docs/telemetry.md).

### Framework Note

This project uses the **ESP-IDF** framework with **Arduino added as a component** (not the Arduino framework directly). This is required because Bluepad32 replaces the standard ESP32 Bluetooth stack with BTstack, which is incompatible with Arduino-ESP32's built-in Bluetooth. The project is based on the [esp-idf-arduino-bluepad32-template](https://github.com/ricardoquesada/esp-idf-arduino-bluepad32-template).

## Configuration

### WiFi Credentials

Copy `main/secrets.example.h` to `main/secrets.h` (gitignored) and fill it in:

```cpp
#define WIFI_SSID        "your-ssid"
#define WIFI_PASSWORD    "your-password"
```

Without `secrets.h` the firmware builds and runs with WiFi disconnected; the BLE link still works.
WiFi can also be switched off at runtime (`wifi.enabled` param) to free the radio for Bluetooth.

### Motor Tuning

Default motor parameters in `main/config.h` (also adjustable at runtime via the web dashboard):

| Parameter | Default | Description |
|-----------|---------|-------------|
| `MOTOR_SPEED_LIMIT` | 25.0 rad/s | Max velocity during profiled moves |
| `MOTOR_PP_ACCELERATION` | 200.0 rad/s^2 | Acceleration / deceleration rate |
| `MOTOR_CURRENT_LIMIT` | 23.0 A | Motor current limit |

### Drive Tuning

| Parameter | Default | Description |
|-----------|---------|-------------|
| `DRIVE_EXPO` | 0.7 | Expo curve blend (0 = linear, 1 = full cubic) |
| `DRIVE_SLOW_MODE_SCALE` | 0.30 | Speed fraction in slow mode (hold R1 for full) |
| `DRIVE_SMOOTHING` | 0.15 | Exponential low-pass filter (0 = instant, 1 = max) |
| `DRIVE_UPDATE_MS` | 10 | Control loop period (100 Hz) |

### Pairing an 8BitDo Controller

1. Set the mode switch on the bottom of the controller to **A** (Android) or **D** (D-input)
2. Hold **Start + pairing button** until the LEDs flash rapidly
3. Bluepad32 will discover and connect the controller automatically

Most Bluetooth Classic gamepads are supported (Sony DualSense/DualShock, Nintendo Switch Pro, Xbox Wireless, etc.). See the [Bluepad32 docs](https://bluepad32.readthedocs.io/) for the full compatibility list.

### Web Dashboard

Once WiFi is connected, the device logs its IP address to serial. Open `http://<device-ip>/` in a browser to access:

- **Status page** -- Real-time controller inputs, motor positions, velocities, IMU pitch, system health (polled at 4 Hz)
- **Settings page** -- Adjust button preset positions and modes, motor speed/acceleration/current limits, and motor role assignments. Changes are saved to NVS flash and persist across reboots.

## Known Arm Positions

Reference positions in radians, in target space (the right motor's command is negated before sending). For raw motor values and the balance poses, see [docs/hardware.md](docs/hardware.md#arm-positions-and-sign-conventions).

| Position | Left | Right |
|----------|------|-------|
| Front | 0.00 | 0.00 |
| Straight Up | -1.79 | -1.79 |
| Back | -3.54 | -3.54 |
| Stand on Arms | 0.65 | -4.25 |
| Straight Down | 1.37 | -1.37 |

## Documentation

Detailed reference documentation is available in the `docs/` directory:

- **[architecture.md](docs/architecture.md)** -- System architecture, module communication, memory budget, and design decisions
- **[hardware.md](docs/hardware.md)** -- M5StickC Plus 2 pin map, power management, display specs, IMU details, and datasheets
- **[controllers.md](docs/controllers.md)** -- 8BitDo Pro 3 pairing, Bluepad32 API, controller data ranges, and WiFi/BT coexistence notes
- **[robstride_motors.md](docs/robstride_motors.md)** -- RobStride RS-02 specs, CAN frame format, control modes, TWAI configuration, and error codes
- **[protocol.md](docs/protocol.md)** -- BLE/serial/WiFi link protocol, lease and e-stop semantics, bridge behaviour
- **[telemetry.md](docs/telemetry.md)** -- Telemetry schema, units and sign conventions, JSONL run format, legacy conversion
- **[operations/RUNBOOK.md](docs/operations/RUNBOOK.md)** -- Flashing, OTA, rollback, bridge bring-up, recovery
- **[bridge/README.md](bridge/README.md)** -- Core2 bridge: build, buttons, screen legend, troubleshooting
- **[telemetry/README.md](telemetry/README.md)** -- Where runs live and how to read them (people and LLMs)

## Host Tools and Closed-Loop Testing

```bash
export PYTHONPATH=tools JRS_PORT=/dev/cu.usbserial-XXXX     # bridge port (see RUNBOOK §2)
python3 -m jrs info                                          # firmware, schema hash, telemetry ring
python3 -m jrs param list nd.                                # balance params
python3 -m jrs stream --seconds 20 -o telemetry/runs/$(date +%F_%H%M)_idle.jsonl --summary
python3 -m jrs download -o telemetry/runs/$(date +%F_%H%M)_last60s.jsonl
python3 -m jrs telemetry summarize telemetry/legacy/2026-02-07_nose_down_balance.jsonl
python3 tools/examples/balance_trial.py --sim --seconds 10 --set nd.kp=1.5   # try it with no hardware
```

Every command also works over WiFi (`--via wifi --host <ip>`) or against the built-in simulator (`--via sim`).
BLE needs `pyserial` (`pip install -r tools/requirements.txt`, or use `~/.platformio/penv/bin/python`).

## License

MIT

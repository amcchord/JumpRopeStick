# Runbook

Exact procedures for building, flashing, updating, and talking to the robot
(M5StickC Plus 2) and the BLE bridge (M5Stack Core2). Run commands from the
repository root. Shorthands used below:

```bash
PIO=~/.platformio/penv/bin/pio
jrs() { PYTHONPATH=tools tools/.venv/bin/python -m jrs "$@"; }   # see §3; works in zsh and bash
```

Safety: the arms are 17 N·m motors. Before any step that can move them, put
the robot on a stand or the floor with clear space, and keep the bridge's
**E-STOP** (touch button A) in reach.

## 0. Toolchain health

```bash
$PIO --version                                                      # PlatformIO Core 6.1.x
~/.platformio/penv/bin/python -c "import click; print(click.__version__)"   # must be 8.1.x
```

* **esptool crash `ParamType.get_metavar() missing … 'ctx'`** → click too new
  for the bundled esptool: `~/.platformio/penv/bin/pip install "click==8.1.8"`.
* **`NotADirectoryError: … managed_components/.DS_Store`** → Finder metadata
  breaks the ESP-IDF component manager:
  `find . -name .DS_Store -not -path './.git/*' -delete`.
* Fresh clone: `git submodule update --init --recursive`, then
  `cp main/secrets.example.h main/secrets.h` and fill in WiFi.
* `Error … No such option: --ng` / `esp-idf-size exited with code 2` at the end
  of a build is harmless: the optional size report tool doesn't accept a flag
  the platform passes. The build still succeeds.
* Library versions are pinned exactly in both `platformio.ini` files. After
  changing them, `rm -rf .pio/libdeps/<env>` (or `bridge/.pio/libdeps`) and rebuild.
* After changing `sdkconfig.defaults`, delete the generated
  `sdkconfig.m5stickc-plus2` (and `sdkconfig.m5stickc-plus2-ota`) so the
  defaults apply.

## 1. Host-side checks (no hardware)

```bash
tools/run_tests.sh              # codegen check, native C++ tests, Python tests (incl. end-to-end harness)
tools/run_tests.sh --firmware   # + robot and bridge firmware builds
```

## 2. Identify the serial ports

Both boards are ESP32s behind USB-UART chips (robot: CH9102; Core2: CP2104
or CH9102), so their port names look alike. Plug them in **one at a time** the
first time and note each name:

```bash
$PIO device list            # look for /dev/cu.usbserial-* or /dev/cu.wchusbserial*
```

Below, `ROBOT_PORT` and `BRIDGE_PORT` are those names.

## 3. Host tools setup (once)

```bash
python3 -m venv tools/.venv && tools/.venv/bin/pip install -r tools/requirements.txt   # pyserial
jrs --help
export JRS_PORT=$BRIDGE_PORT      # default bridge port for every jrs command
```

## 4. First flash of the robot (USB, required once)

This release changes the partition table (two OTA slots) and the bootloader
(rollback). The first flash must be over USB. NVS stays at its old offset,
so saved button presets and motor tuning survive.

```bash
$PIO run -e m5stickc-plus2 -t upload --upload-port $ROBOT_PORT
$PIO device monitor -p $ROBOT_PORT -b 115200        # Ctrl-C to exit
```

Expect in the boot log: the running partition `ota_0`, telemetry/event ring
sizes, free heap and PSRAM after init, BLE advertising as `JRS-XXXX`, and the
WiFi IP if `main/secrets.h` is set. Then check that the gamepad, driving,
arms, Y/B/A, Select and X behave as before.

## 5. Flash and verify the bridge (Core2)

```bash
$PIO run -d bridge -t upload --upload-port $BRIDGE_PORT
```

1. Screen: splash, then blue **SCANNING**, amber **CONNECTING**, and green **CONNECTED** with the
   robot name, RSSI, MTU (517 expected) and the connection interval.
2. `jrs bridge status` should show `state CONNECTED`, the robot name, and an MTU.
3. `jrs info` should show the robot firmware version, `schema_hash 6B2C7583`, and the ring capacity.
4. `jrs ping -n 5` should give an RTT in the tens of milliseconds.
5. E-stop check: tap **A**. A red banner appears, then "confirmed by robot", and the
   robot shows e-stop. Hold **B** for 1 s and the screen shows "e-stop cleared".

The bridge's USB serial carries binary frames only. A text serial monitor
shows garbage; that is expected. Diagnostics come as `BRIDGE_LOG` frames:
`python3 bridge/tools/bridge_probe.py $BRIDGE_PORT monitor 10`.

## 6. Talking to the robot

```bash
jrs info                                   # firmware, schema, ring state
jrs param list nd.                         # balance params (read-only, safe)
jrs stream --seconds 10 -o telemetry/runs/$(date +%F_%H%M)_idle.jsonl --summary
jrs download -o telemetry/runs/$(date +%F_%H%M)_last60s.jsonl --summary   # ~60 s ring
jrs events
jrs --via wifi --host <robot-ip> info      # same commands over WiFi
```

Motion (robot set up safely, E-STOP in reach):

```bash
jrs param set nd.kp 1.2                    # applies now; NOT saved
tools/.venv/bin/python tools/examples/balance_trial.py --via ble --seconds 15 --set nd.kp=1.2
jrs estop ; jrs clear-estop
jrs param save                             # persist current params (refused while anything moves)
jrs param defaults                         # back to compiled defaults (not saved)
```

## 7. Firmware update over the air

Preconditions: §4 done once; robot **idle** (no state machine running).

### WiFi

```bash
$PIO run -e m5stickc-plus2-ota -t upload --upload-port http://<robot-ip>
#   or: jrs ota --via wifi --host <robot-ip> .pio/build/m5stickc-plus2/firmware.bin
```

Always pass `http://<ip>` to `--upload-port`. A bare IP or `*.local` makes
PlatformIO silently switch to `espota`.

### BLE via the bridge (no WiFi needed)

```bash
$PIO run -e m5stickc-plus2
jrs ota .pio/build/m5stickc-plus2/firmware.bin --wait 60
```

This takes noticeably longer than WiFi: about 1.6 MB at BLE throughput, with progress shown.

### Verify and roll back

1. After the reboot, `jrs info` should show the new `fw_version`, and the boot log should show the other slot.
   About 15 s after boot the log should say the image was marked valid.
2. Rollback test: OTA a build and power-cycle the robot **within 15 s of boot**.
   It should come back on the previous slot and the previous `fw_version`.
3. A bad image or SHA mismatch is rejected before the boot slot changes
   (WiFi: HTTP 400; BLE: `ACK(ST_FAILED)`). OTA while busy is refused
   (WiFi: HTTP 409; BLE: `ST_NOT_ALLOWED`).

## 8. Recovery

* Robot won't boot after OTA: power-cycle it twice. Rollback returns it to the last
  valid slot. If that fails, flash over USB (§4).
* Force booting `ota_0` with a USB flash: §4 always rewrites `otadata`.
* Full erase (loses NVS settings and params):
  `~/.platformio/penv/bin/python ~/.platformio/packages/tool-esptoolpy/esptool.py --port $ROBOT_PORT erase_flash`,
  then §4.
* Bridge stuck: hold C for 1 s to force a reconnect. Use `jrs bridge disconnect` / `connect`
  to stop or restart auto-connect. Power-cycle the Core2 as a last resort.

## 9. Read-only diagnostics

* Robot: `$PIO device monitor -p $ROBOT_PORT -b 115200`. It shows boot log, loop
  timing every 2 s, and heap.
* Robot web dashboard: `http://<robot-ip>/` (status), `/settings`, `/log`;
  JSON at `/status`, `/api/info`, `/api/params`, `/api/events`.
* Bridge: STATS screen (tap C) shows drop counters, disconnect reason and BLE write
  back-pressure. `bridge/tools/bridge_probe.py $BRIDGE_PORT status|monitor`.
* Telemetry health: STATUS `telem_dropped` and seq gaps in
  `jrs telemetry summarize <run>`.

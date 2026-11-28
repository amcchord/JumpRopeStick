# Runbook

Exact procedures for building, flashing, updating, and talking to the robot
and the Core2 bridge. Commands run from the repository root unless noted.
`PIO=~/.platformio/penv/bin/pio`.

## 0. Toolchain health

```bash
~/.platformio/penv/bin/pio --version          # PlatformIO Core 6.1.x
~/.platformio/penv/bin/python -c "import click; print(click.__version__)"   # must be < 8.2 (8.1.8)
```

* **esptool crash `ParamType.get_metavar() missing … 'ctx'`** → click is too
  new for the bundled esptool: `~/.platformio/penv/bin/pip install "click==8.1.8"`.
* **`NotADirectoryError: … managed_components/.DS_Store`** → Finder metadata
  breaks the ESP-IDF component manager:
  `find . -name .DS_Store -not -path './.git/*' -delete`.
* Fresh clone: `git submodule update --init --recursive`, copy
  `main/secrets.example.h` → `main/secrets.h` and fill in WiFi.

## 1. Host-side checks (no hardware)

```bash
tools/run_tests.sh              # telemetry codegen check, native C++ tests, Python tests
tools/run_tests.sh --firmware   # + robot and bridge firmware builds
```

<!-- Sections 2+ are completed during integration with the exact commands from
     the robot, bridge, and host-tool workstreams. -->

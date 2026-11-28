#!/usr/bin/env bash
# Run every host-side check. Usage:
#   tools/run_tests.sh            # codegen check + native C++ tests + Python tests
#   tools/run_tests.sh --firmware # ...plus robot and bridge firmware builds (slow)
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$(pwd)
PIO=${PIO:-$HOME/.platformio/penv/bin/pio}
PY=${PYTHON:-python3}

step() { printf '\n==== %s ====\n' "$*"; }

step "telemetry header up to date"
"$PY" tools/codegen/gen_telemetry_schema.py --check

step "native C++ tests"
cmake -S tests/native -B build/native -DCMAKE_BUILD_TYPE=Debug >/dev/null
cmake --build build/native -j 8
ctest --test-dir build/native --output-on-failure

if [ -d tests/python ]; then
  step "Python tests"
  PYTHONPATH="$ROOT/tools${PYTHONPATH:+:$PYTHONPATH}" "$PY" -m unittest discover -s tests/python -t tests/python -v 2>&1 | tail -n 40
  # re-run quietly to get a reliable exit status
  PYTHONPATH="$ROOT/tools${PYTHONPATH:+:$PYTHONPATH}" "$PY" -m unittest discover -s tests/python -t tests/python >/dev/null 2>&1
fi

if [ "${1:-}" = "--firmware" ]; then
  step "robot firmware (M5StickC Plus2)"
  "$PIO" run -e m5stickc-plus2
  if [ -f bridge/platformio.ini ]; then
    step "bridge firmware (M5Stack Core2)"
    "$PIO" run -d bridge
  fi
fi

step "all checks passed"

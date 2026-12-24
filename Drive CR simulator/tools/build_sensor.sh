#!/bin/sh
# Builds tools/sensor/sensor.c and writes it, as base64, into src/sensor_wasm.js.
# Needs clang with the wasm32 target (the Emscripten SDK has it): CLANG=/path/to/emsdk/upstream/bin/clang tools/build_sensor.sh
set -e
cd "$(dirname "$0")/.."
CLANG="${CLANG:-clang}"
TMP="$(mktemp -d)"
"$CLANG" --target=wasm32 -O3 -msimd128 -nostdlib -fno-builtin -Wl,--no-entry -Wl,--export=sensor_plain -Wl,--export=sensor_blur -Wl,--export=__heap_base -Wl,--export-memory -Wl,--strip-all -o "$TMP/sensor.wasm" tools/sensor/sensor.c
{
  echo "// Made by tools/build_sensor.sh from tools/sensor/sensor.c. Do not edit."
  printf "self.SENSOR_WASM_B64 = '"
  base64 < "$TMP/sensor.wasm" | tr -d '\n'
  printf "';\n"
} > src/sensor_wasm.js
rm -rf "$TMP"
ls -l src/sensor_wasm.js

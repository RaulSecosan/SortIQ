#!/bin/bash
# Build the same PlatformIO sources with an already installed Arduino ESP32 core.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT="$PWD"
CLI="${ARDUINO_CLI:-/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli}"
FQBN='esp32:esp32:esp32s3:FlashSize=16M,FlashMode=qio,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB,USBMode=hwcdc,CDCOnBoot=cdc,UploadSpeed=115200'
BUILD="$ROOT/.pio/offline/build"
SKETCH="$ROOT/.pio/offline/SmartBin"
mkdir -p "$BUILD" "$SKETCH"
cp src/main.cpp "$SKETCH/SmartBin.ino"
cp include/*.h "$SKETCH/"
"$CLI" compile --fqbn "$FQBN" --build-path "$BUILD" "$SKETCH"
if [[ "${1:-}" == "upload" ]]; then
  PORT="${2:-}"
  if [[ -z "$PORT" ]]; then
    echo 'Specify the USB port, e.g. scripts/offline-macos.sh upload /dev/cu.usbmodem1234561' >&2
    exit 2
  fi
  "$CLI" upload --fqbn "$FQBN" --port "$PORT" --input-dir "$BUILD" "$SKETCH"
fi

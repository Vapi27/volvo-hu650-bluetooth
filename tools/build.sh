#!/bin/bash
# Build the firmware and write two images to dist/:
#   *_usb.bin  bootloader @0x1000, partition table @0x8000, app @0x10000, to flash
#              from 0x0 with tools/flash.sh (USB). Needed once per board.
#   *_ota.bin  the app alone: for the web page's update (http://192.168.4.1).
# Usage: tools/build.sh            English web page
#        HU650_LANG=fr tools/build.sh   French web page
#
# Needs the Xtensa Rust toolchain (espup install) and ldproxy (cargo install ldproxy).
# The first build downloads ESP-IDF v5.5.5 to ~/.espressif.
#
# Refuses to finish if the version inside the binary differs from the one asked
# for: esp-idf-sys only re-reads sdkconfig.defaults when its build dir is gone, and
# a stale version string once made a flashed image look like a failed one.
set -euo pipefail
cd "$(dirname "$0")/.."
[ -f "${ESPUP_EXPORT:-$HOME/export-esp.sh}" ] && . "${ESPUP_EXPORT:-$HOME/export-esp.sh}"

GIT=$(git rev-parse --short HEAD 2>/dev/null || echo nogit)
WANT=$(sed -n 's/^CONFIG_APP_PROJECT_VER="\(.*\)"$/\1/p' sdkconfig.defaults)
CARGO_VER=$(sed -n 's/^version = "\(.*\)"$/\1/p' Cargo.toml | head -1)
echo "version wanted: $WANT (Cargo.toml $CARGO_VER), source $GIT"
[ "$WANT" = "$CARGO_VER" ] || { echo "XX sdkconfig.defaults and Cargo.toml disagree"; exit 1; }

# A cached sdkconfig with another version means esp-idf-sys will not re-read ours.
CACHE=$(ls -d target/xtensa-esp32-espidf/release/build/esp-idf-sys-*/out/sdkconfig 2>/dev/null | head -1 || true)
if [ -n "$CACHE" ] && ! grep -q "CONFIG_APP_PROJECT_VER=\"$WANT\"" "$CACHE"; then
  echo "!! cached sdkconfig has another version -- removing the esp-idf-sys build dir"
  rm -rf target/xtensa-esp32-espidf/release/build/esp-idf-sys-*
fi

HU650_GIT="$GIT" cargo build --release
ELF=target/xtensa-esp32-espidf/release/hu650-bt
[ -f "$ELF" ] || { echo "XX no ELF"; exit 1; }

IDF="${IDF_DIR:-$HOME/.espressif/esp-idf/v5.5.5}"
PY=$(ls "$HOME"/.espressif/python_env/idf5.5_py3*_env/bin/python 2>/dev/null | head -1)
[ -d "$IDF" ] && [ -n "$PY" ] || { echo "XX ESP-IDF v5.5.5 not found in ~/.espressif (set IDF_DIR)"; exit 1; }
OUT=$(ls -td target/xtensa-esp32-espidf/release/build/esp-idf-sys-*/out | head -1)
BOOT="$OUT/build/bootloader/bootloader.bin"
[ -f "$BOOT" ] || { echo "XX bootloader not found at $BOOT"; exit 1; }

mkdir -p dist
"$PY" -m esptool --chip esp32 elf2image --flash_mode dio --flash_freq 40m --flash_size 4MB -o dist/app.bin "$ELF"
"$PY" "$IDF/components/partition_table/gen_esp32part.py" partitions.csv dist/partitions.bin

"$PY" - "$WANT" <<'PYEOF'
import sys
want = sys.argv[1]
d = open('dist/app.bin', 'rb').read()
v = d[0x30:0x50].split(b'\0')[0].decode()
size = len(d)
slot = 0x1F0000  # partitions.csv: ota_0 / ota_1
print(f"version in binary: {v}   wanted: {want}   app size: {size} B ({size*100//slot} % of a {slot//1024} KB slot)")
if v != want:
    sys.exit("XX the binary does not carry the requested version: do not flash it")
if size > slot:
    sys.exit("XX app larger than its OTA slot")
if b"HU650-BT firmware image" not in d:
    sys.exit("XX image tag missing: the web page would refuse this image")
PYEOF

NAME="hu650-bt_v${WANT}_${GIT}_usb.bin"
OTA="hu650-bt_v${WANT}_${GIT}_ota.bin"
"$PY" -m esptool --chip esp32 merge_bin -o "dist/$NAME" --flash_mode dio --flash_freq 40m --flash_size 4MB \
  0x1000 "$BOOT" 0x8000 dist/partitions.bin 0x10000 dist/app.bin
cp dist/app.bin "dist/$OTA"
echo "USB image (tools/flash.sh): dist/$NAME"
echo "WiFi update (web page):     dist/$OTA"

#!/bin/bash
# Flash a merged image (bootloader + partitions + app) to the ESP32 over USB.
# Usage: tools/flash.sh [image.bin] [port]
# Goes through tools/flash_safe.py: 16 KB chunks with an MD5 check per chunk, which
# also works on the flash chips that ignore block erase, and with the macOS CP210x
# serial fixes. With a normal board and driver this does the same job:
#   esptool --chip esp32 write_flash 0x0 dist/hu650-bt_v..._usb.bin
# Never pipe the flasher into head or tail: SIGPIPE stops it mid-write.
set -euo pipefail
cd "$(dirname "$0")/.."
IMG="${1:-$(ls -t dist/hu650-bt_v*_usb.bin 2>/dev/null | head -1 || true)}"
case "$IMG" in
  *_ota.bin) echo "$IMG is the WiFi update image (app only): flash the *_usb.bin over USB"; exit 1 ;;
  "") echo "no dist/hu650-bt_v*_usb.bin: run tools/build.sh first"; exit 1 ;;
esac
PORT="${2:-$(ls /dev/cu.usbserial-* /dev/cu.wchusbserial* /dev/cu.SLAB_USBtoUART /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1 || true)}"
[ -n "$PORT" ] || { echo "no ESP32 serial port found: give it as the second argument"; exit 1; }
# Any Python with esptool 4.x: the one ESP-IDF installed, or PYTHON=...
PY="${PYTHON:-$(ls "$HOME"/.espressif/python_env/idf5*_env/bin/python 2>/dev/null | tail -1 || true)}"
PY="${PY:-python3}"
"$PY" -c 'import esptool' 2>/dev/null || { echo "$PY has no esptool: pip install 'esptool<5', or set PYTHON"; exit 1; }
echo "flashing $IMG to $PORT"
"$PY" -I tools/flash_safe.py "$IMG" "$PORT"

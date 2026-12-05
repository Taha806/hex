#!/bin/bash
# Builds the firmware, flashes it to the board over USB-C, sets the board's clock from this
# computer, then opens the serial log so you can watch it start up (Ctrl-] to quit the log).
#
#   scripts/flash_device.sh              normal build
#   scripts/flash_device.sh --no-audio   no speaker and no sounds (the mics still listen)
#   scripts/flash_device.sh /dev/ttyACM0 pick the port yourself
#
# It needs ESP-IDF 5.5. If yours isn't in ~/esp/esp-idf, set IDF_PATH first, or run
# `. $IDF_PATH/export.sh` yourself and use idf.py directly (see README.md).
set -euo pipefail
cd "$(dirname "$0")/../firmware"
if ! command -v idf.py >/dev/null; then
    . "${IDF_PATH:-$HOME/esp/esp-idf}/export.sh" >/dev/null
fi

BUILD=(-B build)
if [ "${1:-}" = "--no-audio" ]; then
    BUILD=(-B build-noaudio -DHEX_NO_AUDIO=1)
    shift
fi

# The board shows up as /dev/cu.usbmodem* on macOS and /dev/ttyACM* on Linux
PORT="${1:-$(ls /dev/cu.usbmodem* /dev/ttyACM* 2>/dev/null | head -1 || true)}"
if [ -z "$PORT" ]; then
    echo "No board found on USB. Plug it in with a USB-C cable that carries data (some are charge-only)."
    echo "If it still doesn't show up: hold BOOT, plug it in (or press PWR), let go of BOOT, and try again."
    exit 1
fi

echo "Flashing $PORT"
idf.py "${BUILD[@]}" -p "$PORT" build flash
python3 ../scripts/sync_clock.py --port "$PORT" || echo "(clock not set: run scripts/sync_clock.py once it's up)"
idf.py "${BUILD[@]}" -p "$PORT" monitor --no-reset

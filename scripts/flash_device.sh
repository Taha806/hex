#!/bin/bash
# Build the firmware and flash it to the board on USB-C, set its clock from this Mac, then show its log.
# Usage: scripts/flash_device.sh [--no-audio | --personal] [port]   (Ctrl-] quits the log)
#   --no-audio: no speaker, no sounds (the mics still listen)
#   --personal: no-audio, and the classic first boot (a ball bouncing on a white screen, ...)
set -euo pipefail
cd "$(dirname "$0")/../firmware"
# (ESP-IDF's Python environment is tied to the Python it was set up with: if the system Python has moved on
# since, use the environment that's there)
if [ -z "$IDF_PYTHON_ENV_PATH" ]; then
  for env in ~/.espressif/python_env/idf5.5_py3.*_env; do [ -x "$env/bin/python" ] && export IDF_PYTHON_ENV_PATH="$env"; done
fi
. ~/esp/esp-idf/export.sh >/dev/null
BUILD=(-B build)
if [ "${1:-}" = "--no-audio" ]; then
    BUILD=(-B build-noaudio -DHEX_NO_AUDIO=1)
    shift
elif [ "${1:-}" = "--personal" ]; then
    BUILD=(-B build-personal -DHEX_NO_AUDIO=1 -DHEX_CLASSIC_BOOT=1)
    shift
fi
PORT="${1:-$(ls /dev/cu.usbmodem* 2>/dev/null | head -1)}"
if [ -z "$PORT" ]; then
    echo "No board found on USB. Plug it in with a data USB-C cable."
    echo "If it still doesn't show up: hold BOOT, plug it in (or press PWR), release BOOT, try again."
    exit 1
fi
# a log left open from the last flash (in another tab) holds the port: close it first
if pkill -f "monitor.* -p $PORT" 2>/dev/null; then echo "(closed the log left open from the last flash)"; sleep 1; fi
echo "Flashing $PORT${BUILD[2]:+ (${BUILD[1]#build-} build)}"
idf.py "${BUILD[@]}" -p "$PORT" build flash
python ../scripts/sync_clock.py --port "$PORT" || echo "(clock not set: run scripts/sync_clock.sh once it's up)"
idf.py "${BUILD[@]}" -p "$PORT" monitor --no-reset

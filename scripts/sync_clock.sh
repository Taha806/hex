#!/bin/bash
# Set Hex's clock (time, time zone, optionally --12h / --24h) from this Mac over USB.
# Usage: scripts/sync_clock.sh [--24h | --12h] [--port /dev/cu.usbmodemXXXX]
set -euo pipefail
# (ESP-IDF's Python environment is tied to the Python it was set up with: if the system Python has moved on
# since, use the environment that's there)
if [ -z "$IDF_PYTHON_ENV_PATH" ]; then
  for env in ~/.espressif/python_env/idf5.5_py3.*_env; do [ -x "$env/bin/python" ] && export IDF_PYTHON_ENV_PATH="$env"; done
fi
. ~/esp/esp-idf/export.sh >/dev/null  # (its Python has pyserial)
exec python "$(dirname "$0")/sync_clock.py" "$@"

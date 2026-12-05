#!/usr/bin/env python3
"""Sets Hex's clock from this computer over the USB-C cable, no internet needed.

It sends the time (in UTC) and this computer's time-zone rule, so the board can switch
to and from summer time by itself. You can also pick the clock format:

    python3 scripts/sync_clock.py                 # time and time zone; the format stays as it is
    python3 scripts/sync_clock.py --24h           # ...and switch to 24-hour time (or --12h)
    python3 scripts/sync_clock.py --port /dev/ttyACM0

The board keeps time in its RTC chip for as long as it has any power (USB or battery),
and it also sets itself over Wi-Fi once you've given it a network, so you mostly only
need this the first time, or after the battery has gone completely flat.
flash_device.sh runs it after every flash.

What it actually sends is one line on the serial port, `time <unix> <TZ rule> [12|24]`,
which you could just as well type into a serial monitor. It needs pyserial
(pip install pyserial). The time zone comes from /etc/localtime, so this works on
macOS and Linux; on Windows it falls back to a fixed offset.
"""
import argparse
import glob
import re
import sys
import time

import serial


def tz_rule():
    """This computer's time zone as a POSIX TZ rule, e.g. GMT0BST,M3.5.0/1,M10.5.0.

    Modern zone files (TZif version 2 and up) end with exactly that rule on their last line,
    which is the format the ESP32's C library understands."""
    try:
        with open("/etc/localtime", "rb") as f:
            data = f.read()
        if data[:4] == b"TZif" and data[4:5] >= b"2":
            rule = data.rstrip(b"\n").rsplit(b"\n", 1)[-1].decode("ascii")
            if rule and " " not in rule:
                return rule
    except (OSError, UnicodeDecodeError):
        pass
    # No usable zone file: send today's offset as a fixed zone. It won't follow summer time.
    off = -(time.altzone if time.localtime().tm_isdst > 0 else time.timezone)
    sign = "-" if off >= 0 else "+"  # POSIX offsets count west
    return f"UTC{sign}{abs(off) // 3600}:{abs(off) % 3600 // 60:02d}"


def open_port(port):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.1
    # Open it the way `idf.py monitor --no-reset` does, so the board doesn't restart. The
    # USB serial chip resets the ESP32 when RTS is on while DTR is off, so we start with both
    # on (as the OS does when it opens the port) and then release RTS before DTR.
    s.rts = s.dtr = True
    s.open()
    s.rts = False
    s.dtr = False
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: the first /dev/cu.usbmodem* or /dev/ttyACM*)")
    fmt = ap.add_mutually_exclusive_group()
    fmt.add_argument("--24h", dest="h24", action="store_const", const="24", help="show 24-hour time")
    fmt.add_argument("--12h", dest="h24", action="store_const", const="12", help="show 12-hour time")
    ap.add_argument("--wait", type=float, default=12.0, help="seconds to wait for the board (default 12)")
    args = ap.parse_args()

    tz = tz_rule()
    h24 = args.h24  # None: the board keeps the format it already has
    deadline = time.time() + args.wait
    problem = "no board on USB"
    # Right after a flash the board is still restarting, so keep trying until --wait runs out
    while time.time() < deadline:
        ports = sorted(glob.glob("/dev/cu.usbmodem*")) + sorted(glob.glob("/dev/ttyACM*"))
        port = args.port or next(iter(ports), None)
        if not port:
            time.sleep(0.5)
            continue
        try:
            with open_port(port) as s:
                seen, next_send = b"", 0.0
                while time.time() < deadline:
                    # Send it again every 1.5 s until the board answers "clock set": the first
                    # tries can land while it's still booting and get lost
                    if time.time() >= next_send:
                        line = f"time {time.time():.3f} {tz}" + (f" {h24}" if h24 else "") + "\n"
                        s.write(line.encode())
                        s.flush()
                        next_send = time.time() + 1.5
                    seen = (seen + s.read(512))[-4096:]
                    if b"clock set" in seen:
                        done = seen[seen.rfind(b"clock set"):].split(b"\n")[0].decode(errors="replace")
                        print("Hex: " + re.sub(r"\x1b\[[0-9;]*m", "", done).strip())
                        return
                problem = "it didn't answer: is Hex's firmware on it? (scripts/flash_device.sh)"
        except (serial.SerialException, OSError) as e:  # the port vanished mid-restart: open it again
            problem = str(e)
            time.sleep(0.5)
    sys.exit(f"Couldn't set the clock: {problem}")


if __name__ == "__main__":
    main()

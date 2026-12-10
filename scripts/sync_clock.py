#!/usr/bin/env python3
"""Set Hex's clock from this Mac, over the USB-C cable. No internet involved.

Sends the time (UTC) and this Mac's time-zone rule (so the pet switches to and
from summer time by itself), and optionally the clock format:

    scripts/sync_clock.sh                 # time, time zone, and the studio's 12/24-hour choice
    scripts/sync_clock.sh --24h           # ...or say which: 24-hour (or --12h)
    scripts/sync_clock.sh --port /dev/cu.usbmodem1101

The board keeps the time in its RTC chip for as long as it has power (USB or
battery), so this is only needed after the battery has gone completely flat,
or to change the format. flash_device.sh runs it after every flash.
"""
import argparse
import glob
import re
import subprocess
import sys
import time

import serial


def tz_rule():
    """This Mac's POSIX TZ rule, e.g. GMT0BST,M3.5.0/1,M10.5.0 (the last line of a TZif v2+ zone file)."""
    try:
        with open("/etc/localtime", "rb") as f:
            data = f.read()
        if data[:4] == b"TZif" and data[4:5] >= b"2":
            rule = data.rstrip(b"\n").rsplit(b"\n", 1)[-1].decode("ascii")
            if rule and " " not in rule:
                return rule
    except (OSError, UnicodeDecodeError):
        pass
    # fallback: today's offset, fixed (it won't follow summer time)
    off = -(time.altzone if time.localtime().tm_isdst > 0 else time.timezone)
    sign = "-" if off >= 0 else "+"  # POSIX offsets count west
    return f"UTC{sign}{abs(off) // 3600}:{abs(off) % 3600 // 60:02d}"


def studio_format():
    """The 12/24-hour format picked in Hex Studio, if it has been run on this Mac."""
    try:
        out = subprocess.run(["defaults", "read", "local.deskpet.studio", "deskpet.clock"],
                             capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r'"clock\.24h"\s*=\s*"?([0-9.]+)', out)
    return None if not m else ("24" if float(m.group(1)) >= 0.5 else "12")


def open_port(port):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.1
    # Like `idf.py monitor --no-reset`. RTS asserted while DTR isn't is what resets the
    # chip, so: both asserted on opening (as the OS does), then let go of RTS first.
    s.rts = s.dtr = True
    s.open()
    s.rts = False
    s.dtr = False
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: the first /dev/cu.usbmodem*)")
    fmt = ap.add_mutually_exclusive_group()
    fmt.add_argument("--24h", dest="h24", action="store_const", const="24", help="show 24-hour time")
    fmt.add_argument("--12h", dest="h24", action="store_const", const="12", help="show 12-hour time")
    ap.add_argument("--wait", type=float, default=12.0, help="seconds to wait for the board (default 12)")
    args = ap.parse_args()

    tz = tz_rule()
    h24 = args.h24 or studio_format()  # (neither: the board keeps its own)
    deadline = time.time() + args.wait
    problem = "no board on USB"
    while time.time() < deadline:  # right after a flash the board is still restarting: keep trying
        port = args.port or next(iter(sorted(glob.glob("/dev/cu.usbmodem*"))), None)
        if not port:
            time.sleep(0.5)
            continue
        try:
            with open_port(port) as s:
                seen, next_send = b"", 0.0
                while time.time() < deadline:
                    if time.time() >= next_send:  # (re)send until it answers: it may still be booting
                        line = f"time {time.time():.3f} {tz}" + (f" {h24}" if h24 else "") + "\n"
                        s.write(line.encode())
                        s.flush()
                        next_send = time.time() + 1.5
                    seen = (seen + s.read(512))[-4096:]
                    if b"clock set" in seen and b"\n" in seen[seen.rfind(b"clock set"):]:  # (the whole line)
                        done = seen[seen.rfind(b"clock set"):].split(b"\n")[0].decode(errors="replace")
                        print("Hex: " + re.sub(r"\x1b\[[0-9;]*m", "", done).strip())
                        return
                problem = "it didn't answer: is Hex's firmware on it? (scripts/flash_device.sh)"
        except (serial.SerialException, OSError) as e:  # it vanished mid-restart: open it again
            problem = str(e)
            time.sleep(0.5)
    sys.exit(f"Couldn't set the clock: {problem}")


if __name__ == "__main__":
    main()

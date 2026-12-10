// The time of day, and the USB serial port's reader.
//
// The board's RTC chip keeps UTC for as long as it has power (USB or battery). It gets set in one
// of two ways: over Wi-Fi from internet time (wifi_time.h), once a network has been set up, or over
// the USB-C cable from a computer. The time zone is a POSIX TZ rule kept in flash, so summer time
// switches over by itself.
//
// Over USB, scripts/flash_device.sh sets the clock after every flash, and scripts/sync_clock.py
// sets it any time (it sends the computer's time and time zone). You can also type the command by
// hand in `idf.py monitor`:
//
//     time <unix seconds> <POSIX TZ> [12|24]
//     e.g.  time 1793028000 GMT0BST,M3.5.0/1,M10.5.0 24
//
// It answers "clock set ..." in the log. The optional 12 / 24 picks the clock format; without it
// he keeps the one he has (from pet_look.h, `set clock.24h`, or the last sync). The other commands
// read here are `timer <minutes>` (a countdown, `timer 0` stops it; handy for trying the timer and
// the speaker without voice commands), `boot` (replay the first-boot animation) and `wifi setup`.
// Every other line goes to the console (link.h).
//
// A running timer is saved in flash, so it carries on through a power-off.
#pragma once

#include "driver/i2c_master.h"
#include "pet.h"

void wallclock_init(i2c_master_bus_handle_t bus);  // at startup, before the pet exists: reads the RTC
void wallclock_start(pet_t* pet);                  // once the pet is up: restores a timer, starts the serial reader
void wallclock_update(pet_t* pet);                 // every frame, on the pet task
bool wallclock_valid(void);                        // true once it knows the time
// Set the clock (UTC seconds) from any task, and the time zone too if one's given (a POSIX rule).
// It's queued and applied on the pet task. With `show`, he shows you the new time.
void wallclock_set(double unix, const char* tz, bool show);
// Keep the clock honest: napping, the chip counts time on a rough internal oscillator (it drifts by
// a percent or so), so this checks it against the RTC chip's crystal and nudges it back. Runs if
// `every_s` seconds have gone by since it last did (0: now). Pet task only.
void wallclock_check(int every_s);
// The time is being fetched from the internet (true), so the RTC is about to be stale: don't check
// against it until the new time's been applied (or the fetch failed: false). Any task.
void wallclock_hold(bool on);

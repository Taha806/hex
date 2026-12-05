// A small command console on the USB-C serial port.
//
// Plug the board in, open a serial monitor (`idf.py monitor`, or anything at 115200 baud) and type
// a line. The log shares the same port, so every answer starts with "@hex " to make it easy to
// pick out, or to grep for if you're driving it from a script.
//
//     help                   -> the list of commands
//     get                    -> @hex p <key> <value>  for every setting, then  @hex end
//     set <key> <value>      -> @hex ok <key> <value>  (the value it actually took: some get clamped)
//     state                  -> @hex state mood=... asleep=... battery=...  (what he's up to)
//     roll                   -> brand-new random eyes, same as double-pressing BOOT
//     battery                -> shows the battery, same as pressing PWR
//     mute 1 / mute 0        -> sound off / back on
//
// The setting keys are the ones in core/src/pet_params.h, e.g. `set layout.spacing 0.9`. Colours
// are plain 0xRRGGBB numbers written in decimal (`set eye.color 16744448` is orange). Anything you
// change with `set` is saved to flash a moment later, so it survives a power-off. Eye settings are
// saved with his look; everything else (personality, senses, sound) is saved separately and is
// kept through a factory reset, because those are your choices rather than part of the pet.
//
// The port itself is read in wallclock.c, which hands every line to console_parse() first. The
// clock commands (`time ...`, `timer ...`) and `boot` and `wifi setup` are handled there, and their
// answers go to the log rather than starting with "@hex ".
#pragma once

#include <stdbool.h>

#include "pet.h"

typedef enum { CON_HELP, CON_GET, CON_SET, CON_STATE, CON_ROLL, CON_MUTE, CON_BATTERY } console_kind_t;

typedef struct {
    console_kind_t kind;
    char key[28];
    float value;
} console_cmd_t;

// Called from the serial reader task. Returns true if the line was one of ours, with `out` filled
// in; the command itself runs later on the pet task (console_handle), so it never races the frame.
bool console_parse(const char* line, console_cmd_t* out);
void console_handle(pet_t* pet, const console_cmd_t* cmd);  // on the pet task
void console_update(pet_t* pet);                            // on the pet task, every frame (saves changes)

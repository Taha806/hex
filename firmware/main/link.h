// A small command console on the USB-C serial port.
//
// Plug the board in, open a serial monitor (`idf.py monitor`, or anything at 115200 baud) and type
// a line. The log shares the same port, so every answer starts with "@hex " to make it easy to
// pick out, or to grep for if you're driving it from a script.
//
//     help                   -> the list of commands
//     hello                  -> @hex hello <protocol> <settings count> Hex  (protocol 3: Hex packs, with seek)
//     get                    -> @hex p <key> <value>  for every setting, then  @hex end
//     set <key> <value>      -> @hex ok <key> <value>  (the value it actually took: some get clamped)
//     state                  -> @hex state mood=... asleep=... battery=...  (what he's up to)
//     roll                   -> brand-new random eyes, same as double-pressing BOOT
//     battery                -> shows the battery, same as pressing PWR
//     mute 1 / mute 0        -> sound off / back on
//     near <id>, friend <message>   -> another Hex on the computer (unplugged, friends meet over Bluetooth: radio.h)
//     pack ... / play <clip> [from s] / seek <clip> <s> / stop / hold <pose>|off / trigger <kind> [detail]
//                            -> the owner's own animations, sent by the Hex Customiser (see pack.h)
//
// The setting keys are the ones in core/src/pet_params.h, e.g. `set layout.spacing 0.9`. Colours
// are plain 0xRRGGBB numbers written in decimal (`set eye.color 16744448` is orange). Anything you
// change with `set` is saved to flash a moment later, so it survives a power-off. Eye settings are
// saved with his look; everything else (personality, senses, sound) is saved separately and is
// kept through a factory reset, because those are your choices rather than part of the pet.
//
// The port itself is read in wallclock.c, which hands every line to pack_line() and then link_parse() first. The
// clock commands (`time ...`, `timer ...`) and `boot` and `wifi setup` are handled there, and their
// answers go to the log rather than starting with "@hex ".
#pragma once

#include <stdbool.h>

#include "pet.h"

typedef enum { LINK_HELLO, LINK_GET, LINK_SET, LINK_STATE, LINK_ROLL, LINK_MUTE, LINK_NEAR, LINK_FRIEND, LINK_BATTERY,
              LINK_PACK, LINK_PLAY, LINK_STOP, LINK_HOLD, LINK_TRIGGER, LINK_SEEK } link_kind_t;

typedef struct {
    link_kind_t kind;
    char key[28];
    float value;
    uint32_t id;
    char text[164];  // (a friend's message)
} link_cmd_t;

// Parse one line (the serial task). True if it was a link command (filled in for the pet task).
bool link_parse(const char* line, link_cmd_t* out);
void link_handle(pet_t* pet, const link_cmd_t* cmd);  // the pet task
void link_update(pet_t* pet);                         // the pet task, every frame: saves what changed, a moment later
bool link_cable_friend(void);                         // the Mac on the cable has its Hex near (it wins over Bluetooth)

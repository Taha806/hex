// Hex packs over the USB-C cable: the owner's own poses, animations, idles and reactions, made in the Hex
// Customiser's Animate studio (the format: core/src/pet_custom.h). They arrive as base64 lines, are loaded
// into the pet at once, and kept in their own flash partition ("user", two slots taking turns, so a power cut
// mid-write keeps the last good one), which a factory reset leaves alone (they're yours, like the settings).
//
//     pack begin <bytes>         -> @hex ok pack begin
//     pack d <n> <base64>        -> @hex ok pack <n>          (chunk n, from 0; at most 140 bytes each)
//     pack end                   -> @hex ok pack loaded <bytes> | @hex err pack ...   (then saved a moment later)
//     pack clear                 back to how he came
//     pack info                  -> @hex pack <bytes> <fnv1a hex>
//     play <clip> [from s] / stop   try an animation on him
//     seek <clip> <s>            paused that far in (the studio's timeline; quiet unless it fails)
//     hold <base64 of 48 int16 /500> / hold off     hold a pose still (the studio's pose editor, live)
//     trigger <id> [detail]      as if it happened (pet_custom.h's TRIG_*)
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pet.h"

// The serial task: true if the line was a pack line (handled here). `*ready` is set when a whole pack is in.
bool pack_line(const char* line, bool* ready);
void pack_boot(pet_t* pet);    // at startup: load the saved pack, if any
void pack_apply(pet_t* pet);   // the pet task, on "ready": load the new pack (and save it a moment later)
void pack_update(pet_t* pet);  // the pet task, every frame
void pack_info(void);
int pack_unb64(const char* s, uint8_t* out, int cap);  // base64 -> bytes (-1: it isn't)

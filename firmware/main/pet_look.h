// The default settings, compiled into the firmware. Edit by hand, then build and flash.
//
// Every key is a parameter from core/src/pet_params.h (which has each one's range and meaning).
// Colours are 0xRRGGBB. At power-on look.c applies the whole list, then lays the saved state over
// it, so what you'll see after editing depends on the group:
//
// The look (layout.*, shape.*, the colours, pupil.*, shine.*) is only used if PET_LOOK_CUSTOM is 1.
// Then it's worn on the first boot, and again whenever you change it here and reflash: look.c keeps
// a hash of these entries, and a different hash replaces the saved eyes. With 0, the first boot
// rolls random eyes instead, and these values are only starting points that get replaced.
//
// Everything else (d3.*, motion, personality, senses, clock, sound) applies on every boot, until
// the first time you change one of those settings with `set` over the console. From then on they
// all come from the saved copy in flash and edits here are ignored (a factory reset doesn't clear
// that copy).
//
// To try values without reflashing, use `set <key> <value>` on the console (console.h) and copy
// the ones you like back here.
#pragma once

#define PET_LOOK_CUSTOM 0  // 1: wear the look below; 0: roll random eyes on first boot

static const struct { const char* key; float value; } kPetLook[] = {
    {"layout.spacing", 0.7560f},
    {"layout.y", 0.0540f},
    {"layout.width", 0.7000f},
    {"layout.height", 0.8200f},
    {"layout.mirror", 1.0000f},
    {"shape.squareness", 2.0000f},
    {"shape.top", 1.0000f},
    {"shape.bottom", 1.0000f},
    {"shape.taper", 0.0000f},
    {"shape.pinch", 0.0000f},
    {"shape.point_top", 0.0000f},
    {"shape.point_bottom", 0.0000f},
    {"shape.slant", 0.0000f},
    {"shape.tilt", -19.0000f},
    {"shape.lid", 0.0000f},
    {"shape.lid_slant", 0.5000f},
    {"shape.lid_curve", 0.0000f},
    {"eye.color", (float)0x9CF2D2},
    {"pupil.color", (float)0x1F6F5A},
    {"bg.color", (float)0x000000},
    {"pupil.on", 1.0000f},
    {"pupil.shape", 0.0000f},
    {"pupil.size", 0.5300f},
    {"pupil.aspect", 1.0000f},
    {"pupil.x", 0.3500f},
    {"pupil.y", -0.0450f},
    {"shine.on", 0.0000f},
    {"shine.size", 0.1600f},
    {"shine.x", -0.3200f},
    {"shine.y", 0.3600f},
    {"shine.color", (float)0xFFFFFF},
    {"d3.yaw", 50.0000f},
    {"d3.pitch", 50.0000f},
    {"d3.radius", 1.7300f},
    {"d3.perspective", 0.2600f},
    {"d3.travel", 0.4100f},
    {"d3.depth", -0.1400f},
    {"d3.eyeball", 0.3500f},
    {"d3.range", 0.4500f},
    {"motion.eye", 14.0000f},
    {"motion.head", 3.2000f},
    {"motion.damping", 0.8500f},
    {"motion.expr", 2.2000f},
    {"motion.stretch", 0.4000f},
    {"motion.breath", 0.5000f},
    {"motion.drift", 0.6000f},
    {"motion.saccade", 0.6000f},
    {"motion.pulse", 0.6000f},
    {"pers.blink", 1.0000f},
    {"pers.curious", 0.6000f},
    {"pers.attention", 0.6000f},
    {"pers.moments", 0.6000f},
    {"pers.idle", 0.6000f},
    {"pers.daysleep", 900.0000f},
    {"sense.loud", 30.0000f},
    {"sense.startle", 34.0000f},
    {"sense.shake", 1.0000f},
    {"sense.tilt", 0.8000f},
    {"sense.googly", 0.7000f},
    {"sense.level", 0.9000f},
    {"sense.jiggle", 0.7000f},
    {"sense.haptics", 0.8000f},
    {"clock.24h", 0.0000f},
    {"sound.volume", 0.6000f},
    {"sense.cold", 12.0000f},
    {"sense.chill", 3.0000f},
};

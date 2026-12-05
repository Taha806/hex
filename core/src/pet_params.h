#pragma once
// Every tunable setting lives in this one table: the eyes' look, how they move,
// the personality and how the senses are read. Each row becomes a P_<ID>
// constant for the engine (pet.cpp indexes its value arrays with it, e.g.
// P()[P_PERS_BLINK]) and an entry in the public table (pet_param_info), which
// is how hosts and tools find them.
//
// Keys are what everything outside the engine goes by. The firmware saves the
// look and the settings to flash by key, the serial console reads and sets
// them by key ("set pupil.size 0.6"), and tools/render_video takes key=value
// pairs in PET_PARAMS. So a key is forever: rename one and saved values for it
// are quietly dropped. Row order and P_ numbers are free to change.
//
// Adding a setting: add a row (anywhere, but keep its group together), then
// read P()[P_<ID>] where it matters in pet.cpp. Keys must stay under 28
// characters (the firmware's flash records) and the table under 128 rows (its
// button code copies all the values into float[128]). The group decides where
// it lives: Layout, Shape, Color, Pupil and Shine make up the "look", which
// pet_roll and the presets rewrite and the firmware saves separately; anything
// else is a setting that survives a new look.
//
// Art style: flat two-tone eyes (body and pupil) on black, with no outlines or
// gradients. Character comes from shape, motion and colour, not detail.

#include "pet.h"

// X(ID, key, label, group, type, min, max, default, enum options)
// type is FLOAT, BOOL (0/1), ENUM (0, 1, 2... into the '|'-separated options)
// or COLOR (0xRRGGBB; its min and max are unused). Floats are clamped to
// min..max when set, so the range is also the safe range.
#define PET_PARAM_LIST(X)                                                                                  \
    X(LOOK_STYLE, "look.style", "Art style", "Style", ENUM, 0.f, 1.f, 0.f, "Vector|ASCII")                   \
    X(LAYOUT_SPACING, "layout.spacing", "Spacing", "Layout", FLOAT, 0.15f, 1.3f, 0.756f, nullptr)             \
    X(LAYOUT_Y, "layout.y", "Height on face", "Layout", FLOAT, -0.5f, 0.5f, 0.054f, nullptr)                    \
    X(LAYOUT_WIDTH, "layout.width", "Eye width", "Layout", FLOAT, 0.08f, 1.f, 0.70f, nullptr)                \
    X(LAYOUT_HEIGHT, "layout.height", "Eye height", "Layout", FLOAT, 0.08f, 1.3f, 0.82f, nullptr)            \
    X(LAYOUT_MIRROR, "layout.mirror", "Mirror left eye", "Layout", BOOL, 0.f, 1.f, 1.f, nullptr)             \
                                                                                                           \
    X(SHAPE_SQUARE, "shape.squareness", "Squareness", "Shape", FLOAT, 1.2f, 8.f, 2.f, nullptr)               \
    X(SHAPE_TOP, "shape.top", "Top fullness", "Shape", FLOAT, 0.3f, 1.6f, 1.f, nullptr)                      \
    X(SHAPE_BOTTOM, "shape.bottom", "Bottom fullness", "Shape", FLOAT, 0.3f, 1.6f, 1.f, nullptr)             \
    X(SHAPE_TAPER, "shape.taper", "Taper", "Shape", FLOAT, -0.8f, 0.8f, 0.f, nullptr)                        \
    X(SHAPE_PINCH, "shape.pinch", "Corner pinch", "Shape", FLOAT, 0.f, 2.f, 0.f, nullptr)                    \
    X(SHAPE_POINT_TOP, "shape.point_top", "Point top", "Shape", FLOAT, 0.f, 2.f, 0.f, nullptr)               \
    X(SHAPE_POINT_BOTTOM, "shape.point_bottom", "Point bottom", "Shape", FLOAT, 0.f, 2.f, 0.f, nullptr)      \
    X(SHAPE_SLANT, "shape.slant", "Slant", "Shape", FLOAT, -0.7f, 0.7f, 0.f, nullptr)                        \
    X(SHAPE_TILT, "shape.tilt", "Tilt (- = tops out)", "Shape", FLOAT, -45.f, 45.f, -19.f, nullptr)                           \
    X(SHAPE_LID, "shape.lid", "Lid line", "Shape", FLOAT, 0.f, 0.6f, 0.f, nullptr)                           \
    X(SHAPE_LID_SLANT, "shape.lid_slant", "Lid slant (+ = to the nose)", "Shape", FLOAT, -1.f, 1.f, 0.5f, nullptr) \
    X(SHAPE_LID_CURVE, "shape.lid_curve", "Lid curve", "Shape", FLOAT, -0.5f, 0.5f, 0.f, nullptr)              \
                                                                                                           \
    X(EYE_COLOR, "eye.color", "Eye color", "Color", COLOR, 0.f, 0.f, (float)0x9CF2D2, nullptr)               \
    X(PUPIL_COLOR, "pupil.color", "Pupil color", "Color", COLOR, 0.f, 0.f, (float)0x1F6F5A, nullptr)         \
    X(BG_COLOR, "bg.color", "Background", "Color", COLOR, 0.f, 0.f, (float)0x000000, nullptr)                \
    X(PUPIL_ODD, "pupil.odd", "Odd pupils", "Color", BOOL, 0.f, 1.f, 0.f, nullptr)                           \
    X(PUPIL_COLOR2, "pupil.color2", "Other pupil color", "Color", COLOR, 0.f, 0.f, (float)0xD8403A, nullptr) \
                                                                                                           \
    X(PUPIL_ON, "pupil.on", "Pupil", "Pupil", BOOL, 0.f, 1.f, 1.f, nullptr)                                  \
    X(PUPIL_SHAPE, "pupil.shape", "Shape", "Pupil", ENUM, 0.f, 10.f, 0.f, "Round|Slit|Acorn|Heart|Star|Ring|Diamond|Keyhole|Flower|Plus|Bolt") \
    X(PUPIL_SIZE, "pupil.size", "Size", "Pupil", FLOAT, 0.05f, 1.2f, 0.53f, nullptr)                         \
    X(PUPIL_ASPECT, "pupil.aspect", "Width", "Pupil", FLOAT, 0.06f, 1.5f, 1.f, nullptr)                     \
    X(PUPIL_X, "pupil.x", "Rest inward", "Pupil", FLOAT, -0.7f, 0.7f, 0.35f, nullptr)                        \
    X(PUPIL_Y, "pupil.y", "Rest height", "Pupil", FLOAT, -0.6f, 0.6f, -0.045f, nullptr)                        \
                                                                                                           \
    X(SHINE_ON, "shine.on", "Shine", "Shine", BOOL, 0.f, 1.f, 0.f, nullptr)                                  \
    X(SHINE_SIZE, "shine.size", "Size", "Shine", FLOAT, 0.f, 0.6f, 0.16f, nullptr)                           \
    X(SHINE_X, "shine.x", "X", "Shine", FLOAT, -1.f, 1.f, -0.32f, nullptr)                                   \
    X(SHINE_Y, "shine.y", "Y", "Shine", FLOAT, -1.f, 1.f, 0.36f, nullptr)                                    \
    X(SHINE_COLOR, "shine.color", "Color", "Shine", COLOR, 0.f, 0.f, (float)0xFFFFFF, nullptr)               \
                                                                                                           \
    X(D3_YAW, "d3.yaw", "Head turn (deg)", "3D", FLOAT, 0.f, 70.f, 50.f, nullptr)                            \
    X(D3_PITCH, "d3.pitch", "Head nod (deg)", "3D", FLOAT, 0.f, 70.f, 50.f, nullptr)                          \
    X(D3_RADIUS, "d3.radius", "Sphere radius", "3D", FLOAT, 0.9f, 4.f, 1.73f, nullptr)                       \
    X(D3_PERSPECTIVE, "d3.perspective", "Perspective", "3D", FLOAT, 0.f, 1.f, 0.26f, nullptr)                 \
    X(D3_TRAVEL, "d3.travel", "Travel", "3D", FLOAT, 0.f, 1.5f, 0.41f, nullptr)                               \
    X(D3_DEPTH, "d3.depth", "Pupil depth", "3D", FLOAT, -0.3f, 0.4f, -0.14f, nullptr)                           \
    X(D3_EYEBALL, "d3.eyeball", "Pupil roll", "3D", FLOAT, 0.f, 1.f, 0.35f, nullptr)                         \
    X(D3_RANGE, "d3.range", "Pupil range", "3D", FLOAT, 0.f, 1.2f, 0.45f, nullptr)                           \
                                                                                                           \
    X(MOTION_EYE, "motion.eye", "Eye speed", "Motion", FLOAT, 1.f, 24.f, 14.f, nullptr)                       \
    X(MOTION_HEAD, "motion.head", "Head speed", "Motion", FLOAT, 0.5f, 8.f, 3.2f, nullptr)                   \
    X(MOTION_DAMPING, "motion.damping", "Head damping", "Motion", FLOAT, 0.2f, 1.2f, 0.85f, nullptr)         \
    X(MOTION_EXPR, "motion.expr", "Expression speed", "Motion", FLOAT, 0.5f, 8.f, 2.2f, nullptr)              \
    X(MOTION_STRETCH, "motion.stretch", "Squash & stretch", "Motion", FLOAT, 0.f, 1.f, 0.4f, nullptr)        \
    X(MOTION_BREATH, "motion.breath", "Breathing", "Motion", FLOAT, 0.f, 1.f, 0.5f, nullptr)                 \
    X(MOTION_DRIFT, "motion.drift", "Idle drift", "Motion", FLOAT, 0.f, 1.f, 0.6f, nullptr)                  \
    X(MOTION_SACCADE, "motion.saccade", "Pupil wander", "Motion", FLOAT, 0.f, 1.f, 0.6f, nullptr)          \
    X(MOTION_PULSE, "motion.pulse", "Pupil pulse", "Motion", FLOAT, 0.f, 1.f, 0.6f, nullptr)                 \
                                                                                                           \
    X(PERS_BLINK, "pers.blink", "Blink rate", "Personality", FLOAT, 0.f, 2.5f, 1.f, nullptr)                 \
    X(PERS_CURIOUS, "pers.curious", "Curiosity", "Personality", FLOAT, 0.f, 1.f, 0.6f, nullptr)              \
    X(PERS_ATTENTION, "pers.attention", "Attention span", "Personality", FLOAT, 0.f, 1.f, 0.6f, nullptr)     \
    X(PERS_MOMENTS, "pers.moments", "Head tilts & turns", "Personality", FLOAT, 0.f, 1.f, 0.6f, nullptr)     \
    X(PERS_IDLE, "pers.idle", "Idle animations", "Personality", FLOAT, 0.f, 1.f, 0.6f, nullptr)          \
    X(PERS_SLEEP, "pers.daysleep", "Sleeps after, by day (s)", "Personality", FLOAT, 10.f, 3600.f, 900.f, nullptr) \
    X(PERS_HOLIDAYS, "pers.holidays", "Holiday eyes (by the date)", "Personality", BOOL, 0.f, 1.f, 1.f, nullptr) \
    X(PERS_BODYCLOCK, "pers.bodyclock", "Sleepy at night (learns your hours)", "Personality", BOOL, 0.f, 1.f, 1.f, nullptr) \
    X(PERS_FRIENDS, "pers.friends", "Plays with other Hexes nearby", "Personality", BOOL, 0.f, 1.f, 1.f, nullptr) \
    X(PERS_FRIENDSIDE, "pers.friendside", "Its friend is on its", "Personality", ENUM, 0.f, 2.f, 0.f, "Either side (it listens)|Left|Right") \
                                                                                                           \
    X(SENSE_LOUD, "sense.loud", "Loud (dB over room)", "Senses", FLOAT, 10.f, 50.f, 30.f, nullptr)            \
    X(SENSE_STARTLE, "sense.startle", "Startle (dB jump)", "Senses", FLOAT, 10.f, 50.f, 34.f, nullptr)        \
    X(SENSE_SHAKE, "sense.shake", "Motion sensitivity", "Senses", FLOAT, 0.2f, 5.f, 1.f, nullptr)            \
    X(SENSE_TILT, "sense.tilt", "Tilt gaze", "Senses", FLOAT, 0.f, 1.f, 0.8f, nullptr)                       \
    X(SENSE_GOOGLY, "sense.googly", "Googly pupils", "Senses", FLOAT, 0.f, 1.f, 0.7f, nullptr)               \
    X(SENSE_LEVEL, "sense.level", "Stay upright (unused)", "Senses", FLOAT, 0.f, 1.f, 0.9f, nullptr)                  \
    X(SENSE_JIGGLE, "sense.jiggle", "Jiggle when shaken", "Senses", FLOAT, 0.f, 1.f, 0.7f, nullptr)           \
    X(SENSE_HAPTICS, "sense.haptics", "Haptics strength", "Senses", FLOAT, 0.f, 1.f, 0.8f, nullptr)          \
    X(SENSE_EARS, "sense.ears", "Turns toward sounds", "Senses", BOOL, 0.f, 1.f, 1.f, nullptr)                \
    X(SENSE_EARS_FLIP, "sense.ears_flip", "Sounds: swap left / right", "Senses", BOOL, 0.f, 1.f, 0.f, nullptr) \
    X(SENSE_DANCE, "sense.dance", "Dances to music", "Senses", BOOL, 0.f, 1.f, 1.f, nullptr)                  \
                                                                                                              \
    X(CLOCK_24H, "clock.24h", "24-hour clock", "Clock & sound", BOOL, 0.f, 1.f, 0.f, nullptr)                \
    X(SOUND_VOLUME, "sound.volume", "Sound volume", "Clock & sound", FLOAT, 0.f, 1.f, 0.6f, nullptr)          \
    X(SENSE_COLD, "sense.cold", "Cold below (C)", "Senses", FLOAT, -10.f, 30.f, 12.f, nullptr)               \
    X(SENSE_CHILL, "sense.chill", "Chill (C drop in minutes)", "Senses", FLOAT, 1.f, 12.f, 3.f, nullptr)

namespace dp {
enum ParamId {
#define DP_PARAM_ENUM(id, ...) P_##id,
    PET_PARAM_LIST(DP_PARAM_ENUM)
#undef DP_PARAM_ENUM
        P_COUNT
};

const pet_param_info_t& paramInfo(int id);  // a row of the table, by P_<ID> (the table itself is in pet.cpp)
}  // namespace dp

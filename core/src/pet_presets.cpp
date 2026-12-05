// Built-in looks, and the gacha "roll" that gives each new pet a random look:
// a shape, a palette and a pupil, each picked by weight, so some combinations
// are much rarer than others. Everything is written as lists of parameter
// values (P_* from pet_params.h) laid over the defaults.
//
// The style is flat two-tone eyes: a body colour and a pupil colour, nothing
// else. To add a preset, write a LIST and add it to kPresets. To add a shape or
// pupil to the roll, add a row with a weight: the weights are relative, so a
// shape at 3 turns up a tenth as often as one at 30.

#include <cstdio>
#include <cstring>

#include "pet.h"
#include "pet_math.h"
#include "pet_params.h"

using namespace dp;

namespace {

struct KV {
    int id;
    float v;
};

#define C(hex) ((float)(hex))  // a 0xRRGGBB colour as a parameter value
#define LIST(name, ...) static const KV name[] = {__VA_ARGS__};
#define N(a) (int)(sizeof(a) / sizeof(a[0]))

// ---------------------------------------------------------------- presets
// Only what differs from the defaults (pet_params.h), which are Seafoam's look.

LIST(kSeafoam, {P_EYE_COLOR, C(0x9CF2D2)}, {P_PUPIL_COLOR, C(0x1F6F5A)})
LIST(kPebble, {P_EYE_COLOR, C(0xF1ECE2)}, {P_PUPIL_COLOR, C(0x2B2A28)}, {P_PUPIL_SIZE, 0.12f}, {P_PUPIL_ASPECT, 0.8f},
     {P_PUPIL_X, 0.57f}, {P_PUPIL_Y, -0.07f})
LIST(kGrape, {P_EYE_COLOR, C(0x8A5CF5)}, {P_PUPIL_COLOR, C(0xFFCB6B)}, {P_PUPIL_SHAPE, 1}, {P_PUPIL_SIZE, 0.77f},
     {P_PUPIL_ASPECT, 0.31f}, {P_PUPIL_X, 0.36f}, {P_PUPIL_Y, -0.025f})
LIST(kToffee, {P_EYE_COLOR, C(0xC28A57)}, {P_PUPIL_COLOR, C(0xFFF2A6)}, {P_PUPIL_SHAPE, 2}, {P_PUPIL_SIZE, 1.04f},
     {P_PUPIL_X, 0.19f}, {P_PUPIL_Y, -0.21f})
LIST(kBubble, {P_EYE_COLOR, C(0xFFB0D6)}, {P_PUPIL_COLOR, C(0x8E1D5B)}, {P_PUPIL_SIZE, 0.42f},
     {P_SHAPE_SQUARE, 2.3f}, {P_LAYOUT_WIDTH, 0.64f})
LIST(kGlow, {P_EYE_COLOR, C(0x3CE8FF)}, {P_PUPIL_ON, 0}, {P_SHAPE_SQUARE, 3.4f}, {P_SHAPE_TILT, 0.f},
     {P_LAYOUT_WIDTH, 0.36f}, {P_LAYOUT_HEIGHT, 0.7f}, {P_LAYOUT_SPACING, 0.6f}, {P_LAYOUT_Y, 0.f})
LIST(kPlush, {P_BG_COLOR, C(0xF4E6D4)}, {P_EYE_COLOR, C(0x1A161F)}, {P_PUPIL_ON, 0}, {P_SHINE_ON, 1},
     {P_SHINE_SIZE, 0.22f}, {P_SHAPE_TILT, 0.f}, {P_LAYOUT_WIDTH, 0.36f}, {P_LAYOUT_HEIGHT, 0.42f},
     {P_LAYOUT_SPACING, 0.68f}, {P_LAYOUT_Y, 0.f})
LIST(kLove, {P_EYE_COLOR, C(0xFFE9F0)}, {P_PUPIL_COLOR, C(0xFF3B7A)}, {P_PUPIL_SHAPE, 3}, {P_PUPIL_SIZE, 0.62f},
     {P_PUPIL_X, 0.2f}, {P_PUPIL_Y, -0.04f})
LIST(kTerminal, {P_BG_COLOR, C(0x010601)}, {P_EYE_COLOR, C(0x6CFF5E)}, {P_SHAPE_SQUARE, 7.f}, {P_SHAPE_TILT, 0.f},
     {P_PUPIL_ON, 0}, {P_LAYOUT_WIDTH, 0.3f}, {P_LAYOUT_HEIGHT, 0.46f}, {P_LAYOUT_SPACING, 0.6f},
     {P_LAYOUT_Y, 0.f}, {P_D3_PERSPECTIVE, 0.25f}, {P_MOTION_STRETCH, 0.2f})
LIST(kStarry, {P_EYE_COLOR, C(0x2E2A7A)}, {P_PUPIL_COLOR, C(0xFFE58F)}, {P_PUPIL_SHAPE, 4}, {P_PUPIL_SIZE, 0.56f},
     {P_PUPIL_X, 0.2f}, {P_PUPIL_Y, 0.f})
// Hooded: a heavy, nearly level lid across the top gives a neutral face a cool, laid-back
// attitude. Slanted hard toward the nose it reads angry, and away from it sad. The pupils have to
// be big enough and high enough to look at you, as low, tiny ones read sad too.
LIST(kHooded, {P_EYE_COLOR, C(0xE6B6FF)}, {P_PUPIL_COLOR, C(0xFFF1A6)}, {P_SHAPE_LID, 0.3f},
     {P_SHAPE_LID_SLANT, 0.12f}, {P_SHAPE_TILT, 0.f}, {P_LAYOUT_WIDTH, 0.74f}, {P_LAYOUT_HEIGHT, 0.84f},
     {P_PUPIL_SIZE, 0.4f}, {P_PUPIL_X, 0.2f}, {P_PUPIL_Y, -0.05f})

struct Preset {
    const char* name;
    const KV* kv;
    int n;
};
#define PRESET(name, arr) {name, arr, N(arr)}
static const Preset kPresets[] = {
    PRESET("Seafoam", kSeafoam), PRESET("Pebble", kPebble),         PRESET("Grape", kGrape),
    PRESET("Toffee", kToffee),   PRESET("Bubble", kBubble),         PRESET("Glow", kGlow),
    PRESET("Plush", kPlush),     PRESET("Lovestruck", kLove),       PRESET("Terminal", kTerminal),
    PRESET("Starry", kStarry),   PRESET("Hooded", kHooded),
};

// ------------------------------------------------------------------- roll
// The shapes it can roll. Each list only sets the shape and layout values; colours and pupils
// come from the palette and pupil rolls below.

LIST(kShapeOval, {P_LAYOUT_WIDTH, 0.70f})
LIST(kShapeEgg, {P_SHAPE_BOTTOM, 1.12f}, {P_SHAPE_TOP, 0.92f}, {P_SHAPE_TAPER, -0.08f})
LIST(kShapeTall, {P_LAYOUT_WIDTH, 0.5f}, {P_LAYOUT_HEIGHT, 0.86f}, {P_LAYOUT_SPACING, 0.66f})
LIST(kShapeWide, {P_LAYOUT_WIDTH, 0.7f}, {P_LAYOUT_HEIGHT, 0.6f}, {P_LAYOUT_SPACING, 0.78f})
LIST(kShapeAlmond, {P_SHAPE_PINCH, 0.9f}, {P_SHAPE_SLANT, 0.16f}, {P_LAYOUT_WIDTH, 0.7f}, {P_LAYOUT_HEIGHT, 0.56f},
     {P_LAYOUT_SPACING, 0.8f})
LIST(kShapePill, {P_SHAPE_SQUARE, 3.2f}, {P_SHAPE_TILT, 0.f}, {P_LAYOUT_WIDTH, 0.44f}, {P_LAYOUT_HEIGHT, 0.78f},
     {P_LAYOUT_SPACING, 0.64f})
LIST(kShapeDroplet, {P_SHAPE_POINT_TOP, 1.f}, {P_SHAPE_TOP, 1.2f}, {P_SHAPE_BOTTOM, 0.9f})
LIST(kShapeSquare, {P_SHAPE_SQUARE, 5.5f}, {P_SHAPE_TILT, 0.f}, {P_LAYOUT_WIDTH, 0.56f}, {P_LAYOUT_HEIGHT, 0.6f})
// lidded shapes: the face has an attitude built in, even when it's neutral
LIST(kShapeCat, {P_SHAPE_LID, 0.26f}, {P_SHAPE_LID_SLANT, 0.25f}, {P_SHAPE_TILT, 0.f}, {P_LAYOUT_WIDTH, 0.74f},
     {P_LAYOUT_HEIGHT, 0.84f}, {P_PUPIL_Y, -0.05f})
LIST(kShapeSleepy, {P_SHAPE_LID, 0.32f}, {P_SHAPE_LID_SLANT, 0.f}, {P_SHAPE_LID_CURVE, 0.12f}, {P_LAYOUT_WIDTH, 0.74f},
     {P_LAYOUT_HEIGHT, 0.7f}, {P_PUPIL_Y, -0.18f})
LIST(kShapeDroopy, {P_SHAPE_LID, 0.24f}, {P_SHAPE_LID_SLANT, -0.3f}, {P_SHAPE_TILT, 0.f}, {P_LAYOUT_WIDTH, 0.72f},
     {P_LAYOUT_HEIGHT, 0.8f}, {P_PUPIL_Y, -0.08f})

// rounder, pointier, smaller
LIST(kShapeRound, {P_LAYOUT_WIDTH, 0.66f}, {P_LAYOUT_HEIGHT, 0.66f}, {P_SHAPE_SQUARE, 2.f}, {P_SHAPE_TILT, 0.f})
LIST(kShapeButton, {P_LAYOUT_WIDTH, 0.46f}, {P_LAYOUT_HEIGHT, 0.48f}, {P_SHAPE_SQUARE, 2.f}, {P_SHAPE_TILT, 0.f},
     {P_LAYOUT_SPACING, 0.62f})
LIST(kShapeLemon, {P_SHAPE_POINT_TOP, 0.7f}, {P_SHAPE_POINT_BOTTOM, 0.7f}, {P_LAYOUT_WIDTH, 0.62f},
     {P_LAYOUT_HEIGHT, 0.86f}, {P_SHAPE_TILT, 0.f})
LIST(kShapeBean, {P_SHAPE_TAPER, 0.3f}, {P_SHAPE_SLANT, 0.22f}, {P_LAYOUT_WIDTH, 0.66f}, {P_LAYOUT_HEIGHT, 0.78f})
LIST(kShapeShield, {P_SHAPE_POINT_BOTTOM, 0.9f}, {P_SHAPE_SQUARE, 2.8f}, {P_SHAPE_TOP, 1.05f}, {P_SHAPE_TILT, 0.f},
     {P_LAYOUT_WIDTH, 0.64f}, {P_LAYOUT_HEIGHT, 0.82f})
LIST(kShapeKite, {P_SHAPE_PINCH, 1.4f}, {P_SHAPE_POINT_TOP, 0.5f}, {P_SHAPE_POINT_BOTTOM, 0.5f}, {P_SHAPE_TILT, 0.f},
     {P_LAYOUT_WIDTH, 0.6f}, {P_LAYOUT_HEIGHT, 0.84f})

struct ShapeDef {
    const char* name;
    float weight;
    const KV* kv;
    int n;
};
#define SHAPE(name, w, arr) {name, w, arr, N(arr)}
// The weights: Oval and Cat are the everyday ones, Square and Kite the rare finds.
static const ShapeDef kShapes[] = {
    SHAPE("Oval", 34, kShapeOval),      SHAPE("Egg", 20, kShapeEgg),         SHAPE("Tall", 14, kShapeTall),
    SHAPE("Wide", 12, kShapeWide),      SHAPE("Almond", 9, kShapeAlmond),    SHAPE("Pill", 7, kShapePill),
    SHAPE("Droplet", 5, kShapeDroplet), SHAPE("Square", 3, kShapeSquare),
    SHAPE("Cat", 30, kShapeCat),        SHAPE("Sleepy", 6, kShapeSleepy),    SHAPE("Droopy", 6, kShapeDroopy),
    SHAPE("Round", 10, kShapeRound),    SHAPE("Button", 6, kShapeButton),    SHAPE("Lemon", 5, kShapeLemon),
    SHAPE("Bean", 6, kShapeBean),       SHAPE("Shield", 4, kShapeShield),    SHAPE("Kite", 3, kShapeKite),
};

struct Tier {
    const char* name;
    float weight;
};
// A palette roll picks a tier by these weights first, then any palette in it, all equally likely.
// So a palette's odds depend on how many share its tier, and every tier must have at least one.
static const Tier kTiers[] = {{"Common", 10.f}, {"Uncommon", 4.f}, {"Rare", 1.5f}, {"Epic", 0.6f}, {"Legendary", 0.2f}};

struct Palette {
    const char* name;
    int tier;
    uint32_t eye, pupil;
    int32_t pupil2 = -1;  // odd pupils: the other eye's (-1 = both the same)
};
// The hand-made palettes: name, tier (0 Common .. 4 Legendary), eye colour, pupil colour, and for
// odd pupils the second eye's pupil colour.
static const Palette kPalettes[] = {
    {"Seafoam", 0, 0x9CF2D2, 0x1F6F5A},   {"Butter", 0, 0xFFE89A, 0x7A5A12},    {"Milk", 0, 0xF1ECE2, 0x2B2A28},
    {"Sky", 0, 0x9FD3FF, 0x1E4F8C},       {"Peach", 0, 0xFFC3A1, 0x8A3B1C},     {"Sage", 0, 0xC9DDB0, 0x44582C},
    {"Lavender", 0, 0xD3C2FF, 0x4B3591},  {"Coral", 0, 0xFF9C8A, 0x7A1F17},     {"Lime", 1, 0xD6F57A, 0x4A6312},
    {"Cobalt", 1, 0x3D6BFF, 0xBFD0FF},    {"Tomato", 1, 0xFF5A3C, 0xFFD9C9},    {"Orchid", 1, 0xE09BFF, 0x5B1A80},
    {"Teal", 1, 0x24C7B0, 0x063D36},      {"Cocoa", 1, 0x9A6A44, 0xF6D9A8},     {"Flamingo", 2, 0xFF6FB1, 0xFFF0F6},
    {"Ink", 2, 0x1E1E2E, 0x9AE6FF},       {"Marigold", 2, 0xFFB000, 0x4A2200},  {"Ice", 2, 0xE3FBFF, 0x58B9E0},
    {"Ultraviolet", 3, 0x6A2CFF, 0xFFE36B}, {"Ember", 3, 0xFF3D2E, 0xFFE07A},   {"Mint Chip", 3, 0xA8FFD9, 0x3A2416},
    {"Void", 4, 0x101014, 0xFF4FD8},      {"Chrome", 4, 0xDDE3EA, 0x5C6B7A},
    // bold pairs: two mid-tones that fight a little, rather than a pale eye with a dark pupil of its own hue
    {"Lilac Fern", 0, 0xD6A4DE, 0x3E8E3A},  {"Blush Lagoon", 0, 0xE8B2BE, 0x3A8A94},
    {"Periwinkle", 0, 0x7268DE, 0x9EE07A},  {"Pistachio", 0, 0xC6D64E, 0x3A1050},
    {"Honey", 0, 0xD8A63A, 0xB0205E},       {"Spearmint", 0, 0x98D8C0, 0x7A2418},
    {"Snowcone", 0, 0xF0F0EE, 0xE03428},    {"Cornflower", 0, 0x88A8E8, 0xB02880},
    {"Rust", 1, 0xA85A30, 0x52BABA},        {"Zest", 1, 0xB8D838, 0x4A18C0},
    {"Salmon", 1, 0xE08070, 0x9A2090},      {"Moss", 1, 0xA8C048, 0x3878D8},
    {"Rosewood", 1, 0xB86A6A, 0x56561A},    {"Pewter", 1, 0x9C9CA2, 0x52B042},
    {"Lagoon", 2, 0x3AA8B2, 0x6222C8},      {"Fuchsia", 2, 0xB232B2, 0xCABA2A},
    {"Clay", 2, 0xB07848, 0xE2DA72},        {"Merlot", 2, 0xA84858, 0xE8DCA8},
    // hollow: a black pupil, so on the black screen it's a ring of colour round nothing
    {"Hollow Orchid", 2, 0xC83AE0, 0x000000}, {"Hollow Ember", 3, 0xC83222, 0x000000},
    {"Hollow Saffron", 3, 0xDCB032, 0x000000},
    // odd pupils: a different colour in each eye
    {"Jester", 3, 0xC882C2, 0x8ADAEA, 0xA83222},    {"Traffic", 3, 0xD6D262, 0xA83222, 0x3252C8},
    {"Parrot", 3, 0x92DADA, 0x32A242, 0xD23232},    {"Harlequin", 3, 0xE6E6E2, 0x5A22AA, 0xE28A22},
    {"Wildflower", 3, 0xA0C850, 0x2E7A30, 0x3A6AD8}, {"Gold Tooth", 4, 0xDCB032, 0x000000, 0xB21862},
    {"Opal", 4, 0xF0F0FF, 0xFF4FD8, 0x4FD8FF},
    // ...and thousands more, generated by scripts/gen_palettes.py (each clearly unlike the rest).
    // Don't edit that file by hand: change the script and run it again.
#include "pet_palettes.inc"
};

struct PupilDef {
    const char* name;
    int shape;
    float size;
    float weight;
};
// name, pupil.shape, pupil.size, weight. Dot is the round shape made tiny. Bolt (shape 10) isn't
// rolled; it can only be chosen by hand.
static const PupilDef kPupils[] = {{"Round", 0, 0.53f, 38.f}, {"Dot", 0, 0.12f, 12.f}, {"Slit", 1, 0.77f, 22.f},
                                   {"Acorn", 2, 1.04f, 18.f}, {"Heart", 3, 0.62f, 3.f}, {"Star", 4, 0.56f, 3.f},
                                   {"Ring", 5, 0.56f, 2.f},    {"Diamond", 6, 0.6f, 5.f},  {"Keyhole", 7, 0.62f, 4.f},
                                   {"Flower", 8, 0.6f, 2.f},   {"Plus", 9, 0.56f, 2.f}};

void applyKV(float* v, const KV* kv, int n) {
    for (int i = 0; i < n; i++) v[kv[i].id] = kv[i].v;
}

// Picks one of `items` by weight. prob gets the chance it had, which is how the roll's rarity
// ("1 in N") is worked out.
template <typename T, typename W>
int pick(Rng& rng, const T* items, int n, W weightOf, float& prob) {
    float total = 0.f;
    for (int i = 0; i < n; i++) total += weightOf(items[i]);
    float r = rng.f01() * total;
    for (int i = 0; i < n; i++) {
        const float w = weightOf(items[i]);
        if (r < w || i == n - 1) {
            prob = w / total;
            return i;
        }
        r -= w;
    }
    prob = 1.f;
    return 0;
}

// The look's parameters: the ones a roll (or a preset) rewrites. The firmware draws the same line.
bool isLookParam(int i) {
    const char* g = paramInfo(i).group;
    return !std::strcmp(g, "Layout") || !std::strcmp(g, "Shape") || !std::strcmp(g, "Color") ||
           !std::strcmp(g, "Pupil") || !std::strcmp(g, "Shine");
}

}  // namespace

extern "C" {

int pet_preset_count(void) { return N(kPresets); }

const char* pet_preset_name(int i) { return (i >= 0 && i < N(kPresets)) ? kPresets[i].name : ""; }

void pet_preset_values(int i, float* out) {
    if (!out) return;
    for (int k = 0; k < P_COUNT; k++) out[k] = paramInfo(k).def;
    if (i >= 0 && i < N(kPresets)) applyKV(out, kPresets[i].kv, kPresets[i].n);
}

void pet_roll(uint32_t seed, float* v, pet_roll_t* out) {
    if (!v) return;
    Rng rng(seed * 2654435761u + 12345u);  // spread the seed out, so neighbouring seeds roll differently
    for (int i = 0; i < 8; i++) rng.next();  // and warm the generator up
    for (int k = 0; k < P_COUNT; k++)
        if (isLookParam(k)) v[k] = paramInfo(k).def;

    float pShape = 1.f, pTier = 1.f, pPupil = 1.f;
    const int si = pick(rng, kShapes, N(kShapes), [](const ShapeDef& s) { return s.weight; }, pShape);
    applyKV(v, kShapes[si].kv, kShapes[si].n);

    const int ti = pick(rng, kTiers, N(kTiers), [](const Tier& t) { return t.weight; }, pTier);
    int n = 0;  // how many palettes are in the tier; then take the k-th of them
    for (int i = 0; i < N(kPalettes); i++) n += kPalettes[i].tier == ti;
    int k = (int)(rng.f01() * (float)n) % n, pi0 = 0;
    for (int i = 0; i < N(kPalettes); i++)
        if (kPalettes[i].tier == ti && k-- == 0) {
            pi0 = i;
            break;
        }
    const Palette& pal = kPalettes[pi0];
    const float pPal = pTier / (float)n;
    v[P_EYE_COLOR] = (float)pal.eye;
    v[P_PUPIL_COLOR] = (float)pal.pupil;
    v[P_PUPIL_ODD] = pal.pupil2 >= 0 ? 1.f : 0.f;
    if (pal.pupil2 >= 0) v[P_PUPIL_COLOR2] = (float)pal.pupil2;

    const int pi = pick(rng, kPupils, N(kPupils), [](const PupilDef& d) { return d.weight; }, pPupil);
    const PupilDef& pd = kPupils[pi];
    v[P_PUPIL_SHAPE] = (float)pd.shape;
    v[P_PUPIL_SIZE] = pd.size;
    // Some pupils sit better somewhere other than the default rest spot.
    if (pd.shape == 1) {  // slit
        v[P_PUPIL_ASPECT] = 0.31f;
        v[P_PUPIL_Y] = -0.025f;
    }
    if (pd.shape == 2) {  // acorn
        v[P_PUPIL_X] = 0.19f;
        v[P_PUPIL_Y] = -0.21f;
    }
    if (!std::strcmp(pd.name, "Dot")) {
        v[P_PUPIL_ASPECT] = 0.8f;
        v[P_PUPIL_X] = 0.57f;
        v[P_PUPIL_Y] = -0.07f;
    }
    if (pd.shape >= 3) v[P_PUPIL_X] = 0.2f;  // the picture pupils (heart, star...) sit nearer the middle

    if (out) {
        std::memset(out, 0, sizeof(*out));
        std::snprintf(out->shape, sizeof(out->shape), "%s", kShapes[si].name);
        std::snprintf(out->palette, sizeof(out->palette), "%s", pal.name);
        std::snprintf(out->pupil, sizeof(out->pupil), "%s", pd.name);
        std::snprintf(out->tier, sizeof(out->tier), "%s", kTiers[ti].name);
        out->one_in = 1.f / std::max(1e-10f, pShape * pPal * pPupil);  // the chance of exactly this combination
    }
}

}  // extern "C"

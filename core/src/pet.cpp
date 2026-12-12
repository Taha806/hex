// Hex's engine: what the pet thinks, how it moves and how it's drawn. Portable C++17 with no OS
// calls. The host (the firmware on the board, or one of the programs in tools/) feeds it sensor
// readings and a time step through the C API in pet.h, and asks it for pixels.
//
// Each frame, pet_update(dt) runs pet::update() (near the end of this file), which goes:
//   senseStep()   works out what just happened from the raw readings: a tap, a rub, a shake, a
//                 toss, a bang, music.
//   behave()      decides what to do about it, and what to do when nothing is happening: the mood
//                 of the moment, which face to show, where to look, when to blink, which idle bit
//                 or reaction to play, when to doze off. It only ever sets targets.
//   physics()     springs chase those targets, so every move overshoots a little and settles.
//                 It runs in steps of 1/240 s or less, so the feel doesn't depend on the frame rate.
//   buildScene()  turns the springs into polygons: each eye's outline, lids and pupil, plus any
//                 extras (hearts, bubbles, sparkles, the clock's digits), laid out in face space,
//                 then wrapped onto a sphere that turns with the head and projected to pixels.
// Then pet_render() calls render(), which rasterises those polygons into whatever band of the
// screen the host asks for (exact-area anti-aliasing, in pet_raster.cpp), composites the layers
// and writes RGB565. render() only reads the pet, so two cores can draw different bands of the
// same frame at once (pet_render_with).
//
// The art style is flat and two-tone: an eye colour and a pupil colour on black, no outlines and
// no gradients. Character comes from the shapes and how they move, not from detail. The 3D feel
// comes from treating the eyes like discs painted on a ball:
//   1. the face sits on a sphere that yaws and pitches toward the gaze, so the eyes slide toward
//      the rim, squash along the direction they're moving, and the far eye shrinks;
//   2. each pupil rolls toward the gaze and foreshortens a little more on top of that;
//   3. fast moves squash and stretch along their path, so a quick glance smears.
// There's also an ASCII style (look.style), which is its own set of hand-made sprites and
// animations rather than a filter over the vector eyes (pet_ascii.h, buildPixel).
//
// Where to look to change things:
//   - every tweakable value (sizes, colours, spring speeds, the 3D amounts) is a row in
//     pet_params.h; the built-in looks are in pet_presets.cpp;
//   - the faces: ExprTable below defines each expression as a pose (one value per PoseCh
//     channel), and kVariantData gives each one its alternative faces;
//   - choreography: the SeqKey tables (kWake, kFallAsleep, the kBit* idle bits and the
//     reactions) are keyframed sequences, and kBits says how likely each idle bit is and which
//     moods it suits;
//   - how each mood of the moment looks and behaves at rest: kMoodLook;
//   - blink timing: blinkValue. Eye and pupil shapes: genOutline and genPupil. Putting an eye
//     together: buildEye;
//   - personality and memory: pet_memory.h. Finding the beat to dance to: pet_beat.h.
// To see a change without flashing the board, tools/render_video.cpp and render_sheet.cpp draw
// frames on a PC, and tools/core_check.cpp runs the engine's checks.

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <type_traits>
#include <vector>

#include "pet.h"
#include "pet_beat.h"
#include "pet_custom.h"
#include "pet_math.h"
#include "pet_memory.h"
#include "pet_params.h"
#include "pet_ascii.h"
#include "pet_raster.h"

using namespace dp;

// Each row of PET_PARAM_LIST (pet_params.h) expanded into what pet_param_info() hands out: key, label,
// group, type, range, default and options.
namespace dp {
static const pet_param_info_t kParams[P_COUNT] = {
#define DP_PARAM_INFO(id, key, label, group, type, mn, mx, df, opts) {key, label, group, PET_PARAM_##type, mn, mx, df, opts},
    PET_PARAM_LIST(DP_PARAM_INFO)
#undef DP_PARAM_INFO
};
const pet_param_info_t& paramInfo(int id) { return kParams[id]; }
}  // namespace dp

namespace {

// ---------------------------------------------------------------- expressions

// An expression is a pose: one value per channel below, for each eye. The springs move every
// channel toward the new pose on its own, so any face morphs smoothly into any other. buildEye is
// where they're turned into shapes. Scales are relative to the look (1 = as designed); everything
// else is 0 when neutral.
enum PoseCh {
    LID_T,      // top lid, 0 open .. 1 shut (closed down to a crescent)
    LID_T_ANG,  // + = inner corner down (angry), - = outer corner down (sad)
    LID_T_CRV,  // + = sags in the middle
    LID_B,      // 0..1: the eye squeezes into a happy arch (∩), cheeks pushing up
    LID_B_ANG,
    LID_B_CRV,  // + makes that arch fuller and rounder (the winking eye's)
    SCALE_X,    // eye width and height, times the look's
    SCALE_Y,
    PUPIL_SZ,   // pupil size, times the look's
    OFF_Y,      // moves the eye up (+) or down, in face units
    LOOK_X,     // where the pupils rest, added to wherever it's looking (gaze units, + = right / up)
    LOOK_Y,
    SHIVER,     // trembling, 0..1 (1 jitters the eye by about 1% of the face)
    TILT,    // degrees, + = outer corner up. Added to the look's shape.tilt (-19 by default), so 19 sits the eye level
    ROLL,    // head roll in degrees (whole face), + = counter-clockwise
    HEAD_X,  // head aim bias (gaze units); LOOK_X/Y move only the pupils
    HEAD_Y,
    LEAN,    // whole-face scale: < 1 leans back, > 1 leans in
    FLAT_T,  // 0..1: top half flattens (rounded corners), like a heavy upper lid
    FLAT_B,  // 0..1: bottom half flattens: a smiling dome
    CHEV,     // 0..1: squeezed shut into a chevron pointing at the nose (> <): laughing, scrunched
    FLAT_IN,  // 0..1: the side nearest the nose flattens (a D): eyes pressed toward each other
    SPREAD,   // + the eyes sit further apart, - closer together (face units)
    POINT,    // 0..1: the outer corner draws out into a point (a lemon, a teardrop): glares, sly looks, worry
    POSE_N
};

struct PoseKV {
    int ch;
    float v;
};

struct Expr {
    const char* name = "";
    float speed = 1.f;      // how quickly it moves into this face (the springs run sqrt(speed) times as fast)
    float blinkRate = 1.f;  // how often it blinks in this face, times normal (0 = never, where a blink would look odd)
    float blinkSlow = 1.f;  // > 1 = slower, heavier blinks
    int pub = 0;            // what pet_get_state reports it as (one of the public pet_expr_t)
    int pupilShape = -1;    // a face with its own pupils (stars, rings, slits); -1 = the look's
    float r[POSE_N];  // screen-right eye
    float l[POSE_N];  // screen-left eye
};

// The engine's own poses, on top of the public pet_expr_t ones in pet.h: the steps of sequences,
// reactions, and each mood's resting face. They aren't part of the API; pet_get_state reports each
// one as the nearest public expression (Expr::pub).
enum {
    XP_GROGGY = PET_EXPR_COUNT, XP_STRETCH, XP_POP, XP_INHALE, XP_YAWN, XP_DROWSY, XP_NOD,  // wake / doze
    XP_PEER, XP_NOTICE, XP_SIGH, XP_DREAMY, XP_AH, XP_CHOO, XP_CONTENT, XP_HIC,           // idle bits
    XP_DELIGHT, XP_STARTLE, XP_PURR,                                                     // touch / bumps
    XP_RELAXED,                                                                          // resting spells
    XP_BLISS,                                                                            // after being petted
    XP_LISTEN,                                                                           // listening to you
    XP_SLY,                                                                              // the wink's lead-up
    XP_FLINCH,                                                                           // poked in the eye
    XP_BEAM,                                                                             // a really big smile
    XP_PUPPY,                                                                            // peeking up (or down) at you
    XP_WHEE,                                                                             // thrown up: whee!
    XP_GROOVE, XP_GROOVE_SHUT,                                                           // dancing to music
    XP_STARE, XP_STRAIN,                                                                 // a staring contest
    XP_SMUG, XP_GIDDY, XP_GASP, XP_DROOP, XP_SULK, XP_MISCHIEF, XP_WISH,                 // its moods and little stories
    XP_M_CHEERFUL, XP_M_PLAYFUL, XP_M_CURIOUS, XP_M_CONTENT, XP_M_DREAMY,                // its resting face in each
    XP_M_BORED, XP_M_SLEEPY, XP_M_GRUMPY, XP_M_LONELY,                                   // mood of the moment
    XP_CHARGED,                                                                          // plugged in: bolt eyes
    XP_PLEASED, XP_PLEASED_SQ,                                                           // pleased with himself (did you see?)
    XP_TOTAL
};

// Acted faces: when it *becomes* one of these, the face isn't just eased in, it's performed, the way
// an animator blocks a take: a beat of anticipation, the hit (pushed past the pose), a rebound, then a
// hold that keeps moving, one eye not quite doing what the other does, and an accent or two. Keys are
// offsets from the face's own pose (so they ride on any of its looks); `from` is how much of the face
// it came from is still showing. Each key has its own way in: a snap, an ease, a slow drift.
enum PerfEase : uint8_t { PF_LIN, PF_EASE, PF_SNAP, PF_OUT, PF_IN };
enum PerfEv : uint8_t { PV_NONE, PV_BLINK, PV_KICK };
enum : int8_t { PF_BOTH = 2, PF_A = 0, PF_B = 1 };  // A: the eye on the side it leans to; B: the other
struct PerfCh {
    int8_t ch = -1, eye = PF_BOTH;
    float v = 0.f;
};
struct PerfKey {
    float at;
    PerfEase ease;
    float from;
    PerfCh c[7];
    PerfEv ev = PV_NONE;
    float ea = 0.f, eb = 0.f;
};
struct Perf {
    int expr;
    float lag;  // the second eye a beat behind (s)
    const PerfKey* k;
    int n;
};
#define PCH(c, v) PerfCh{(int8_t)(c), PF_BOTH, (v)}
#define PCA(c, v) PerfCh{(int8_t)(c), PF_A, (v)}
#define PCB(c, v) PerfCh{(int8_t)(c), PF_B, (v)}

// Surprised: a flinch of a squint, then the eyes fly open past the pose (one wider), pupils pin to
// dots; it comes down a little, holds wide with the shock still on it, a double blink, then it eases.
const PerfKey kPerfSurprised[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.07f, PF_EASE, 1.f, {PCH(SCALE_Y, -0.14f), PCH(SCALE_X, 0.06f), PCH(FLAT_T, 0.25f), PCH(PUPIL_SZ, 0.12f), PCH(HEAD_Y, -0.05f)}},
    {0.14f, PF_SNAP, 0.f, {PCA(SCALE_Y, 0.32f), PCB(SCALE_Y, 0.18f), PCH(SCALE_X, -0.07f), PCH(PUPIL_SZ, -0.1f), PCH(HEAD_Y, 0.1f), PCH(TILT, 5.f)},
     PV_KICK, 0.f, 1.6f},
    {0.30f, PF_OUT, 0.f, {PCA(SCALE_Y, -0.02f), PCB(SCALE_Y, -0.07f), PCH(PUPIL_SZ, -0.06f), PCH(HEAD_Y, 0.02f)}},
    {0.48f, PF_EASE, 0.f, {PCA(SCALE_Y, 0.1f), PCB(SCALE_Y, -0.03f), PCH(PUPIL_SZ, -0.07f), PCH(TILT, 2.f), PCH(LOOK_Y, 0.06f)}},
    {1.55f, PF_LIN, 0.f, {PCA(SCALE_Y, 0.08f), PCB(SCALE_Y, -0.02f), PCH(PUPIL_SZ, -0.05f), PCH(LOOK_Y, 0.08f)}},
    {1.62f, PF_LIN, 0.f, {PCA(SCALE_Y, 0.08f), PCB(SCALE_Y, -0.02f), PCH(PUPIL_SZ, -0.05f), PCH(LOOK_Y, 0.08f)}, PV_BLINK, 0.f, 0.8f},
    {1.90f, PF_LIN, 0.f, {PCA(SCALE_Y, 0.05f), PCH(PUPIL_SZ, 0.f), PCH(LOOK_Y, 0.05f)}, PV_BLINK, 0.f, 0.8f},
    {2.70f, PF_EASE, 0.f, {}},
};
// Happy: a little breath up first (eyes open a touch, pupils lift), then the smile pops, squeezed
// past the pose with the head tipping; a rebound, a lopsided hold, a second "hehe" squeeze, settle.
const PerfKey kPerfHappy[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.11f, PF_EASE, 0.75f, {PCH(SCALE_Y, 0.07f), PCH(LOOK_Y, 0.12f), PCH(HEAD_Y, -0.04f)}},
    {0.24f, PF_SNAP, 0.f, {PCH(SCALE_Y, -0.11f), PCH(SCALE_X, 0.05f), PCH(LID_B, 0.22f), PCH(HEAD_Y, 0.07f), PCH(ROLL, 6.f), PCH(TILT, 4.f)},
     PV_KICK, 0.f, 1.1f},
    {0.42f, PF_OUT, 0.f, {PCH(SCALE_Y, 0.04f), PCH(LID_B, 0.f), PCH(ROLL, -1.f)}},
    {0.62f, PF_EASE, 0.f, {PCH(ROLL, 2.5f), PCA(LID_B, 0.1f), PCA(SCALE_Y, -0.03f)}},
    {1.15f, PF_LIN, 0.f, {PCH(ROLL, 2.f), PCA(LID_B, 0.08f), PCA(SCALE_Y, -0.02f), PCH(LOOK_X, 0.06f)}},
    {1.32f, PF_SNAP, 0.f, {PCH(SCALE_Y, -0.07f), PCH(LID_B, 0.14f), PCA(LID_B, 0.2f), PCH(HEAD_Y, 0.04f), PCH(ROLL, 3.f)}},
    {1.52f, PF_OUT, 0.f, {PCH(ROLL, 1.5f), PCA(LID_B, 0.05f), PCH(SCALE_Y, 0.01f)}},
    {2.50f, PF_EASE, 0.f, {}},
};
// Annoyed: it holds what it had for a beat (taking it in), then the lids come down slow and heavy,
// a touch too far; a flat stare that keeps sinking; a sharp side-eye, held; back, and a slow "ugh" blink.
const PerfKey kPerfAnnoyed[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.20f, PF_LIN, 1.f, {PCH(LOOK_Y, -0.05f), PCH(SCALE_Y, 0.03f)}},
    {0.62f, PF_OUT, 0.f, {PCH(SCALE_Y, -0.1f), PCB(SCALE_Y, -0.15f), PCH(OFF_Y, -0.02f), PCH(HEAD_Y, -0.05f), PCH(ROLL, -3.f)}},
    {0.95f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.03f), PCB(SCALE_Y, -0.07f), PCH(ROLL, -1.f)}},
    {1.40f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.04f), PCB(SCALE_Y, -0.09f), PCH(ROLL, -1.5f)}},
    {1.50f, PF_SNAP, 0.f, {PCH(LOOK_X, 0.95f), PCH(LOOK_Y, 0.05f), PCH(SCALE_Y, -0.06f), PCB(SCALE_Y, -0.11f), PCH(ROLL, -1.5f)}},
    {2.30f, PF_LIN, 0.f, {PCH(LOOK_X, 0.9f), PCH(LOOK_Y, 0.05f), PCH(SCALE_Y, -0.07f), PCB(SCALE_Y, -0.12f), PCH(ROLL, -1.5f)}},
    {2.46f, PF_SNAP, 0.f, {PCH(LOOK_X, 0.f), PCH(SCALE_Y, -0.04f), PCB(SCALE_Y, -0.08f), PCH(ROLL, -1.f)}},
    {2.62f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.04f), PCB(SCALE_Y, -0.08f), PCH(ROLL, -1.f)}, PV_BLINK, 0.06f, 1.4f},
    {3.50f, PF_EASE, 0.f, {}},
};
// Joy: eyes lift wide for a blink of a moment, then the arcs pop with the head thrown up, and a
// couple of little giggle bounces before it settles.
const PerfKey kPerfJoy[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.10f, PF_EASE, 0.6f, {PCH(SCALE_Y, 0.1f), PCH(LOOK_Y, 0.15f), PCH(HEAD_Y, -0.03f)}},
    {0.22f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.12f), PCH(SCALE_X, 0.06f), PCH(SCALE_Y, -0.1f), PCH(ROLL, 5.f)}, PV_KICK, 0.f, 1.8f},
    {0.40f, PF_OUT, 0.f, {PCH(HEAD_Y, -0.02f), PCH(SCALE_Y, 0.04f), PCH(ROLL, 1.f)}},
    {0.60f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.06f), PCH(SCALE_Y, -0.05f), PCH(ROLL, 3.f)}},
    {0.78f, PF_OUT, 0.f, {PCH(ROLL, 1.f)}},
    {0.96f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.04f), PCH(ROLL, 3.f), PCA(SCALE_Y, -0.04f)}},
    {1.15f, PF_OUT, 0.f, {PCH(ROLL, 2.f)}},
    {1.90f, PF_LIN, 0.f, {PCH(ROLL, 1.5f)}},
    {2.60f, PF_EASE, 0.f, {}},
};
// Sad: a beat where it only half takes it in (a small "oh": eyes open a touch), then a slow sink past
// the pose with the inner corners lifting and the pupils welling; a sniffle, then it looks down and away.
const PerfKey kPerfSad[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.28f, PF_EASE, 1.f, {PCH(SCALE_Y, 0.05f), PCH(PUPIL_SZ, 0.05f)}},
    {0.95f, PF_EASE, 0.f, {PCH(HEAD_Y, -0.08f), PCH(SCALE_Y, -0.06f), PCH(OFF_Y, -0.02f), PCH(LID_T_ANG, -0.15f), PCH(PUPIL_SZ, 0.07f)}},
    {1.35f, PF_EASE, 0.f, {PCH(HEAD_Y, -0.03f), PCH(LID_T_ANG, -0.1f), PCH(PUPIL_SZ, 0.06f)}, PV_BLINK, 0.1f, 1.5f},
    {1.85f, PF_LIN, 0.f, {PCH(HEAD_Y, -0.03f), PCH(LID_T_ANG, -0.1f), PCH(PUPIL_SZ, 0.06f)}},
    {1.95f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.03f), PCH(HEAD_Y, 0.02f), PCH(LID_T_ANG, -0.12f), PCH(PUPIL_SZ, 0.06f)}},
    {2.15f, PF_OUT, 0.f, {PCH(HEAD_Y, -0.04f), PCH(LID_T_ANG, -0.1f), PCH(PUPIL_SZ, 0.06f)}},
    {2.70f, PF_EASE, 0.f, {PCH(LOOK_X, 0.3f), PCH(LOOK_Y, -0.1f), PCB(SCALE_Y, -0.03f), PCH(HEAD_Y, -0.04f), PCH(PUPIL_SZ, 0.05f)}},
    {4.00f, PF_LIN, 0.f, {PCH(LOOK_X, 0.27f), PCH(LOOK_Y, -0.1f), PCB(SCALE_Y, -0.03f), PCH(HEAD_Y, -0.04f), PCH(PUPIL_SZ, 0.05f)}},
    {4.80f, PF_EASE, 0.f, {}},
};
// Angry: it gathers itself (a crouch), then the brows slam down past the pose as it leans in, pupils
// tightening; a huff that puffs it up and lets it down; one brow stays lower while it glares.
const PerfKey kPerfAngry[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.12f, PF_EASE, 0.9f, {PCH(SCALE_Y, -0.08f), PCH(HEAD_Y, -0.06f), PCH(LEAN, -0.02f)}},
    {0.26f, PF_SNAP, 0.f, {PCH(LID_T_ANG, 0.2f), PCH(LID_T, 0.1f), PCH(SCALE_X, 0.06f), PCH(LEAN, 0.04f), PCH(HEAD_Y, -0.06f), PCH(PUPIL_SZ, -0.12f)},
     PV_KICK, 0.f, -1.2f},
    {0.42f, PF_OUT, 0.f, {PCH(LID_T_ANG, 0.05f), PCH(LEAN, 0.01f), PCB(LID_T, 0.04f)}},
    {1.00f, PF_LIN, 0.f, {PCH(LID_T_ANG, 0.06f), PCH(LEAN, 0.01f), PCB(LID_T, 0.05f)}},
    {1.12f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.06f), PCH(LEAN, 0.03f), PCH(HEAD_Y, 0.03f), PCB(LID_T, 0.05f)}},
    {1.32f, PF_OUT, 0.f, {PCH(SCALE_Y, -0.04f), PCH(HEAD_Y, -0.04f), PCH(LID_T_ANG, 0.06f), PCB(LID_T, 0.06f)}},
    {2.30f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.02f), PCH(HEAD_Y, -0.03f), PCH(LID_T_ANG, 0.06f), PCB(LID_T, 0.06f)}},
    {3.00f, PF_EASE, 0.f, {}},
};
// Scared: a flinch (it shrinks back, eyes squeezed small), then the eyes blow wide (one wider), and
// it darts a look one way, the other, and back, still shrunk back.
const PerfKey kPerfScared[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.06f, PF_SNAP, 1.f, {PCH(SCALE_Y, -0.2f), PCH(SCALE_X, -0.05f), PCH(LEAN, -0.06f), PCH(HEAD_Y, -0.06f)}, PV_KICK, 0.f, -1.5f},
    {0.18f, PF_SNAP, 0.f, {PCA(SCALE_Y, 0.24f), PCB(SCALE_Y, 0.12f), PCH(LEAN, -0.05f), PCH(PUPIL_SZ, -0.06f), PCH(LOOK_Y, -0.1f)}},
    {0.36f, PF_OUT, 0.f, {PCA(SCALE_Y, 0.02f), PCB(SCALE_Y, -0.03f), PCH(LEAN, -0.06f)}},
    {0.70f, PF_LIN, 0.f, {PCA(SCALE_Y, 0.03f), PCB(SCALE_Y, -0.02f), PCH(LEAN, -0.06f)}},
    {0.78f, PF_SNAP, 0.f, {PCH(LOOK_X, 0.55f), PCA(SCALE_Y, 0.03f), PCH(LEAN, -0.06f)}},
    {1.02f, PF_LIN, 0.f, {PCH(LOOK_X, 0.52f), PCA(SCALE_Y, 0.03f), PCH(LEAN, -0.06f)}},
    {1.10f, PF_SNAP, 0.f, {PCH(LOOK_X, -0.5f), PCB(SCALE_Y, 0.03f), PCH(LEAN, -0.06f)}},
    {1.38f, PF_LIN, 0.f, {PCH(LOOK_X, -0.47f), PCB(SCALE_Y, 0.03f), PCH(LEAN, -0.06f)}},
    {1.48f, PF_SNAP, 0.f, {PCH(LOOK_X, 0.f), PCH(LEAN, -0.04f)}},
    {2.60f, PF_EASE, 0.f, {}},
};
// Suspicious: a beat, then the eyes narrow slowly as they slide the *other* way first; a snap across
// to the side it's suspicious of, held; a quick check back over the shoulder, and back again.
const PerfKey kPerfSuspicious[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.15f, PF_LIN, 1.f, {}},
    {0.55f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.08f), PCA(SCALE_Y, -0.03f), PCH(LOOK_X, -1.f), PCH(HEAD_X, 0.06f)}},
    {1.10f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.09f), PCA(SCALE_Y, -0.03f), PCH(LOOK_X, -0.98f), PCH(HEAD_X, 0.06f)}},
    {1.20f, PF_SNAP, 0.f, {PCH(SCALE_Y, -0.1f), PCH(LOOK_X, 0.18f), PCH(HEAD_X, -0.04f)}},
    {1.95f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.11f), PCH(LOOK_X, 0.15f), PCH(HEAD_X, -0.04f)}},
    {2.06f, PF_SNAP, 0.f, {PCH(SCALE_Y, -0.08f), PCH(LOOK_X, -0.9f)}},
    {2.40f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.08f), PCH(LOOK_X, -0.88f)}},
    {2.52f, PF_SNAP, 0.f, {PCH(SCALE_Y, -0.06f), PCH(LOOK_X, 0.f)}},
    {3.30f, PF_EASE, 0.f, {}},
};
// Curious: a small lean back and widen (huh?), then the tilt swings past the pose as it leans in, pupils
// opening; it holds, then tips the other way for a second look, and the pupils open a little more.
const PerfKey kPerfCurious[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.10f, PF_EASE, 0.8f, {PCH(LEAN, -0.02f), PCH(SCALE_Y, 0.06f), PCH(PUPIL_SZ, 0.05f)}},
    {0.32f, PF_OUT, 0.f, {PCH(ROLL, 6.f), PCH(LEAN, 0.04f), PCH(PUPIL_SZ, 0.12f), PCA(SCALE_Y, 0.08f)}, PV_KICK, 0.6f, 0.4f},
    {0.58f, PF_EASE, 0.f, {PCH(ROLL, 1.f), PCH(LEAN, 0.02f), PCH(PUPIL_SZ, 0.08f)}},
    {1.30f, PF_LIN, 0.f, {PCH(ROLL, 1.5f), PCH(LEAN, 0.03f), PCH(PUPIL_SZ, 0.08f)}},
    {1.60f, PF_EASE, 0.f, {PCH(ROLL, -5.f), PCH(LOOK_Y, 0.06f), PCH(LEAN, 0.03f), PCH(PUPIL_SZ, 0.1f)}},
    {2.30f, PF_LIN, 0.f, {PCH(ROLL, -4.5f), PCH(LOOK_Y, 0.06f), PCH(LEAN, 0.03f), PCH(PUPIL_SZ, 0.12f)}},
    {2.70f, PF_EASE, 0.f, {PCH(LEAN, 0.02f), PCH(PUPIL_SZ, 0.08f)}},
    {3.40f, PF_EASE, 0.f, {}},
};
// Sleepy: it drifts down slowly, too far; catches itself (a little start, eyes up), and sinks again.
const PerfKey kPerfSleepy[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.40f, PF_LIN, 0.8f, {}},
    {1.40f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.1f), PCH(HEAD_Y, -0.06f), PCH(ROLL, 3.f)}},
    {1.95f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.12f), PCH(HEAD_Y, -0.07f), PCH(ROLL, 3.5f)}},
    {2.08f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.08f), PCH(HEAD_Y, 0.04f), PCH(ROLL, 1.f)}, PV_KICK, 0.f, 0.8f},
    {2.40f, PF_OUT, 0.f, {PCH(SCALE_Y, 0.03f)}},
    {2.70f, PF_LIN, 0.f, {PCH(SCALE_Y, 0.02f)}, PV_BLINK, 0.12f, 1.8f},
    {3.60f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.06f), PCH(HEAD_Y, -0.04f), PCH(ROLL, 2.f)}},
    {4.60f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.08f), PCH(HEAD_Y, -0.05f), PCH(ROLL, 2.5f)}},
    {5.40f, PF_EASE, 0.f, {}},
};
// Anxious: it shrinks back at once, the brows going up; holds small and worried, and swallows.
const PerfKey kPerfAnxious[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.08f, PF_SNAP, 1.f, {PCH(SCALE_Y, -0.1f), PCH(LEAN, -0.04f), PCH(HEAD_Y, -0.05f)}},
    {0.26f, PF_OUT, 0.f, {PCH(LEAN, -0.04f), PCH(SCALE_X, -0.04f), PCH(LID_T_ANG, -0.12f)}},
    {0.62f, PF_EASE, 0.f, {PCH(LEAN, -0.02f), PCH(LID_T_ANG, -0.08f)}},
    {1.40f, PF_LIN, 0.f, {PCH(LEAN, -0.03f), PCH(LID_T_ANG, -0.08f), PCB(SCALE_Y, -0.04f)}},
    {1.58f, PF_SNAP, 0.f, {PCH(SCALE_Y, -0.06f), PCH(HEAD_Y, -0.03f), PCH(LID_T_ANG, -0.1f)}},
    {1.80f, PF_OUT, 0.f, {PCH(LEAN, -0.02f), PCH(LID_T_ANG, -0.06f)}},
    {2.60f, PF_EASE, 0.f, {}},
};
// Bored: nothing for a moment, a slow sag, one long sigh (up a little, then down further), and its
// eyes drift off to nowhere.
const PerfKey kPerfBored[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.30f, PF_LIN, 1.f, {}},
    {0.95f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.06f), PCH(HEAD_Y, -0.04f), PCH(ROLL, -2.f)}},
    {1.60f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.07f), PCH(HEAD_Y, -0.04f), PCH(ROLL, -2.f)}},
    {1.90f, PF_EASE, 0.f, {PCH(SCALE_Y, 0.03f), PCH(HEAD_Y, 0.02f), PCH(ROLL, -1.f)}},
    {2.50f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.09f), PCH(HEAD_Y, -0.07f), PCH(ROLL, -3.f)}},
    {3.20f, PF_EASE, 0.f, {PCH(SCALE_Y, -0.07f), PCH(HEAD_Y, -0.05f), PCH(ROLL, -2.f), PCH(LOOK_X, 0.32f), PCH(LOOK_Y, 0.05f)}},
    {4.20f, PF_LIN, 0.f, {PCH(SCALE_Y, -0.07f), PCH(HEAD_Y, -0.05f), PCH(ROLL, -2.f), PCH(LOOK_X, 0.34f), PCH(LOOK_Y, 0.05f)}},
    {4.90f, PF_EASE, 0.f, {}},
};
// Proud: a little tuck, then the chin goes up past the pose with a pleased squint; a "hmph" of a nod.
const PerfKey kPerfProud[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.12f, PF_EASE, 0.7f, {PCH(HEAD_Y, -0.06f), PCH(SCALE_Y, 0.04f)}},
    {0.32f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.1f), PCH(LEAN, -0.03f), PCH(ROLL, -4.f), PCH(LID_B, 0.15f)}, PV_KICK, 0.f, 1.4f},
    {0.52f, PF_OUT, 0.f, {PCH(HEAD_Y, 0.02f), PCH(ROLL, -2.f), PCH(LID_B, 0.04f)}},
    {0.78f, PF_EASE, 0.f, {PCH(ROLL, -1.f), PCA(LID_B, 0.08f)}},
    {1.60f, PF_LIN, 0.f, {PCH(ROLL, -1.5f), PCA(LID_B, 0.08f)}},
    {1.78f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.05f), PCH(LID_B, 0.12f), PCA(LID_B, 0.16f), PCH(ROLL, -2.f)}},
    {2.00f, PF_OUT, 0.f, {PCA(LID_B, 0.06f), PCH(ROLL, -1.f)}},
    {2.90f, PF_EASE, 0.f, {}},
};
// Pouty: a beat, then it sinks smaller and looks further away than it means to, pupils welling; a
// sneaky peek back at you, and away again, harder.
const PerfKey kPerfPouty[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.20f, PF_LIN, 1.f, {}},
    {0.70f, PF_EASE, 0.f, {PCH(HEAD_Y, -0.06f), PCH(SCALE_Y, -0.05f), PCH(PUPIL_SZ, 0.12f), PCH(LOOK_X, 0.12f), PCH(ROLL, -3.f)}},
    {1.00f, PF_EASE, 0.f, {PCH(HEAD_Y, -0.02f), PCH(PUPIL_SZ, 0.08f), PCH(LOOK_X, 0.06f)}},
    {2.20f, PF_LIN, 0.f, {PCH(HEAD_Y, -0.02f), PCH(PUPIL_SZ, 0.1f), PCH(LOOK_X, 0.06f)}},
    {2.40f, PF_SNAP, 0.f, {PCH(LOOK_X, -0.35f), PCH(LOOK_Y, 0.25f), PCH(HEAD_X, -0.03f), PCH(PUPIL_SZ, 0.1f)}},
    {2.75f, PF_LIN, 0.f, {PCH(LOOK_X, -0.33f), PCH(LOOK_Y, 0.24f), PCH(HEAD_X, -0.03f), PCH(PUPIL_SZ, 0.1f)}},
    {2.86f, PF_SNAP, 0.f, {PCH(LOOK_X, 0.12f), PCH(LOOK_Y, -0.05f), PCH(ROLL, -4.f), PCH(HEAD_Y, -0.04f), PCH(PUPIL_SZ, 0.1f)}},
    {3.10f, PF_OUT, 0.f, {PCH(LOOK_X, 0.08f), PCH(ROLL, -2.5f), PCH(HEAD_Y, -0.02f), PCH(PUPIL_SZ, 0.08f)}},
    {4.20f, PF_EASE, 0.f, {}},
};
// Excited: a crouch, then up it springs (pupils opening wide), and two smaller bounces, side to side.
const PerfKey kPerfExcited[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.08f, PF_EASE, 0.8f, {PCH(SCALE_Y, -0.1f), PCH(SCALE_X, 0.05f), PCH(HEAD_Y, -0.06f)}},
    {0.20f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.14f), PCH(SCALE_X, -0.05f), PCH(PUPIL_SZ, 0.15f), PCH(HEAD_Y, 0.1f)}, PV_KICK, 0.f, 2.2f},
    {0.34f, PF_OUT, 0.f, {PCH(SCALE_Y, -0.04f), PCH(PUPIL_SZ, 0.08f)}},
    {0.50f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.08f), PCH(HEAD_Y, 0.06f), PCH(ROLL, 4.f), PCH(PUPIL_SZ, 0.1f)}},
    {0.64f, PF_OUT, 0.f, {PCH(SCALE_Y, -0.02f), PCH(ROLL, -2.f), PCH(PUPIL_SZ, 0.06f)}},
    {0.80f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.05f), PCH(ROLL, -3.f), PCH(HEAD_Y, 0.04f), PCH(PUPIL_SZ, 0.08f)}},
    {0.96f, PF_OUT, 0.f, {PCH(PUPIL_SZ, 0.06f)}},
    {1.60f, PF_LIN, 0.f, {PCA(PUPIL_SZ, 0.08f), PCB(PUPIL_SZ, 0.04f)}},
    {2.20f, PF_EASE, 0.f, {}},
};
// Laughing: a breath in, then it bursts (head back, the > < squeezing), and laughs in little pulses.
const PerfKey kPerfLaughing[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.10f, PF_EASE, 0.7f, {PCH(SCALE_Y, 0.08f), PCH(HEAD_Y, -0.03f)}},
    {0.22f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.1f), PCH(LEAN, 0.03f), PCH(SCALE_X, 0.06f), PCH(ROLL, 5.f)}, PV_KICK, 0.f, 2.f},
    {0.40f, PF_OUT, 0.f, {PCH(HEAD_Y, 0.02f), PCH(ROLL, 3.f)}},
    {0.55f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.07f), PCH(SCALE_Y, -0.05f), PCH(ROLL, 4.f)}},
    {0.70f, PF_OUT, 0.f, {PCH(ROLL, 3.f)}},
    {0.85f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.06f), PCH(SCALE_Y, -0.04f), PCH(ROLL, 4.f)}},
    {1.00f, PF_OUT, 0.f, {PCH(ROLL, 3.f)}},
    {1.15f, PF_SNAP, 0.f, {PCH(HEAD_Y, 0.05f), PCH(ROLL, 4.f)}},
    {1.30f, PF_OUT, 0.f, {PCH(ROLL, 2.f)}},
    {2.20f, PF_LIN, 0.f, {PCH(ROLL, 2.f)}},
    {2.80f, PF_EASE, 0.f, {}},
};
// Love (heart eyes: special days only): it melts into them, a slow dreamy sway one way and the other.
const PerfKey kPerfLove[] = {
    {0.00f, PF_LIN, 1.f, {}},
    {0.14f, PF_EASE, 0.85f, {PCH(SCALE_Y, -0.05f), PCH(HEAD_Y, -0.03f)}},
    {0.34f, PF_SNAP, 0.f, {PCH(SCALE_Y, 0.08f), PCH(HEAD_Y, 0.05f), PCH(LEAN, 0.02f)}, PV_KICK, 0.f, 0.9f},
    {0.60f, PF_OUT, 0.f, {PCH(SCALE_Y, 0.f), PCH(HEAD_Y, 0.02f), PCH(ROLL, 2.f)}},
    {1.40f, PF_EASE, 0.f, {PCH(ROLL, 5.f), PCH(HEAD_Y, 0.03f), PCA(LID_B, 0.08f)}},
    {2.40f, PF_EASE, 0.f, {PCH(ROLL, -4.f), PCH(HEAD_Y, 0.03f), PCB(LID_B, 0.08f)}},
    {3.20f, PF_EASE, 0.f, {PCH(ROLL, 1.f), PCH(HEAD_Y, 0.01f)}},
    {3.80f, PF_EASE, 0.f, {}},
};
// Every other face (the ones its little stories and reactions are made of, and the rest): a short
// arrival in its own character, worked out from where it came from (from > 1: a wind-up the other way
// first; from < 0: past the pose). Short, so they sit inside a story's own timing.
const PerfKey kAccSnap[] = {  // quick ones: a tiny wind-up, a hit past the pose, a rebound
    {0.00f, PF_LIN, 1.f, {}},
    {0.05f, PF_EASE, 1.1f, {}},
    {0.16f, PF_SNAP, -0.2f, {}},
    {0.28f, PF_OUT, 0.06f, {}},
    {0.42f, PF_EASE, 0.f, {}},
};
const PerfKey kAccSoft[] = {  // gentle ones: a beat, then they ease in, a little past, and settle
    {0.00f, PF_LIN, 1.f, {}},
    {0.08f, PF_LIN, 0.97f, {}},
    {0.46f, PF_EASE, -0.08f, {}},
    {0.78f, PF_EASE, 0.f, {}},
};
const PerfKey kAccHeavy[] = {  // heavy ones: a slow sag that goes too far, and comes back up a touch
    {0.00f, PF_LIN, 1.f, {}},
    {0.18f, PF_IN, 0.9f, {}},
    {0.70f, PF_EASE, -0.13f, {}},
    {1.10f, PF_EASE, 0.f, {}},
};
#undef PCH
#undef PCA
#undef PCB
const Perf kPerfs[] = {
    {PET_EXPR_SURPRISED, 0.035f, kPerfSurprised, (int)(sizeof(kPerfSurprised) / sizeof(PerfKey))},
    {PET_EXPR_HAPPY, 0.05f, kPerfHappy, (int)(sizeof(kPerfHappy) / sizeof(PerfKey))},
    {PET_EXPR_ANNOYED, 0.08f, kPerfAnnoyed, (int)(sizeof(kPerfAnnoyed) / sizeof(PerfKey))},    {PET_EXPR_JOY, 0.04f, kPerfJoy, (int)(sizeof(kPerfJoy) / sizeof(PerfKey))},
    {PET_EXPR_SAD, 0.09f, kPerfSad, (int)(sizeof(kPerfSad) / sizeof(PerfKey))},
    {PET_EXPR_ANGRY, 0.04f, kPerfAngry, (int)(sizeof(kPerfAngry) / sizeof(PerfKey))},
    {PET_EXPR_SCARED, 0.03f, kPerfScared, (int)(sizeof(kPerfScared) / sizeof(PerfKey))},
    {PET_EXPR_SUSPICIOUS, 0.07f, kPerfSuspicious, (int)(sizeof(kPerfSuspicious) / sizeof(PerfKey))},
    {PET_EXPR_CURIOUS, 0.06f, kPerfCurious, (int)(sizeof(kPerfCurious) / sizeof(PerfKey))},
    {PET_EXPR_SLEEPY, 0.12f, kPerfSleepy, (int)(sizeof(kPerfSleepy) / sizeof(PerfKey))},
    {PET_EXPR_ANXIOUS, 0.04f, kPerfAnxious, (int)(sizeof(kPerfAnxious) / sizeof(PerfKey))},
    {PET_EXPR_BORED, 0.1f, kPerfBored, (int)(sizeof(kPerfBored) / sizeof(PerfKey))},
    {PET_EXPR_PROUD, 0.06f, kPerfProud, (int)(sizeof(kPerfProud) / sizeof(PerfKey))},
    {PET_EXPR_POUTY, 0.08f, kPerfPouty, (int)(sizeof(kPerfPouty) / sizeof(PerfKey))},
    {PET_EXPR_EXCITED, 0.03f, kPerfExcited, (int)(sizeof(kPerfExcited) / sizeof(PerfKey))},
    {PET_EXPR_LAUGHING, 0.03f, kPerfLaughing, (int)(sizeof(kPerfLaughing) / sizeof(PerfKey))},
    {PET_EXPR_LOVE, 0.05f, kPerfLove, (int)(sizeof(kPerfLove) / sizeof(PerfKey))},
};
const Perf* perfFor(int expr) {
    for (const Perf& f : kPerfs)
        if (f.expr == expr) return &f;
    return nullptr;
}
const Perf kAccs[3] = {
    {-1, 0.035f, kAccSnap, (int)(sizeof(kAccSnap) / sizeof(PerfKey))},
    {-1, 0.06f, kAccSoft, (int)(sizeof(kAccSoft) / sizeof(PerfKey))},
    {-1, 0.09f, kAccHeavy, (int)(sizeof(kAccHeavy) / sizeof(PerfKey))},
};
// which arrival a face without a take of its own gets
const Perf* accentFor(int expr) {
    switch (expr) {
        case PET_EXPR_ASLEEP: return nullptr;  // (falling asleep is its own story)
        case XP_POP: case XP_NOTICE: case XP_STARTLE: case XP_DELIGHT: case XP_FLINCH: case XP_WHEE: case XP_GASP:
        case XP_CHOO: case XP_HIC: case XP_BEAM: case XP_GIDDY: case XP_MISCHIEF: case XP_STARE: case XP_CHARGED:
        case PET_EXPR_WINK:
            return &kAccs[0];
        case XP_GROGGY: case XP_DROWSY: case XP_NOD: case XP_SIGH: case XP_DROOP: case XP_SULK: case XP_YAWN:
        case XP_M_SLEEPY: case XP_M_BORED: case XP_M_LONELY: case XP_STRAIN:
            return &kAccs[2];
        default: return &kAccs[1];
    }
}
float perfEase(PerfEase e, float u) {
    switch (e) {
        case PF_EASE: return u * u * u * (u * (u * 6.f - 15.f) + 10.f);
        case PF_SNAP: return 1.f - (1.f - u) * (1.f - u) * (1.f - u);
        case PF_OUT: return 1.f - (1.f - u) * (1.f - u);
        case PF_IN: return u * u;
        default: return u;
    }
}

// The table of faces (~10 KB, filled in at start-up). A board can put it in its big, slower memory
// (PET_BIG_TABLE: the firmware makes it EXT_RAM_BSS_ATTR), as it's read a handful of times a frame.
#if defined(PET_BIG_TABLE_PSRAM) && defined(ESP_PLATFORM)
#include "esp_attr.h"
#define PET_BIG_TABLE EXT_RAM_BSS_ATTR
#else
#define PET_BIG_TABLE
#endif
PET_BIG_TABLE Expr gExpr[XP_TOTAL];

void neutralPose(float* p) {
    std::fill(p, p + POSE_N, 0.f);
    p[SCALE_X] = p[SCALE_Y] = p[PUPIL_SZ] = p[LEAN] = 1.f;
}

// Fills in expression id. `both` sets channels on both eyes, then `right` and `left` override one
// eye each (screen-right and screen-left). Any channel not given stays neutral.
void defineExpr(int id, const char* name, float speed, std::initializer_list<PoseKV> both,
                std::initializer_list<PoseKV> right = {}, std::initializer_list<PoseKV> left = {}) {
    Expr& e = gExpr[id];
    e.name = name;
    e.speed = speed;
    e.pub = id < PET_EXPR_COUNT ? id : PET_EXPR_SLEEPY;
    neutralPose(e.r);
    neutralPose(e.l);
    for (auto kv : both) e.r[kv.ch] = e.l[kv.ch] = kv.v;
    for (auto kv : right) e.r[kv.ch] = kv.v;
    for (auto kv : left) e.l[kv.ch] = kv.v;
}

// How often (rate, times normal) and how slowly it blinks while showing face id.
void blinkStyle(int id, float rate, float slow = 1.f) {
    gExpr[id].blinkRate = rate;
    gExpr[id].blinkSlow = slow;
}

// Every face, defined once at start-up. Most moods change the eye's shape (smooth outlines, big
// changes of width and height, pupils that shrink and drop) rather than drawing lids over it; lids
// are kept for blinks, sleep, the thin happy arcs and the slanted angry and sad looks.
// To tweak a face, change its numbers here. To add one, add an XP_ id to the enum above, define it
// here and set its .pub so pet_get_state has something to report.
struct ExprTable {
    ExprTable() {
        defineExpr(PET_EXPR_NEUTRAL, "Neutral", 1.f, {});
        defineExpr(PET_EXPR_HAPPY, "Happy", 1.f,  // smiling domes, pupils sitting low
                   {{FLAT_B, 0.5f}, {LID_B, 0.36f}, {SCALE_Y, 0.86f}, {SCALE_X, 0.98f}, {LOOK_Y, -0.45f}, {TILT, 19.f},
                    {ROLL, 4.f}, {HEAD_Y, 0.06f}},
                   {{SCALE_Y, 0.92f}}, {{SCALE_Y, 0.82f}, {LID_B, 0.44f}});
        defineExpr(PET_EXPR_JOY, "Joy", 1.2f,  // thin arcs
                   {{LID_B, 1.f}, {SCALE_X, 0.94f}, {SCALE_Y, 0.8f}, {TILT, 19.f}, {HEAD_Y, 0.1f}, {LEAN, 1.03f}});
        defineExpr(PET_EXPR_SAD, "Sad", 0.6f,  // wide and short, the top scooped with the inner corners up, tiny pupils
                   {{LID_T, 0.34f}, {LID_T_ANG, -0.9f}, {LID_T_CRV, 0.1f}, {FLAT_B, 0.35f}, {SCALE_X, 1.1f},
                    {SCALE_Y, 0.82f}, {PUPIL_SZ, 0.4f}, {LOOK_Y, -0.15f}, {OFF_Y, -0.04f}, {TILT, 19.f}, {POINT, 0.25f},
                    {ROLL, -4.f}, {HEAD_Y, -0.25f}, {LEAN, 0.97f}},
                   {}, {{SCALE_Y, 0.74f}, {SCALE_X, 1.04f}, {LID_T, 0.4f}});
        defineExpr(PET_EXPR_ANGRY, "Angry", 1.4f,  // a deep, straight cut sloping down to the nose; smaller, lower eyes
                   {{LID_T, 0.5f}, {LID_T_ANG, 1.3f}, {FLAT_B, 0.2f}, {PUPIL_SZ, 0.5f}, {LOOK_Y, -0.05f},
                    {SCALE_X, 0.95f}, {SCALE_Y, 0.9f}, {OFF_Y, -0.04f}, {TILT, 12.f}, {POINT, 0.4f}, {HEAD_Y, -0.12f},
                    {LEAN, 1.01f}},
                   {{LID_T, 0.56f}, {SCALE_Y, 0.86f}}, {{LID_T, 0.46f}, {SCALE_Y, 0.95f}});
        defineExpr(PET_EXPR_SURPRISED, "Surprised", 2.2f,  // tall, straight, small pupils
                   {{SCALE_X, 1.08f}, {SCALE_Y, 1.3f}, {PUPIL_SZ, 0.38f}, {TILT, 12.f}, {HEAD_Y, 0.08f}},
                   {{SCALE_Y, 1.37f}}, {{SCALE_Y, 1.22f}, {SCALE_X, 1.03f}});
        defineExpr(PET_EXPR_SCARED, "Scared", 1.8f,  // huge, leaning in, dot pupils dropped low
                   {{SCALE_X, 0.9f}, {SCALE_Y, 1.42f}, {PUPIL_SZ, 0.28f}, {LOOK_Y, -0.6f}, {TILT, 30.f},
                    {SHIVER, 1.f}, {HEAD_Y, -0.05f}},
                   {{SCALE_Y, 1.48f}}, {{SCALE_Y, 1.32f}, {SCALE_X, 0.86f}});
        defineExpr(PET_EXPR_SUSPICIOUS, "Suspicious", 0.8f,
                   {{LOOK_X, 0.75f}, {PUPIL_SZ, 0.72f}, {LID_B, 0.3f}, {POINT, 0.35f}, {HEAD_X, -0.12f}, {ROLL, -3.f},
                    {TILT, 19.f}},
                   {{FLAT_T, 0.9f}, {SCALE_Y, 0.52f}, {SCALE_X, 1.08f}},
                   {{FLAT_T, 0.6f}, {SCALE_Y, 0.72f}, {SCALE_X, 1.04f}});
        defineExpr(PET_EXPR_CURIOUS, "Curious", 1.f, {{PUPIL_SZ, 1.1f}, {ROLL, 12.f}, {HEAD_Y, 0.06f}, {LEAN, 1.03f}},
                   {{SCALE_X, 1.08f}, {SCALE_Y, 1.14f}},
                   {{FLAT_T, 0.5f}, {SCALE_Y, 0.8f}, {TILT, 19.f}});
        defineExpr(PET_EXPR_SLEEPY, "Sleepy", 0.35f,  // wide, flat-topped, big heavy pupils
                   {{FLAT_T, 0.9f}, {SCALE_Y, 0.55f}, {SCALE_X, 1.08f}, {PUPIL_SZ, 1.15f}, {LOOK_Y, 0.2f},
                    {TILT, 19.f}, {ROLL, 6.f}, {HEAD_Y, -0.2f}},
                   {{SCALE_Y, 0.5f}, {FLAT_T, 0.95f}}, {{SCALE_Y, 0.6f}, {FLAT_T, 0.85f}});
        defineExpr(PET_EXPR_ASLEEP, "Asleep", 0.3f,
                   {{LID_T, 1.f}, {OFF_Y, -0.03f}, {ROLL, 8.f}, {HEAD_Y, -0.3f}, {LEAN, 0.97f}});
        defineExpr(PET_EXPR_DIZZY, "Dizzy", 1.f, {{FLAT_T, 0.3f}, {SCALE_Y, 0.9f}, {PUPIL_SZ, 0.8f}});
        defineExpr(PET_EXPR_ANXIOUS, "Anxious", 1.1f,  // shrinking back, worried brows, small pupils, trembling
                   {{LID_T, 0.24f}, {LID_T_ANG, -0.8f}, {LID_T_CRV, 0.05f}, {SCALE_X, 0.92f}, {SCALE_Y, 1.02f},
                    {PUPIL_SZ, 0.45f}, {LOOK_Y, -0.05f}, {TILT, 12.f}, {POINT, 0.2f}, {ROLL, 4.f}, {HEAD_Y, -0.1f},
                    {LEAN, 0.92f}, {SHIVER, 0.5f}},
                   {{SCALE_Y, 1.08f}}, {{SCALE_Y, 0.96f}, {LID_T, 0.3f}});  // (and its eyes dart about, looking for whatever that was)
        defineExpr(PET_EXPR_ANNOYED, "Annoyed", 1.2f,  // half-lidded glare
                   {{LID_T, 0.36f}, {LID_T_ANG, 0.55f}, {FLAT_T, 0.5f}, {SCALE_Y, 0.72f}, {SCALE_X, 1.06f}, {LOOK_Y, 0.3f},
                    {PUPIL_SZ, 0.72f}, {POINT, 0.3f}, {TILT, 19.f}, {ROLL, -8.f}, {HEAD_Y, -0.08f}},
                   {{LID_T, 0.44f}, {SCALE_Y, 0.66f}}, {{LID_T, 0.3f}, {SCALE_Y, 0.78f}});
        // wake-up sequence poses
        defineExpr(XP_GROGGY, "Groggy", 1.f,  // heavy-lidded, looking down, head drooping
                   {{LID_T, 0.5f}, {FLAT_T, 0.5f}, {SCALE_Y, 0.78f}, {SCALE_X, 1.04f}, {LOOK_Y, -0.35f},
                    {PUPIL_SZ, 1.12f}, {ROLL, 9.f}, {HEAD_Y, -0.28f}, {LEAN, 0.98f}, {TILT, 12.f}});
        defineExpr(XP_STRETCH, "Stretch", 1.f,  // eyes squeezed shut and stretched wide, face reaching up
                   {{LID_T, 1.f}, {SCALE_X, 1.22f}, {SCALE_Y, 0.8f}, {ROLL, -9.f}, {HEAD_Y, 0.45f},
                    {LEAN, 1.08f}, {TILT, 19.f}});
        defineExpr(XP_POP, "Awake", 1.f,  // wide awake
                   {{SCALE_X, 1.02f}, {SCALE_Y, 1.12f}, {PUPIL_SZ, 0.82f}, {HEAD_Y, 0.05f}, {LEAN, 0.98f}});
        // poses for falling asleep (kFallAsleep)
        defineExpr(XP_INHALE, "Inhale", 1.f,  // the big breath in (a yawn, a sigh): stretching tall and thin
                   {{SCALE_Y, 1.1f}, {SCALE_X, 0.95f}, {LID_T, 0.15f}, {LOOK_Y, 0.15f}, {HEAD_Y, 0.15f},
                    {LEAN, 1.02f}});
        defineExpr(XP_YAWN, "Yawn", 1.f,  // eyes squeezed shut, head tipped back
                   {{LID_T, 1.f}, {SCALE_X, 1.18f}, {SCALE_Y, 0.82f}, {HEAD_Y, 0.38f}, {ROLL, -5.f}, {LEAN, 1.05f},
                    {TILT, 19.f}});
        defineExpr(XP_DROWSY, "Drowsy", 1.f,  // heavier than sleepy
                   {{LID_T, 0.72f}, {FLAT_T, 0.85f}, {SCALE_Y, 0.6f}, {SCALE_X, 1.06f}, {LOOK_Y, -0.4f},
                    {ROLL, 10.f}, {HEAD_Y, -0.3f}, {TILT, 19.f}});
        defineExpr(XP_NOD, "Nodding off", 1.f,  // the head drops...
                   {{LID_T, 0.95f}, {FLAT_T, 0.85f}, {SCALE_Y, 0.6f}, {HEAD_Y, -0.55f}, {ROLL, 13.f},
                    {OFF_Y, -0.05f}, {TILT, 19.f}});
        // poses for the idle bits (the kBit* sequences)
        defineExpr(XP_PEER, "Peering", 1.f,  // squinting at something, leaning in
                   {{FLAT_T, 0.55f}, {FLAT_B, 0.2f}, {SCALE_Y, 0.7f}, {SCALE_X, 1.05f}, {PUPIL_SZ, 0.85f},
                    {LEAN, 1.07f}, {TILT, 14.f}, {HEAD_Y, -0.04f}});
        defineExpr(XP_NOTICE, "Noticing", 1.f,  // eyes open a little wider: huh?
                   {{SCALE_Y, 1.1f}, {SCALE_X, 1.03f}, {PUPIL_SZ, 1.12f}, {LEAN, 1.02f}});
        defineExpr(PET_EXPR_BORED, "Bored", 1.f,  // flat-topped, for the eye-roll
                   {{FLAT_T, 0.8f}, {LID_T, 0.14f}, {LID_T_ANG, -0.3f}, {SCALE_Y, 0.62f}, {SCALE_X, 1.07f}, {PUPIL_SZ, 0.85f},
                    {TILT, 19.f}, {ROLL, -4.f}, {HEAD_Y, -0.06f}},
                   {{SCALE_Y, 0.56f}}, {{SCALE_Y, 0.68f}});
        defineExpr(XP_SIGH, "Sigh", 1.f,  // the breath out: everything droops
                   {{FLAT_T, 0.55f}, {SCALE_Y, 0.78f}, {SCALE_X, 1.07f}, {LOOK_Y, -0.3f}, {PUPIL_SZ, 1.05f},
                    {HEAD_Y, -0.22f}, {LEAN, 0.96f}, {TILT, 19.f}, {ROLL, 4.f}});
        defineExpr(XP_DREAMY, "Daydreaming", 1.f,  // big soft pupils, far away, a soft smile from below (a heavy
                   // top lid here read as sad)
                   {{PUPIL_SZ, 1.22f}, {LID_B, 0.26f}, {FLAT_B, 0.3f}, {FLAT_T, 0.08f}, {SCALE_Y, 0.94f}, {TILT, 19.f}});
        defineExpr(XP_AH, "Ah...", 1.f,  // the build-up to a sneeze: lids flutter, head tips back
                   {{LID_T, 0.35f}, {FLAT_T, 0.4f}, {SCALE_Y, 1.08f}, {LOOK_Y, 0.3f}, {HEAD_Y, 0.32f},
                    {LEAN, 1.03f}, {SHIVER, 0.25f}, {TILT, 12.f}});
        defineExpr(XP_CHOO, "Choo!", 1.f,  // squeezed shut, head thrown forward
                   {{LID_T, 1.f}, {SCALE_X, 1.14f}, {SCALE_Y, 0.8f}, {HEAD_Y, -0.35f}, {LEAN, 1.07f},
                    {TILT, 19.f}});
        defineExpr(XP_CONTENT, "Content", 1.f,  // soft half-smile for the slow blink
                   {{FLAT_B, 0.3f}, {LID_B, 0.36f}, {SCALE_Y, 0.94f}, {LOOK_Y, -0.2f}, {TILT, 19.f}, {ROLL, 3.f},
                    {HEAD_Y, 0.03f}});
        defineExpr(XP_HIC, "Hic!", 1.f,  // a hiccup jolts the eyes tall
                   {{SCALE_Y, 1.14f}, {SCALE_X, 0.95f}, {PUPIL_SZ, 0.78f}, {HEAD_Y, 0.12f}});
        // reactions to touch and bumps
        defineExpr(XP_DELIGHT, "Delighted", 1.f,  // after a poke: bigger, taller eyes, big pupils, looking at you
                   {{LID_B, 0.26f}, {FLAT_B, 0.3f}, {SCALE_Y, 1.1f}, {SCALE_X, 1.f}, {PUPIL_SZ, 1.1f}, {LEAN, 1.02f}, {HEAD_Y, 0.05f}});
        defineExpr(XP_STARTLE, "Startled", 1.f,  // knocked or jostled: the pupils shrink to dots
                   {{PUPIL_SZ, 0.32f}, {SCALE_Y, 1.05f}, {SCALE_X, 1.02f}});
        defineExpr(XP_PURR, "Purring", 1.f,  // petted: a deep smile from below, a soft purr, leaning into your hand
                   {{LID_B, 0.42f}, {FLAT_B, 0.5f}, {SCALE_X, 0.96f}, {SCALE_Y, 0.84f}, {LOOK_Y, -0.2f}, {TILT, 19.f}, {SHIVER, 0.3f}, {ROLL, 6.f},
                    {HEAD_Y, 0.1f}, {LEAN, 1.04f}});
        gExpr[XP_POP].pub = gExpr[XP_HIC].pub = gExpr[XP_STARTLE].pub = PET_EXPR_SURPRISED;
        gExpr[XP_DELIGHT].pub = PET_EXPR_HAPPY;
        gExpr[XP_PURR].pub = PET_EXPR_JOY;
        defineExpr(XP_RELAXED, "Relaxed", 1.f,  // at ease: softer lids, gaze resting a little low
                   {{FLAT_T, 0.3f}, {SCALE_Y, 0.92f}, {SCALE_X, 1.02f}, {LOOK_Y, -0.1f}, {PUPIL_SZ, 1.06f},
                    {HEAD_Y, -0.05f}, {LEAN, 0.99f}, {TILT, 6.f}});
        gExpr[XP_RELAXED].pub = PET_EXPR_NEUTRAL;
        defineExpr(XP_BLISS, "Blissful", 0.8f,  // petted, then let go: soft smiling eyes, a gentle look at you
                   {{LID_B, 0.4f}, {FLAT_B, 0.55f}, {SCALE_Y, 0.8f}, {SCALE_X, 0.97f}, {PUPIL_SZ, 0.95f}, {LOOK_Y, -0.45f},
                    {TILT, 19.f}, {ROLL, 8.f}, {HEAD_Y, 0.07f}, {LEAN, 1.02f}});  // (Happy, with a tilt of the head)
        gExpr[XP_BLISS].pub = PET_EXPR_HAPPY;
        defineExpr(XP_LISTEN, "Listening", 1.6f,  // all ears: perked up, eyes a little wider, pupils lifted
                   {{SCALE_Y, 1.08f}, {SCALE_X, 1.02f}, {PUPIL_SZ, 1.12f}, {LOOK_Y, 0.16f}, {ROLL, 7.f},
                    {LEAN, 1.03f}, {HEAD_Y, 0.06f}});
        gExpr[XP_LISTEN].pub = PET_EXPR_CURIOUS;
        blinkStyle((int)XP_LISTEN, 0.5f);
        gExpr[XP_PEER].pub = PET_EXPR_SUSPICIOUS;
        gExpr[XP_NOTICE].pub = PET_EXPR_CURIOUS;
        gExpr[XP_CONTENT].pub = PET_EXPR_HAPPY;
        gExpr[XP_DREAMY].pub = gExpr[XP_AH].pub = gExpr[XP_CHOO].pub = PET_EXPR_NEUTRAL;
        // The winking (right) eye squeezes into a thin arc, squashed wide and pushed up by the
        // cheek, with the head tipping toward it. The open eye is a soft dome, a touch raised.
        defineExpr(PET_EXPR_WINK, "Wink", 1.6f,
                   {{FLAT_B, 0.45f}, {SCALE_Y, 0.9f}, {LOOK_Y, -0.25f}, {TILT, 19.f}, {ROLL, -3.f}, {LEAN, 1.05f}},
                   {{LID_B, 1.f}, {LID_B_CRV, 0.9f}, {FLAT_B, 0.f}, {SCALE_Y, 0.72f}, {SCALE_X, 0.98f}, {OFF_Y, 0.025f},
                    {TILT, 8.f}},
                   {{PUPIL_SZ, 1.1f}, {OFF_Y, 0.012f}});
        defineExpr(XP_FLINCH, "Flinch", 1.f,  // poked right in the eye: that one squeezed shut, the other wide
                   {{TILT, 12.f}, {LEAN, 0.97f}},
                   {{LID_T, 1.f}, {SCALE_X, 1.1f}, {SCALE_Y, 0.85f}, {OFF_Y, 0.015f}},
                   {{SCALE_Y, 1.16f}, {SCALE_X, 1.04f}, {PUPIL_SZ, 0.55f}});
        gExpr[XP_FLINCH].pub = PET_EXPR_SURPRISED;
        blinkStyle((int)XP_FLINCH, 0.f);
        // A really big smile: the bottoms go flat and nearly level (TILT 17 undoes most of the look's
        // own tilt), the tops stretch up into big domes and the cheeks lift them.
        defineExpr(XP_BEAM, "Beaming", 1.3f,
                   {{FLAT_B, 1.f}, {SCALE_Y, 1.2f}, {SCALE_X, 1.07f}, {OFF_Y, 0.035f}, {PUPIL_SZ, 1.15f},
                    {LOOK_Y, -0.3f}, {TILT, 17.f}, {LEAN, 1.04f}, {HEAD_Y, 0.08f}});
        gExpr[XP_BEAM].pub = PET_EXPR_HAPPY;
        blinkStyle((int)XP_BEAM, 0.6f);
        // peeking up at you from under (or down from above): wide open, big soft pupils
        defineExpr(XP_PUPPY, "Puppy eyes", 1.f,
                   {{PUPIL_SZ, 1.22f}, {SCALE_Y, 1.1f}, {SCALE_X, 1.02f}, {TILT, 12.f}, {LEAN, 1.02f}});
        gExpr[XP_PUPPY].pub = PET_EXPR_CURIOUS;
        blinkStyle((int)XP_PUPPY, 0.6f, 1.3f);
        defineExpr(XP_WHEE, "Whee", 2.5f,  // tossed up: wide and thrilled, looking up as it flies
                   {{SCALE_Y, 1.16f}, {SCALE_X, 1.03f}, {PUPIL_SZ, 1.08f}, {FLAT_B, 0.4f}, {LOOK_Y, 0.35f},
                    {LEAN, 1.03f}, {HEAD_Y, 0.15f}});
        gExpr[XP_WHEE].pub = PET_EXPR_HAPPY;
        blinkStyle((int)XP_WHEE, 0.f);
        defineExpr(PET_EXPR_LOVE, "Love", 2.f,  // heart eyes: soft, smiling, big (heart) pupils
                   {{FLAT_B, 0.45f}, {LID_B, 0.28f}, {SCALE_Y, 1.06f}, {SCALE_X, 1.03f}, {PUPIL_SZ, 1.3f}, {LOOK_Y, 0.05f},
                    {TILT, 10.f}, {LEAN, 1.03f}});
        blinkStyle((int)PET_EXPR_LOVE, 0.f);
        // dancing: vibing (happy, a little squinty), and now and then eyes shut, really feeling it
        defineExpr(XP_GROOVE, "Grooving", 2.f,
                   {{FLAT_B, 0.5f}, {LID_B, 0.36f}, {SCALE_Y, 0.9f}, {SCALE_X, 1.03f}, {PUPIL_SZ, 1.05f},
                    {LOOK_Y, -0.35f}, {TILT, 19.f}, {ROLL, 4.f}, {LEAN, 1.03f}, {HEAD_Y, 0.06f}});  // (his happy face, bopping)
        gExpr[XP_GROOVE].pub = PET_EXPR_HAPPY;
        blinkStyle((int)XP_GROOVE, 0.5f);
        defineExpr(XP_GROOVE_SHUT, "Feeling it", 2.f,
                   {{LID_B, 0.9f}, {SCALE_Y, 0.85f}, {TILT, 19.f}, {LEAN, 1.03f}, {HEAD_Y, 0.08f}});
        gExpr[XP_GROOVE_SHUT].pub = PET_EXPR_HAPPY;
        blinkStyle((int)XP_GROOVE_SHUT, 0.f);
        defineExpr(XP_SLY, "Sly", 1.f,  // a knowing half-smile: the look before a wink
                   {{FLAT_B, 0.35f}, {LID_B, 0.38f}, {SCALE_Y, 0.98f}, {SCALE_X, 1.02f}, {PUPIL_SZ, 0.85f}, {LOOK_Y, -0.1f},
                    {TILT, 19.f}, {POINT, 0.45f}, {ROLL, -3.f}},
                   {{FLAT_T, 0.4f}, {SCALE_Y, 0.84f}}, {});
        gExpr[XP_SLY].pub = PET_EXPR_HAPPY;
        // A staring contest: wide and set at first (a determined brow, small fixed pupils), then straining
        // to keep them open (lids starting to droop, worried, trembling, pupils shrinking to pinpricks).
        defineExpr(XP_STARE, "Staring", 1.6f,
                   {{FLAT_T, 0.14f}, {SCALE_Y, 1.14f}, {SCALE_X, 0.97f}, {PUPIL_SZ, 0.72f}, {TILT, 8.f}, {LEAN, 1.04f}});
        gExpr[XP_STARE].pub = PET_EXPR_CURIOUS;
        blinkStyle((int)XP_STARE, 0.f);
        defineExpr(XP_STRAIN, "Straining", 1.2f,
                   {{LID_T, 0.18f}, {LID_T_ANG, -0.15f}, {LID_T_CRV, 0.2f}, {SCALE_Y, 1.2f}, {SCALE_X, 0.94f}, {PUPIL_SZ, 0.5f},
                    {SHIVER, 0.45f}, {TILT, 8.f}, {LEAN, 1.05f}});
        gExpr[XP_STRAIN].pub = PET_EXPR_ANXIOUS;
        blinkStyle((int)XP_STRAIN, 0.f);
        // proud of itself: chin up, a pleased half-lidded smile, leaning back a touch
        defineExpr(PET_EXPR_PROUD, "Proud", 1.f,  // (the cheeks push the eyes into pleased half-arcs)
                   {{LID_B, 0.5f}, {FLAT_T, 0.35f}, {SCALE_Y, 0.84f}, {SCALE_X, 1.05f}, {PUPIL_SZ, 0.85f}, {LOOK_Y, -0.1f},
                    {TILT, 19.f}, {POINT, 0.25f}, {ROLL, -6.f}, {HEAD_Y, 0.26f}, {LEAN, 0.97f}},
                   {{LID_B, 0.58f}}, {{LID_B, 0.44f}, {SCALE_Y, 0.9f}});
        blinkStyle(PET_EXPR_PROUD, 0.6f, 1.3f);
        // a pout: small and low, the inner corners up a little, big wet pupils looking down and away
        defineExpr(PET_EXPR_POUTY, "Pouty", 0.8f,
                   {{LID_T, 0.2f}, {LID_T_ANG, -0.65f}, {LID_B, 0.16f}, {FLAT_B, 0.2f}, {SCALE_X, 0.9f}, {SCALE_Y, 0.8f},
                    {PUPIL_SZ, 1.2f}, {LOOK_Y, -0.35f}, {LOOK_X, 0.2f}, {OFF_Y, -0.05f}, {TILT, 14.f}, {ROLL, -7.f},
                    {HEAD_Y, -0.22f}, {HEAD_X, 0.06f}, {LEAN, 0.95f}},
                   {{SCALE_Y, 0.84f}}, {{SCALE_Y, 0.74f}, {LID_T, 0.26f}});
        blinkStyle(PET_EXPR_POUTY, 0.7f, 1.4f);
        // excited: big bright eyes set a little close, with star pupils. It can't keep still either;
        // holdStep adds the fidgeting.
        defineExpr(PET_EXPR_EXCITED, "Excited", 1.8f,
                   {{SCALE_Y, 1.18f}, {SCALE_X, 1.04f}, {PUPIL_SZ, 1.3f}, {FLAT_B, 0.3f}, {LID_B, 0.22f}, {LOOK_Y, 0.08f},
                    {TILT, 10.f}, {LEAN, 1.05f}, {HEAD_Y, 0.1f}, {SPREAD, -0.015f}},
                   {{SCALE_Y, 1.25f}}, {{SCALE_Y, 1.11f}});
        blinkStyle(PET_EXPR_EXCITED, 0.4f);
        // laughing: squeezed shut into chevrons pointing at each other (> <), head tipped back, shaking
        defineExpr(PET_EXPR_LAUGHING, "Laughing", 1.8f,
                   {{CHEV, 1.f}, {SCALE_X, 1.05f}, {SCALE_Y, 0.9f}, {PUPIL_SZ, 0.6f}, {TILT, 6.f}, {HEAD_Y, 0.14f},
                    {LEAN, 1.04f}, {SHIVER, 0.3f}});
        blinkStyle(PET_EXPR_LAUGHING, 0.f);
        // pleased with itself, one eye a little more lidded than the other (the look after a trick)
        defineExpr(XP_SMUG, "Smug", 1.f, {{FLAT_B, 0.4f}, {LID_B, 0.36f}, {POINT, 0.3f}, {PUPIL_SZ, 0.95f}, {LOOK_Y, -0.12f},
                                          {TILT, 19.f}, {ROLL, -6.f}, {HEAD_Y, 0.14f}},
                   {{FLAT_T, 0.72f}, {SCALE_Y, 0.66f}, {SCALE_X, 1.07f}},
                   {{FLAT_T, 0.5f}, {SCALE_Y, 0.78f}, {SCALE_X, 1.04f}});
        gExpr[XP_SMUG].pub = PET_EXPR_PROUD;
        // giggling: squeezed into happy arcs, wide, shaking with it
        defineExpr(XP_GIDDY, "Giggling", 1.6f,
                   {{LID_B, 0.85f}, {SCALE_X, 1.08f}, {SCALE_Y, 0.78f}, {TILT, 19.f}, {SHIVER, 0.4f}, {HEAD_Y, 0.06f}, {LEAN, 1.03f}});
        gExpr[XP_GIDDY].pub = PET_EXPR_JOY;
        blinkStyle((int)XP_GIDDY, 0.f);
        // a gasp: as tall as it goes, pinprick pupils, pulling back
        defineExpr(XP_GASP, "Gasp", 2.4f,
                   {{SCALE_Y, 1.42f}, {SCALE_X, 1.05f}, {PUPIL_SZ, 0.34f}, {LOOK_Y, 0.08f}, {TILT, 8.f}, {HEAD_Y, 0.12f}, {LEAN, 0.95f}});
        gExpr[XP_GASP].pub = PET_EXPR_SURPRISED;
        blinkStyle((int)XP_GASP, 0.f);
        // droopy: the outer corners sag, heavy lids, everything sinking
        defineExpr(XP_DROOP, "Droopy", 0.6f,
                   {{LID_T, 0.3f}, {LID_T_ANG, -0.45f}, {FLAT_T, 0.5f}, {SCALE_Y, 0.72f}, {SCALE_X, 1.06f}, {PUPIL_SZ, 1.12f},
                    {LOOK_Y, -0.3f}, {TILT, 19.f}, {ROLL, 7.f}, {HEAD_Y, -0.24f}, {LEAN, 0.97f}});
        gExpr[XP_DROOP].pub = PET_EXPR_SLEEPY;
        blinkStyle((int)XP_DROOP, 1.f, 1.6f);
        // sulking: lidded and a little cross, looking away and down
        defineExpr(XP_SULK, "Sulking", 0.9f,
                   {{FLAT_T, 0.7f}, {LID_T_ANG, 0.3f}, {SCALE_Y, 0.66f}, {SCALE_X, 1.04f}, {PUPIL_SZ, 0.92f}, {LOOK_Y, -0.25f},
                    {LOOK_X, 0.4f}, {TILT, 16.f}, {ROLL, -5.f}, {HEAD_Y, -0.14f}, {HEAD_X, 0.08f}});
        gExpr[XP_SULK].pub = PET_EXPR_POUTY;
        blinkStyle((int)XP_SULK, 0.6f, 1.3f);
        // up to something: a side-eye, one eye narrowed, the other wide, a sly little smile
        defineExpr(XP_MISCHIEF, "Mischief", 1.3f, {{FLAT_B, 0.3f}, {PUPIL_SZ, 1.08f}, {LOOK_X, 0.32f}, {TILT, 19.f}, {ROLL, 6.f}, {LEAN, 1.02f}},
                   {{FLAT_T, 0.5f}, {SCALE_Y, 0.78f}, {SCALE_X, 1.05f}},
                   {{SCALE_Y, 1.08f}, {SCALE_X, 1.02f}});
        gExpr[XP_MISCHIEF].pub = PET_EXPR_HAPPY;
        // making a wish: squeezed shut, hopeful brows, chin up, a little tremble
        defineExpr(XP_WISH, "Wishing", 1.4f,
                   {{LID_T, 1.f}, {LID_T_ANG, -0.3f}, {SCALE_X, 1.1f}, {SCALE_Y, 0.86f}, {TILT, 19.f}, {HEAD_Y, 0.22f}, {LEAN, 1.04f},
                    {SHIVER, 0.2f}});
        gExpr[XP_WISH].pub = PET_EXPR_HAPPY;
        // Pleased with himself: his signature, only ever when he's proud. Lower lids cut up crisply, the right
        // one higher, pointed outer corners, chin up, looking right at you; then one slow squint.
        defineExpr(XP_PLEASED, "Pleased", 1.4f,
                   {{LID_B, 0.3f}, {FLAT_T, 0.15f}, {SCALE_Y, 0.96f}, {SCALE_X, 1.03f}, {PUPIL_SZ, 0.9f}, {POINT, 0.35f},
                    {TILT, 19.f}, {HEAD_Y, 0.12f}, {LEAN, 1.02f}},
                   {{LID_B, 0.36f}}, {{LID_B, 0.24f}, {SCALE_Y, 1.f}});
        gExpr[XP_PLEASED].pub = PET_EXPR_PROUD;
        defineExpr(XP_PLEASED_SQ, "Pleased (squint)", 1.f,
                   {{LID_B, 0.42f}, {FLAT_T, 0.4f}, {SCALE_Y, 0.8f}, {SCALE_X, 1.05f}, {PUPIL_SZ, 0.9f}, {POINT, 0.4f},
                    {TILT, 19.f}, {HEAD_Y, 0.14f}, {LEAN, 1.02f}},
                   {{LID_B, 0.48f}}, {{LID_B, 0.36f}, {SCALE_Y, 0.86f}});
        gExpr[XP_PLEASED_SQ].pub = PET_EXPR_PROUD;
        blinkStyle((int)XP_WISH, 0.f);
        // The resting face for each mood of the moment (used by kMoodLook). Each should read at a glance but
        // stay a bit short of the full expression: it sits like this for a minute or more, it isn't a reaction.
        defineExpr(XP_M_CHEERFUL, "Cheerful", 1.f,  // smiling domes, pupils low, chin up a little
                   {{FLAT_B, 0.5f}, {LID_B, 0.32f}, {SCALE_Y, 0.9f}, {PUPIL_SZ, 1.08f}, {LOOK_Y, -0.3f}, {TILT, 19.f}, {ROLL, 4.f},
                    {HEAD_Y, 0.1f}, {LEAN, 1.02f}},
                   {{LID_B, 0.36f}}, {{LID_B, 0.28f}});  // (jolly: the crisp lower lid up)
        defineExpr(XP_M_PLAYFUL, "Playful", 1.f,  // up to something: one eye narrowed, the other wide, a side-eye
                   {{FLAT_B, 0.45f}, {PUPIL_SZ, 1.1f}, {LOOK_X, 0.3f}, {TILT, 19.f}, {ROLL, 8.f}, {LEAN, 1.03f}, {HEAD_Y, 0.05f}},
                   {{FLAT_T, 0.55f}, {SCALE_Y, 0.74f}, {SCALE_X, 1.06f}},
                   {{SCALE_Y, 1.1f}, {SCALE_X, 1.03f}});
        defineExpr(XP_M_CURIOUS, "Curious", 1.f,  // big pupils, one eye bigger, a tilt
                   {{PUPIL_SZ, 1.2f}, {ROLL, 10.f}, {LEAN, 1.04f}, {HEAD_Y, 0.06f}},
                   {{SCALE_X, 1.08f}, {SCALE_Y, 1.2f}},
                   {{FLAT_T, 0.4f}, {SCALE_Y, 0.86f}, {TILT, 19.f}});
        defineExpr(XP_M_CONTENT, "Content", 1.f,  // soft lids and a soft smile, settled
                   {{FLAT_T, 0.4f}, {FLAT_B, 0.55f}, {SCALE_Y, 0.76f}, {SCALE_X, 1.04f}, {PUPIL_SZ, 1.06f}, {LOOK_Y, -0.2f},
                    {TILT, 19.f}, {ROLL, 5.f}, {HEAD_Y, 0.02f}, {LEAN, 0.99f}});
        defineExpr(XP_M_DREAMY, "Dreamy", 1.f,  // far away: big soft pupils gazing up, soft lids
                   {{LID_B, 0.24f}, {FLAT_B, 0.3f}, {FLAT_T, 0.1f}, {SCALE_Y, 0.92f}, {SCALE_X, 1.02f}, {PUPIL_SZ, 1.3f},
                    {LOOK_Y, 0.28f}, {LOOK_X, 0.15f}, {TILT, 19.f}, {ROLL, 4.f}, {HEAD_Y, 0.12f}});
        defineExpr(XP_M_BORED, "Bored", 1.f,  // flat-topped, heavy, head down a little
                   {{FLAT_T, 0.95f}, {SCALE_Y, 0.55f}, {SCALE_X, 1.08f}, {PUPIL_SZ, 1.05f}, {LOOK_Y, -0.2f}, {TILT, 19.f},
                    {ROLL, -6.f}, {HEAD_Y, -0.15f}, {LEAN, 0.97f}});
        defineExpr(XP_M_SLEEPY, "Sleepy", 1.f,  // heavy, drooping lids, everything sinking
                   {{LID_T, 0.35f}, {LID_T_ANG, -0.3f}, {FLAT_T, 0.85f}, {SCALE_Y, 0.6f}, {SCALE_X, 1.07f}, {PUPIL_SZ, 1.15f},
                    {LOOK_Y, -0.25f}, {TILT, 19.f}, {ROLL, 8.f}, {HEAD_Y, -0.22f}, {LEAN, 0.97f}});
        defineExpr(XP_M_GRUMPY, "Grumpy", 1.f,  // a cross brow, lidded, looking off and down
                   {{LID_T, 0.28f}, {LID_T_ANG, 0.65f}, {FLAT_T, 0.5f}, {FLAT_B, 0.15f}, {SCALE_Y, 0.74f}, {SCALE_X, 1.02f},
                    {PUPIL_SZ, 0.85f}, {LOOK_Y, -0.2f}, {LOOK_X, 0.25f}, {TILT, 14.f}, {ROLL, -6.f}, {HEAD_Y, -0.12f},
                    {HEAD_X, 0.06f}});
        defineExpr(XP_M_LONELY, "Lonely", 0.8f,  // a pout: worried brows, small, big pupils looking down and away
                   {{LID_T, 0.2f}, {LID_T_ANG, -0.55f}, {LID_T_CRV, 0.2f}, {FLAT_B, 0.2f}, {SCALE_X, 0.92f}, {SCALE_Y, 0.82f},
                    {PUPIL_SZ, 1.22f}, {LOOK_Y, -0.3f}, {LOOK_X, 0.25f}, {OFF_Y, -0.04f}, {TILT, 16.f}, {ROLL, -6.f},
                    {HEAD_Y, -0.2f}, {LEAN, 0.96f}});
        for (int m : {XP_M_CHEERFUL, XP_M_PLAYFUL, XP_M_CONTENT}) gExpr[m].pub = PET_EXPR_HAPPY;
        gExpr[XP_M_CURIOUS].pub = PET_EXPR_CURIOUS;
        gExpr[XP_M_DREAMY].pub = PET_EXPR_NEUTRAL;
        gExpr[XP_M_BORED].pub = PET_EXPR_BORED;
        gExpr[XP_M_SLEEPY].pub = PET_EXPR_SLEEPY;
        gExpr[XP_M_GRUMPY].pub = PET_EXPR_ANNOYED;
        gExpr[XP_M_LONELY].pub = PET_EXPR_POUTY;
        // plugged in: charged up, wide eyes with lightning-bolt pupils, crackling
        defineExpr(XP_CHARGED, "Charged", 2.f,
                   {{SCALE_Y, 1.2f}, {SCALE_X, 1.05f}, {PUPIL_SZ, 1.25f}, {LOOK_Y, 0.05f}, {LEAN, 1.05f}, {HEAD_Y, 0.08f},
                    {SHIVER, 0.15f}});
        gExpr[XP_CHARGED].pub = PET_EXPR_EXCITED;
        gExpr[XP_CHARGED].pupilShape = 10;  // lightning bolts
        blinkStyle((int)XP_CHARGED, 0.f);

        // Blinking per face: none where the eyes are already shut, mid-gesture or wide with shock,
        // fewer when glaring, slow and heavy when tired or fed up.
        for (int id : std::initializer_list<int>{PET_EXPR_JOY, PET_EXPR_WINK, PET_EXPR_SURPRISED, PET_EXPR_SCARED, PET_EXPR_DIZZY,
                       PET_EXPR_ASLEEP, PET_EXPR_ANXIOUS, (int)XP_STRETCH, (int)XP_YAWN, (int)XP_INHALE,
                       (int)XP_NOD, (int)XP_AH, (int)XP_CHOO, (int)XP_PURR, (int)XP_STARTLE})
            blinkStyle(id, 0.f);
        blinkStyle(PET_EXPR_ANGRY, 0.45f);
        blinkStyle(PET_EXPR_SUSPICIOUS, 0.4f, 1.2f);
        blinkStyle(PET_EXPR_SAD, 0.7f, 1.4f);
        blinkStyle(PET_EXPR_SLEEPY, 1.2f, 1.7f);
        blinkStyle((int)XP_DROWSY, 1.f, 1.9f);
        blinkStyle((int)XP_GROGGY, 1.f, 1.6f);
        blinkStyle(PET_EXPR_ANNOYED, 0.6f, 1.35f);
    }
} gExprTable;

// A mood isn't one face. Each expression has a handful of variants (the base above, then the ones
// below), and every time it's shown it picks one it didn't pick last time; a mood that's held a while
// changes face now and then. A variant changes a few channels of the base, as {channel, eye, value}
// where eye 0 = both, +1 = its right eye, -1 = its left. The table stays in flash (a few KB).
// To add a variant, start it with VAR(expr) and list what it changes; each expression has room for
// kVarMax faces, the base included.
struct VarKV {
    uint8_t ch;
    int8_t eye;
    float v;
};
constexpr uint8_t kVarStart = 255;  // {kVarStart, expr, 0}: a new variant of expr begins
constexpr uint8_t kVarPupil = 254;  // {kVarPupil, 0, shape}: this face has its own pupils (see genPupil)
#define VAR(e) {kVarStart, (int8_t)(e), 0.f}
constexpr VarKV kVariantData[] = {
    // neutral: barely different from each other, just enough that the resting face never looks stamped out
    VAR(PET_EXPR_NEUTRAL), {SCALE_Y, 0, 1.04f}, {PUPIL_SZ, 0, 1.08f},                     // bright
    VAR(PET_EXPR_NEUTRAL), {FLAT_T, 0, 0.14f}, {SCALE_Y, 0, 0.96f}, {PUPIL_SZ, 0, 1.04f},  // soft
    VAR(PET_EXPR_NEUTRAL), {PUPIL_SZ, 0, 0.9f}, {SCALE_X, 0, 1.02f},                      // small pupils
    VAR(PET_EXPR_NEUTRAL), {SPREAD, 0, -0.02f}, {SCALE_X, 0, 0.97f}, {SCALE_Y, 0, 1.03f},  // close-set
    // Each face below is its own shape, not the same eyes resized: cheeks pushing the bottoms up into
    // crescents, eyes squeezed into chevrons (> <), pressed toward each other into Ds, set close or far
    // apart, one eye doing something the other isn't, pupils that become stars.
    // happy
    VAR(PET_EXPR_HAPPY), {FLAT_B, 0, 1.f}, {LID_B, 0, 0.f}, {SCALE_Y, 0, 1.12f}, {SCALE_X, 0, 1.06f}, {OFF_Y, 0, 0.03f},
    {PUPIL_SZ, 0, 1.2f}, {LOOK_Y, 0, -0.3f}, {TILT, 0, 15.f}, {LEAN, 0, 1.05f}, {HEAD_Y, 0, 0.1f}, {ROLL, 0, 0.f},  // beaming
    VAR(PET_EXPR_HAPPY), {FLAT_IN, 0, 0.65f}, {FLAT_B, 0, 0.7f}, {LID_B, 0, 0.f}, {SCALE_Y, 0, 0.84f}, {SPREAD, 0, -0.04f},
    {ROLL, 0, 7.f}, {LOOK_Y, 0, -0.3f},  // squished together, cheek to cheek
    VAR(PET_EXPR_HAPPY), {ROLL, 0, 10.f}, {HEAD_Y, 0, 0.08f}, {SCALE_Y, 1, 0.88f}, {LID_B, 1, 0.2f}, {SCALE_Y, -1, 0.62f},
    {LID_B, -1, 0.55f},  // a lopsided grin
    VAR(PET_EXPR_HAPPY), {FLAT_B, 0, 0.55f}, {LID_B, 0, 0.15f}, {SCALE_Y, 0, 0.95f},
    {PUPIL_SZ, 0, 1.45f}, {LOOK_Y, 0, 0.18f},  // dewy: big round pupils gazing up
    VAR(PET_EXPR_HAPPY), {LID_B, 0, 0.65f}, {FLAT_T, 0, 0.35f}, {SCALE_Y, 0, 0.86f}, {SCALE_X, 0, 1.06f}, {ROLL, 0, -5.f},  // a squinty grin
    VAR(PET_EXPR_HAPPY), {FLAT_B, 0, 0.9f}, {LID_B, 0, 0.1f}, {SCALE_Y, 0, 0.62f}, {SCALE_X, 0, 0.88f}, {LOOK_X, 0, 0.75f},
    {LOOK_Y, 0, -0.5f}, {ROLL, 0, 0.f}, {HEAD_X, 0, -0.22f}, {HEAD_Y, 0, -0.08f}, {LEAN, 0, 0.95f},
    {PUPIL_SZ, 0, 0.9f},  // bashful: a small smile, looking down and away
    // joy
    VAR(PET_EXPR_JOY), {LID_B, 0, 0.f}, {CHEV, 0, 1.f}, {SCALE_Y, 0, 0.92f}, {SCALE_X, 0, 1.02f}, {HEAD_Y, 0, 0.14f},
    {LEAN, 0, 1.05f}, {PUPIL_SZ, 0, 0.6f},  // > <: squeezed shut, laughing
    VAR(PET_EXPR_JOY), {SPREAD, 0, -0.04f}, {SCALE_X, 0, 0.84f}, {SCALE_Y, 0, 1.f}, {OFF_Y, 0, 0.04f}, {ROLL, 0, 8.f},  // close together
    VAR(PET_EXPR_JOY), {SCALE_X, 0, 1.16f}, {SCALE_Y, 0, 0.66f}, {LID_B_CRV, 0, 0.9f}, {TILT, 0, 8.f},  // wide, flat arcs
    VAR(PET_EXPR_JOY), {LID_B, 1, 0.f}, {CHEV, 1, 1.f}, {PUPIL_SZ, 1, 0.6f}, {ROLL, 0, -8.f},  // an arc and a squeeze
    VAR(PET_EXPR_JOY), {SCALE_X, 0, 0.78f}, {SCALE_Y, 0, 1.f}, {LID_B_CRV, 0, 0.6f}, {TILT, 0, 19.f},
    {OFF_Y, 0, 0.05f}, {HEAD_Y, 0, 0.18f}, {LEAN, 0, 1.05f},  // ^ ^: narrow, pointy arcs
    VAR(PET_EXPR_JOY), {SPREAD, 0, 0.035f}, {HEAD_Y, 0, 0.24f}, {LEAN, 0, 1.06f}, {ROLL, 0, -6.f},  // far apart, head thrown back
    // sad
    VAR(PET_EXPR_SAD), {LID_T, 0, 0.12f}, {LID_T_ANG, 0, -0.75f}, {SCALE_X, 0, 1.f}, {SCALE_Y, 0, 0.98f}, {FLAT_B, 0, 0.15f},
    {PUPIL_SZ, 0, 1.45f}, {LOOK_Y, 0, 0.15f}, {HEAD_Y, 0, -0.12f},  // welling up: big wet pupils
    VAR(PET_EXPR_SAD), {LID_T, 0, 0.85f}, {LID_T_ANG, 0, -0.8f}, {SCALE_X, 0, 1.12f}, {SCALE_Y, 0, 0.8f}, {SHIVER, 0, 0.3f},
    {HEAD_Y, 0, -0.15f},  // crying, eyes screwed shut
    VAR(PET_EXPR_SAD), {ROLL, 0, -10.f}, {LID_T, 1, 0.82f}, {LID_T_ANG, 1, -0.8f}, {LID_T, -1, 0.2f}, {PUPIL_SZ, -1, 0.5f},
    {SCALE_Y, -1, 0.95f},  // one eye screwed shut
    VAR(PET_EXPR_SAD), {SPREAD, 0, 0.035f}, {LID_T, 0, 0.45f}, {LID_T_ANG, 0, -0.9f}, {SCALE_Y, 0, 0.7f}, {SCALE_X, 0, 1.12f},
    {PUPIL_SZ, 0, 0.45f}, {LOOK_X, 0, 0.25f}, {LOOK_Y, 0, -0.4f}, {ROLL, 0, -8.f},  // drooping apart, looking away
    VAR(PET_EXPR_SAD), {SCALE_X, 0, 0.8f}, {SCALE_Y, 0, 0.74f}, {LID_T, 0, 0.22f}, {LID_T_ANG, 0, -0.95f}, {LID_T_CRV, 0, 0.4f},
    {PUPIL_SZ, 0, 0.6f}, {OFF_Y, 0, -0.07f}, {SPREAD, 0, -0.02f}, {HEAD_Y, 0, -0.32f}, {SHIVER, 0, 0.2f},  // small, about to cry
    VAR(PET_EXPR_SAD), {LID_T, 0, 0.18f}, {LID_T_ANG, 0, -0.7f}, {SCALE_Y, 0, 1.f}, {SCALE_X, 0, 1.02f},
    {PUPIL_SZ, 0, 1.2f}, {LOOK_Y, 0, 0.3f}, {HEAD_Y, 0, -0.12f}, {FLAT_B, 0, 0.2f},  // big pleading eyes, looking up
    // angry
    VAR(PET_EXPR_ANGRY), {PUPIL_SZ, 0, 0.35f}, {LID_T, 0, 0.56f}, {LID_T_ANG, 0, 1.45f}, {SHIVER, 0, 0.6f}, {SCALE_X, 0, 1.f},
    {LEAN, 0, 1.04f},  // furious: pinprick pupils, shaking
    VAR(PET_EXPR_ANGRY), {LID_T, 0, 0.62f}, {LID_T_ANG, 0, 1.f}, {SCALE_X, 0, 1.15f}, {SCALE_Y, 0, 0.8f}, {PUPIL_SZ, 0, 0.6f},
    {LEAN, 0, 1.06f}, {HEAD_Y, 0, -0.18f},  // a narrow glare, leaning in
    VAR(PET_EXPR_ANGRY), {FLAT_IN, 0, 0.55f}, {SPREAD, 0, -0.03f}, {LID_T, 0, 0.46f}, {LID_T_ANG, 0, 1.3f}, {FLAT_B, 0, 0.4f},
    {PUPIL_SZ, 0, 0.8f},  // brows knotted together
    VAR(PET_EXPR_ANGRY), {ROLL, 0, -6.f}, {LID_T, 1, 0.6f}, {LID_T_ANG, 1, 1.4f}, {LID_T, -1, 0.12f},
    {LID_T_ANG, -1, 0.3f}, {SCALE_Y, -1, 1.06f},  // one brow down, one up: you what?
    VAR(PET_EXPR_ANGRY), {SCALE_X, 0, 0.88f}, {SCALE_Y, 0, 0.82f}, {FLAT_B, 0, 0.5f}, {LOOK_Y, 0, 0.15f},
    {HEAD_Y, 0, -0.25f}, {LID_T, 0, 0.35f},  // a pout, glowering up
    VAR(PET_EXPR_ANGRY), {kVarPupil, 0, 1.f}, {LID_T, 0, 0.48f}, {LID_T_ANG, 0, 1.35f}, {SCALE_Y, 0, 0.84f},
    {PUPIL_SZ, 0, 1.15f}, {LOOK_Y, 0, -0.12f}, {LEAN, 0, 1.04f},  // a cat's glare: slit pupils
    // surprised
    VAR(PET_EXPR_SURPRISED), {SCALE_X, 0, 1.3f}, {SCALE_Y, 0, 1.3f}, {PUPIL_SZ, 0, 0.28f}, {SPREAD, 0, 0.03f}, {TILT, 0, 0.f},
    {LEAN, 0, 0.95f},  // jaw-drop: big round eyes, pinprick pupils
    VAR(PET_EXPR_SURPRISED), {ROLL, 0, 10.f}, {SCALE_Y, 1, 1.5f}, {SCALE_X, 1, 1.16f}, {PUPIL_SZ, 1, 0.4f},
    {FLAT_T, -1, 0.55f}, {SCALE_Y, -1, 0.72f}, {SCALE_X, -1, 1.f}, {PUPIL_SZ, -1, 0.7f},  // one eye popped, the other squinting
    VAR(PET_EXPR_SURPRISED), {SCALE_X, 0, 0.62f}, {SCALE_Y, 0, 1.48f}, {PUPIL_SZ, 0, 0.4f}, {SPREAD, 0, -0.02f}, {TILT, 0, 0.f},  // tall slivers
    VAR(PET_EXPR_SURPRISED), {SCALE_X, 0, 1.4f}, {SCALE_Y, 0, 0.9f}, {PUPIL_SZ, 0, 0.26f}, {TILT, 0, 0.f}, {SPREAD, 0, 0.02f},  // goggling: wide, flat
    VAR(PET_EXPR_SURPRISED), {LID_T, 0, 0.15f}, {LID_T_ANG, 0, -0.7f}, {SCALE_Y, 0, 1.32f}, {PUPIL_SZ, 0, 0.38f}, {LEAN, 0, 0.92f},  // oh no!
    VAR(PET_EXPR_SURPRISED), {OFF_Y, 0, 0.07f}, {HEAD_Y, 0, 0.26f}, {SCALE_Y, 0, 1.36f}, {PUPIL_SZ, 0, 0.3f}, {LOOK_Y, 0, 0.45f},  // jumping up
    VAR(PET_EXPR_SURPRISED), {kVarPupil, 0, 5.f}, {SCALE_X, 0, 0.92f}, {SCALE_Y, 0, 1.45f}, {PUPIL_SZ, 0, 0.75f},
    {LEAN, 0, 0.9f}, {TILT, 0, 19.f},  // stunned: tall, narrow, hollow ring pupils
    // scared
    VAR(PET_EXPR_SCARED), {SCALE_X, 0, 0.74f}, {SCALE_Y, 0, 0.95f}, {PUPIL_SZ, 0, 0.3f}, {SPREAD, 0, -0.03f},
    {LEAN, 0, 0.9f},  // tiny and tight
    VAR(PET_EXPR_SCARED), {LID_T, 0, 0.2f}, {LID_T_ANG, 0, -0.7f}, {SCALE_Y, 0, 1.3f}, {PUPIL_SZ, 0, 0.35f},
    {LOOK_Y, 0, -0.4f}, {HEAD_Y, 0, -0.15f},  // worried
    VAR(PET_EXPR_SCARED), {LID_T, 1, 0.9f}, {SCALE_X, 1, 1.1f}, {SCALE_Y, -1, 1.45f}, {PUPIL_SZ, -1, 0.25f}, {ROLL, 0, 6.f},  // one eye shut tight
    VAR(PET_EXPR_SCARED), {LOOK_X, 0, 0.5f}, {HEAD_X, 0, 0.2f}, {ROLL, 0, 8.f}, {PUPIL_SZ, 0, 0.3f},  // eyeing the door
    VAR(PET_EXPR_SCARED), {SCALE_X, 0, 0.8f}, {SCALE_Y, 0, 0.95f}, {OFF_Y, 0, -0.12f}, {LID_T, 0, 0.35f},
    {LID_T_ANG, 0, -0.6f}, {HEAD_Y, 0, -0.45f}, {LEAN, 0, 0.86f}, {PUPIL_SZ, 0, 0.3f}, {LOOK_Y, 0, 0.45f},
    {SHIVER, 0, 0.7f},  // cowering low, peeking up
    // suspicious
    VAR(PET_EXPR_SUSPICIOUS), {FLAT_T, 0, 0.9f}, {SCALE_Y, 0, 0.5f}, {SCALE_X, 0, 1.1f}, {LOOK_X, 0, 0.3f},  // both narrowed
    VAR(PET_EXPR_SUSPICIOUS), {FLAT_IN, 0, 0.5f}, {FLAT_T, 0, 0.75f}, {SCALE_Y, 0, 0.6f}, {LOOK_X, 0, 0.5f}, {SPREAD, 0, -0.02f},  // a D side-eye
    VAR(PET_EXPR_SUSPICIOUS), {LID_B, 0, 0.28f}, {FLAT_T, 0, 0.6f}, {SCALE_Y, 0, 0.72f}, {LOOK_X, 0, 0.15f}, {PUPIL_SZ, 0, 0.75f},
    {LEAN, 0, 1.06f},  // squinting from below, right at you
    VAR(PET_EXPR_SUSPICIOUS), {ROLL, 0, -8.f}, {LOOK_X, 0, 0.4f}, {FLAT_T, 1, 0.9f}, {SCALE_Y, 1, 0.5f},
    {FLAT_T, -1, 0.f}, {SCALE_Y, -1, 1.05f},  // one eyebrow up
    // curious
    VAR(PET_EXPR_CURIOUS), {SCALE_Y, 0, 1.1f}, {SCALE_X, 0, 1.03f}, {FLAT_T, 0, 0.f}, {TILT, 0, 0.f},
    {PUPIL_SZ, 0, 1.25f}, {ROLL, 0, 6.f}, {LEAN, 0, 1.06f},  // both wide, big pupils
    VAR(PET_EXPR_CURIOUS), {ROLL, 0, 18.f}, {HEAD_Y, 0, 0.15f}, {LOOK_Y, 0, 0.2f},  // a big head tilt
    VAR(PET_EXPR_CURIOUS), {SPREAD, 0, -0.035f}, {SCALE_Y, 0, 1.12f}, {FLAT_T, 0, 0.f}, {PUPIL_SZ, 0, 1.2f}, {LEAN, 0, 1.08f},
    {TILT, 0, 0.f}, {ROLL, 0, 4.f},  // leaning in close
    VAR(PET_EXPR_CURIOUS), {PUPIL_SZ, 0, 1.4f}, {SCALE_Y, 0, 1.14f}, {SCALE_X, 0, 0.94f}, {FLAT_B, 0, 0.f},  // ooh: tall, pupils wide
    // sleepy
    VAR(PET_EXPR_SLEEPY), {LID_T, 0, 0.35f}, {LID_T_ANG, 0, -0.5f}, {FLAT_T, 0, 0.7f}, {SCALE_Y, 0, 0.6f}, {ROLL, 0, 10.f},  // droopy
    VAR(PET_EXPR_SLEEPY), {LID_T, 0, 0.62f}, {FLAT_T, 0, 0.9f}, {SCALE_Y, 0, 0.6f}, {PUPIL_SZ, 0, 1.2f}, {LOOK_Y, 0, -0.3f},  // slits
    VAR(PET_EXPR_SLEEPY), {SPREAD, 0, -0.025f}, {SCALE_Y, 0, 0.52f}, {ROLL, 0, 16.f}, {HEAD_Y, 0, -0.32f},  // slumped together
    VAR(PET_EXPR_SLEEPY), {LID_T, 1, 0.97f}, {FLAT_T, -1, 0.9f}, {SCALE_Y, -1, 0.52f}, {ROLL, 0, 9.f},
    {HEAD_Y, 0, -0.25f},  // one eye already asleep
    // asleep (it rolls over now and then)
    VAR(PET_EXPR_ASLEEP), {LID_T, 0, 0.f}, {LID_B, 0, 1.f}, {SCALE_Y, 0, 0.7f}, {ROLL, 0, 4.f},  // a smile in its sleep
    VAR(PET_EXPR_ASLEEP), {ROLL, 0, 15.f}, {HEAD_Y, 0, -0.45f}, {OFF_Y, 0, -0.07f}, {LEAN, 0, 0.95f},  // slumped low
    VAR(PET_EXPR_ASLEEP), {SPREAD, 0, -0.035f}, {SCALE_X, 0, 0.9f}, {ROLL, 0, -3.f},  // curled up
    VAR(PET_EXPR_ASLEEP), {HEAD_Y, 0, 0.25f}, {ROLL, 0, -14.f}, {SCALE_X, 0, 1.15f}, {OFF_Y, 0, 0.04f},
    {LEAN, 0, 1.f}, {SPREAD, 0, 0.03f},  // head back, out cold
    // dizzy
    VAR(PET_EXPR_DIZZY), {SCALE_Y, 0, 1.1f}, {SCALE_X, 0, 1.05f}, {FLAT_T, 0, 0.f},
    VAR(PET_EXPR_DIZZY), {SCALE_Y, 1, 1.05f}, {SCALE_Y, -1, 0.82f}, {FLAT_T, -1, 0.4f}, {FLAT_T, 1, 0.f},
    VAR(PET_EXPR_DIZZY), {SPREAD, 0, 0.04f}, {LID_T, 0, 0.25f}, {LID_T_ANG, 0, -0.4f}, {SCALE_Y, 0, 0.95f},
    VAR(PET_EXPR_DIZZY), {OFF_Y, 1, 0.06f}, {OFF_Y, -1, -0.06f}, {SCALE_Y, 1, 0.95f}, {SCALE_Y, -1, 1.12f},
    {ROLL, 0, 14.f},  // woozy: the eyes out of line
    // anxious
    VAR(PET_EXPR_ANXIOUS), {PUPIL_SZ, 0, 0.45f}, {SCALE_Y, 0, 1.12f}, {LID_T, 0, 0.12f}, {LEAN, 0, 0.88f},
    VAR(PET_EXPR_ANXIOUS), {SPREAD, 0, -0.035f}, {SCALE_X, 0, 0.84f}, {PUPIL_SZ, 0, 0.5f}, {ROLL, 0, -5.f},  // huddled together
    VAR(PET_EXPR_ANXIOUS), {LID_T, 0, 0.3f}, {LID_T_ANG, 0, -0.8f}, {SCALE_Y, 0, 0.92f}, {PUPIL_SZ, 0, 0.7f},
    VAR(PET_EXPR_ANXIOUS), {SCALE_X, 0, 1.18f}, {SCALE_Y, 0, 0.72f}, {LID_T, 0, 0.25f}, {LID_T_ANG, 0, -0.9f},
    {LID_T_CRV, 0, 0.35f}, {PUPIL_SZ, 0, 0.4f}, {LOOK_X, 0, 0.5f}, {LEAN, 0, 0.95f},  // sweating it: a nervous side-glance
    // annoyed
    VAR(PET_EXPR_ANNOYED), {LOOK_X, 0, 0.5f}, {LOOK_Y, 0, 0.2f}, {ROLL, 0, -4.f}, {HEAD_X, 0, -0.1f},  // side-eye
    VAR(PET_EXPR_ANNOYED), {FLAT_T, 0, 1.f}, {SCALE_Y, 0, 0.5f}, {LOOK_Y, 0, 0.55f}, {PUPIL_SZ, 0, 0.9f}, {ROLL, 0, 0.f},  // pupils pushed up
    VAR(PET_EXPR_ANNOYED), {ROLL, 0, -10.f}, {FLAT_T, 1, 1.f}, {SCALE_Y, 1, 0.45f}, {FLAT_T, -1, 0.6f}, {SCALE_Y, -1, 0.72f},
    {LID_T_ANG, -1, 0.3f}, {LID_T, -1, 0.15f},  // one eye more fed up than the other
    VAR(PET_EXPR_ANNOYED), {FLAT_IN, 0, 0.5f}, {SPREAD, 0, -0.02f}, {FLAT_T, 0, 0.85f}, {SCALE_Y, 0, 0.55f},  // pressed flat
    VAR(PET_EXPR_ANNOYED), {FLAT_T, 0, 1.f}, {SCALE_Y, 0, 0.48f}, {SCALE_X, 0, 1.08f}, {PUPIL_SZ, 0, 0.35f},
    {LOOK_Y, 0, 0.f}, {LOOK_X, 0, 0.f}, {ROLL, 0, 0.f}, {TILT, 0, 19.f}, {HEAD_Y, 0, 0.f},  // deadpan: dot pupils, dead level
    // love (the heart pupils come with it)
    VAR(PET_EXPR_LOVE), {LID_B, 0, 0.35f}, {FLAT_B, 0, 0.3f}, {SCALE_Y, 0, 0.95f}, {SPREAD, 0, -0.03f},  // smitten, cheeks up
    VAR(PET_EXPR_LOVE), {PUPIL_SZ, 0, 1.55f}, {SPREAD, 0, -0.04f}, {SCALE_Y, 0, 1.12f},  // big hearts, close together
    VAR(PET_EXPR_LOVE), {FLAT_T, 0, 0.5f}, {SCALE_Y, 0, 0.85f}, {ROLL, 0, 10.f}, {HEAD_Y, 0, 0.1f},  // dreamy
    // bored
    VAR(PET_EXPR_BORED), {LOOK_X, 0, 0.45f}, {LOOK_Y, 0, -0.2f}, {HEAD_X, 0, 0.08f},  // looking away
    VAR(PET_EXPR_BORED), {LID_T, 0, 0.3f}, {LID_T_ANG, 0, -0.4f}, {FLAT_T, 0, 0.9f}, {SCALE_Y, 0, 0.55f}, {ROLL, 0, 10.f},  // droopy
    VAR(PET_EXPR_BORED), {FLAT_T, 1, 1.f}, {SCALE_Y, 1, 0.45f}, {LOOK_Y, 0, 0.3f}, {ROLL, 0, -8.f},  // one eye given up
    // proud
    VAR(PET_EXPR_PROUD), {LID_B, 0, 0.f}, {FLAT_T, 0, 0.65f}, {FLAT_B, 0, 0.4f}, {SCALE_Y, 0, 0.68f}, {ROLL, 0, -8.f},
    {HEAD_Y, 0, 0.24f},  // smug
    VAR(PET_EXPR_PROUD), {FLAT_IN, 0, 0.5f}, {SPREAD, 0, -0.02f}, {LID_B, 0, 0.55f}, {HEAD_Y, 0, 0.3f},  // chin right up
    // pouty
    VAR(PET_EXPR_POUTY), {PUPIL_SZ, 0, 1.45f}, {SHIVER, 0, 0.2f}, {LOOK_Y, 0, -0.2f},  // lip wobbling
    VAR(PET_EXPR_POUTY), {LOOK_X, 0, 0.5f}, {LOOK_Y, 0, -0.45f}, {HEAD_X, 0, 0.12f}, {ROLL, 0, -12.f},  // won't look at you
    VAR(PET_EXPR_POUTY), {SPREAD, 0, -0.03f}, {SCALE_X, 0, 0.82f}, {SCALE_Y, 0, 0.72f},  // small and huddled
    // excited (star pupils)
    VAR(PET_EXPR_EXCITED), {SCALE_Y, 0, 1.3f}, {PUPIL_SZ, 0, 1.45f},  // huge sparkly eyes
    VAR(PET_EXPR_EXCITED), {LID_B, 0, 0.35f}, {FLAT_B, 0, 0.4f}, {SCALE_Y, 0, 1.f},  // grinning stars
    VAR(PET_EXPR_EXCITED), {SPREAD, 0, -0.04f}, {SCALE_Y, 0, 1.2f}, {ROLL, 0, 8.f},  // bunched up, can't wait
    // laughing (> <)
    VAR(PET_EXPR_LAUGHING), {HEAD_Y, 0, 0.25f}, {ROLL, 0, -8.f}, {LEAN, 0, 1.06f},  // head thrown back
    VAR(PET_EXPR_LAUGHING), {CHEV, -1, 0.f}, {LID_B, -1, 1.f},  // a squeeze and an arc
    VAR(PET_EXPR_LAUGHING), {SPREAD, 0, -0.035f}, {SCALE_X, 0, 1.12f},  // scrunched together
    // wink: always the right eye here; when the wink is shown mirrored, it's the left
    VAR(PET_EXPR_WINK), {FLAT_B, -1, 0.8f}, {SCALE_Y, -1, 0.78f}, {PUPIL_SZ, -1, 1.15f}, {ROLL, 0, -6.f}, {HEAD_Y, 0, 0.08f},
    VAR(PET_EXPR_WINK), {SCALE_Y, -1, 1.05f}, {FLAT_B, -1, 0.2f}, {PUPIL_SZ, -1, 1.f}, {LOOK_X, 0, 0.15f},
    VAR(PET_EXPR_WINK), {SCALE_X, 1, 0.88f}, {LID_B_CRV, 1, 1.f}, {ROLL, 0, -9.f},
    // after a poke: delighted
    VAR(XP_DELIGHT), {PUPIL_SZ, 0, 1.28f}, {SCALE_Y, 0, 1.08f}, {SCALE_X, 0, 1.04f},  // sparkly
    VAR(XP_DELIGHT), {ROLL, 0, 9.f}, {SCALE_Y, 0, 1.12f},
    VAR(XP_DELIGHT), {FLAT_B, 0, 0.35f}, {SCALE_Y, 0, 1.05f}, {PUPIL_SZ, 0, 1.15f}, {LOOK_Y, 0, -0.1f},
    VAR(XP_DELIGHT), {SCALE_Y, 0, 1.24f}, {SCALE_X, 0, 0.96f}, {PUPIL_SZ, 0, 1.f}, {LEAN, 0, 1.04f},
    // petted: purring (its right eye is the one by your finger)
    VAR(XP_PURR), {ROLL, 0, 9.f}, {LID_B, 1, 0.44f}, {LID_B, -1, 0.34f}, {SCALE_Y, 1, 0.8f},  // the eye by your finger squeezes more
    VAR(XP_PURR), {SCALE_X, 0, 1.02f}, {SCALE_Y, 0, 0.72f}, {LEAN, 0, 1.07f}, {HEAD_Y, 0, 0.04f}, {ROLL, 0, 10.f},
    {LID_B_CRV, 0, 0.4f},  // melting
    VAR(XP_PURR), {HEAD_Y, 0, 0.22f}, {ROLL, 0, 3.f}, {LEAN, 0, 1.05f}, {LID_B, 0, 1.f}, {FLAT_B, 0, 0.f},
    {SCALE_Y, 0, 0.8f},  // tipped back, blissed out (closed happy arcs)
    // ...and after
    VAR(XP_BLISS), {LID_B, 0, 0.45f}, {FLAT_B, 0, 0.6f}, {SCALE_Y, 0, 0.78f}, {ROLL, 0, 5.f},
    VAR(XP_BLISS), {ROLL, 0, -8.f},
    VAR(XP_BLISS), {FLAT_B, 0, 0.7f}, {SCALE_Y, 0, 0.82f}, {PUPIL_SZ, 0, 1.12f}, {LOOK_Y, 0, -0.25f}, {HEAD_Y, 0, 0.1f},
};
#undef VAR
constexpr int kVarMax = 10;  // variants per expression, the base included
struct VariantIndex {
    uint16_t at[XP_TOTAL][kVarMax];  // where each variant's changes start in kVariantData
    uint8_t n[XP_TOTAL];             // how many variants (1 = just the base)
    VariantIndex() {
        for (int e = 0; e < XP_TOTAL; e++) n[e] = 1;
        const int total = (int)(sizeof(kVariantData) / sizeof(kVariantData[0]));
        for (int i = 0; i < total; i++)
            if (kVariantData[i].ch == kVarStart) {
                const int e = kVariantData[i].eye;
                if (n[e] < kVarMax) at[e][n[e]++] = (uint16_t)(i + 1);
            }
    }
} gVariants;
int variantCount(int e) { return e >= 0 && e < XP_TOTAL ? gVariants.n[e] : 1; }
// The pose of expression e, variant v (0 = the base).
void buildVariant(int e, int v, Expr& out) {
    out = gExpr[e];
    if (v <= 0 || v >= variantCount(e)) return;
    const int total = (int)(sizeof(kVariantData) / sizeof(kVariantData[0]));
    for (int i = gVariants.at[e][v]; i < total && kVariantData[i].ch != kVarStart; i++) {
        const VarKV& kv = kVariantData[i];
        if (kv.ch == kVarPupil) {
            out.pupilShape = (int)kv.v;
            continue;
        }
        if (kv.eye >= 0) out.r[kv.ch] = kv.v;
        if (kv.eye <= 0) out.l[kv.ch] = kv.v;
    }
}

// pet_event_name's names for the pet_event_t values, in the same order
const char* kEventNames[PET_EVENT_COUNT] = {"Blink", "Poke", "Shake", "Wake",   "Sleep",  "Loud",
                                            "Cold",  "Pet",  "Look around", "Giggle", "Flick", "Battery"};

// ------------------------------------------------------------------- geometry
// Everything on screen is a filled polygon. The generators here make unit shapes (+y up) that
// buildEye then scales, tilts and projects. The point counts set how smooth the curves are: more
// points are smoother on a big screen but cost time in every band that's rasterised.

constexpr int N_BODY = 128;     // points around an eye's outline
constexpr int N_LID_EDGE = 40;  // points along a lid's edge, plus two to close it off
constexpr int N_LID = N_LID_EDGE + 2;
constexpr int N_PUPIL = 128;    // the most points a pupil can have
constexpr int N_HOLE = 48;      // the hole in a ring pupil
constexpr int N_NECK = 2 * 13;  // the neck joining the two eyes as they split apart at boot: two curves of 13

// An outline's bounding box
struct Extents {
    float x0, x1, y0, y1;
};

// cos and sin of kTau * i / n for i < n, worked out once for each n (up to six different n) and kept.
// On a microcontroller sinf and cosf are slow calls and every outline needs them every frame. The
// values are exactly what computing them on the spot would give.
const V2* unitCircle(int n) {
    struct Table {
        int n = 0;
        V2 cs[N_BODY];
    };
    PET_COLD_BSS static Table tabs[6];
    if (n <= 0 || n > N_BODY) return nullptr;
    for (Table& tb : tabs)
        if (tb.n == n) return tb.cs;
    for (Table& tb : tabs) {
        if (tb.n) continue;
        for (int i = 0; i < n; i++) {
            const float t = kTau * (float)i / (float)n;
            tb.cs[i] = {std::cos(t), std::sin(t)};
        }
        tb.n = n;
        return tb.cs;
    }
    return nullptr;  // all six kept already: the caller works them out itself
}

// |c|^e, skipping the pow for e == 1 (a plain ellipse)
inline float powAbs(float c, float e) { return e == 1.f ? std::fabs(c) : std::pow(std::fabs(c), e); }

Extents genOutlineNow(const float* P, V2* out, int n, float flatT, float flatB);

// The eye's outline as n points in a unit box (about [-1,1]^2, +y up), from the look's shape.*
// parameters and how flat its top and bottom are. Both eyes usually share a shape, and it doesn't
// change while a face holds still, so the last two results are kept and reused.
Extents genOutline(const float* P, V2* out, int n, float flatT = 0.f, float flatB = 0.f) {
    struct Memo {
        float key[11];
        int n = 0;
        Extents ex;
        V2 pts[N_BODY];
    };
    PET_COLD_BSS static Memo memo[2];
    static int next = 0;
    const float key[11] = {P[P_SHAPE_SQUARE], P[P_SHAPE_PINCH], P[P_SHAPE_POINT_TOP], P[P_SHAPE_POINT_BOTTOM],
                           P[P_SHAPE_TOP],    P[P_SHAPE_BOTTOM], P[P_SHAPE_TAPER],    P[P_SHAPE_SLANT],
                           flatT,             flatB,            0.f};
    if (n > N_BODY) return genOutlineNow(P, out, n, flatT, flatB);
    for (Memo& m : memo)
        if (m.n == n && !std::memcmp(m.key, key, sizeof(key))) {
            std::memcpy(out, m.pts, sizeof(V2) * n);
            return m.ex;
        }
    Memo& m = memo[next];
    next ^= 1;
    m.ex = genOutlineNow(P, m.pts, n, flatT, flatB);
    std::memcpy(m.key, key, sizeof(key));
    m.n = n;
    std::memcpy(out, m.pts, sizeof(V2) * n);
    return m.ex;
}

// The outline itself: a superellipse (shape.squareness 2 = an ellipse, higher = boxier) whose top and
// bottom halves get their own exponents, then pinched, pointed, scaled top and bottom, tapered and
// slanted, in that order.
Extents genOutlineNow(const float* P, V2* out, int n, float flatT, float flatB) {
    // A flattened side squares up its corners too, but only as much as the eye is already square:
    // round eyes keep soft corners (they'd turn into boxes otherwise) and boxy ones flatten crisply.
    const float sq = P[P_SHAPE_SQUARE], kFlatSq = 1.6f + 5.4f * smooth01(2.4f, 5.f, sq);
    const float eT = 2.f / (sq + kFlatSq * flatT), eB = 2.f / (sq + kFlatSq * flatB);
    const float pinch = P[P_SHAPE_PINCH], pt = P[P_SHAPE_POINT_TOP], pb = P[P_SHAPE_POINT_BOTTOM];
    const float top = P[P_SHAPE_TOP], bottom = P[P_SHAPE_BOTTOM];
    const float taper = P[P_SHAPE_TAPER], slant = P[P_SHAPE_SLANT];
    Extents ex{1e9f, -1e9f, 1e9f, -1e9f};
    const V2* cs = unitCircle(n);
    for (int i = 0; i < n; i++) {
        const float t = kTau * (float)i / (float)n;
        const float c = cs ? cs[i].x : std::cos(t), s = cs ? cs[i].y : std::sin(t);
        const float e = s > 0.f ? eT : eB;
        float x = std::copysign(powAbs(c, e), c);
        float y = std::copysign(powAbs(s, e), s);
        if (pinch > 0.f) y *= std::pow(std::max(0.f, 1.f - x * x), 0.5f * pinch);
        if (y > 0.f && pt > 0.f) x *= std::pow(std::max(0.f, 1.f - y * y), 0.5f * pt);
        if (y < 0.f && pb > 0.f) x *= std::pow(std::max(0.f, 1.f - y * y), 0.5f * pb);
        y *= (y > 0.f ? top * (1.f - 0.45f * flatT) : bottom * (1.f - 0.45f * flatB));
        x *= std::max(0.05f, 1.f + taper * y);
        y += slant * x;
        out[i] = {x, y};
        ex.x0 = std::min(ex.x0, x);
        ex.x1 = std::max(ex.x1, x);
        ex.y0 = std::min(ex.y0, y);
        ex.y1 = std::max(ex.y1, y);
    }
    return ex;
}

// The lowest point (or the highest, with top) of a closed outline at a given x: the contour a closing
// lid settles onto. Outside the outline's x range it gives the nearest tip's y.
float contourY(const V2* pts, int n, float x, float tipL, float tipR, float x0, float x1, bool top) {
    if (x <= x0) return tipL;
    if (x >= x1) return tipR;
    float best = top ? -1e9f : 1e9f;
    for (int i = 0; i < n; i++) {
        const V2 a = pts[i], b = pts[(i + 1) % n];
        if ((a.x <= x && b.x >= x) || (b.x <= x && a.x >= x)) {
            const float y = a.x == b.x ? (top ? std::max(a.y, b.y) : std::min(a.y, b.y))
                                       : a.y + (x - a.x) / (b.x - a.x) * (b.y - a.y);
            best = top ? std::max(best, y) : std::min(best, y);
        }
    }
    return std::fabs(best) < 1e8f ? best : 0.5f * (tipL + tipR);
}

void genCircle(V2* out, int n, float rx = 1.f, float ry = 1.f) {
    const V2* cs = unitCircle(n);
    for (int i = 0; i < n; i++) {
        const float t = kTau * (float)i / (float)n;
        out[i] = cs ? V2{cs[i].x * rx, cs[i].y * ry} : V2{std::cos(t) * rx, std::sin(t) * ry};
    }
}

// Holidays that get special eyes on the day (holidayOn works out which from the date)
enum Holiday { HOL_NONE, HOL_NEW_YEAR, HOL_VALENTINE, HOL_HALLOWEEN, HOL_CHRISTMAS, HOL_RAMADAN, HOL_EID_FITR, HOL_EID_ADHA, HOL_N };

// The holidays' own pupil shapes. They're numbered well past the look's choices (pupil.shape, 0..10)
// so the two never clash.
constexpr int kPupilPumpkin = 20, kPupilSnowflake = 21, kPupilMoon = 22, kPupilEidStar = 23;
// Rounds off a polygon's corners (points counter-clockwise) for soft-cornered pupils: each corner is
// cut back toward its neighbours, `passes` times (Chaikin's method). Every pass doubles the points, up
// to 128.
static int softPoly(const V2* p, int m, int passes, V2* out) {
    V2 a[128], b[128];
    std::memcpy(a, p, sizeof(V2) * m);
    for (int pass = 0; pass < passes && 2 * m <= 128; pass++) {
        for (int i = 0; i < m; i++) {
            const V2 q = a[i], r = a[(i + 1) % m];
            b[2 * i] = q * 0.75f + r * 0.25f;
            b[2 * i + 1] = q * 0.25f + r * 0.75f;
        }
        m *= 2;
        std::memcpy(a, b, sizeof(V2) * m);
    }
    std::memcpy(out, a, sizeof(V2) * m);
    return m;
}
// A unit pupil (radius about 1). The shape numbers are pupil.shape's options in pet_params.h
// (0 Round, 1 Slit ... 10 Bolt), plus the holiday shapes above. `aspect` scales its width
// (pupil.aspect). A ring also fills `hole` with a reversed inner contour, which gets cut out.
// To add a shape, add a case here and its name to pupil.shape's list.
void genPupil(int shape, float aspect, V2* out, int& n, V2* hole, int& nh) {
    nh = 0;
    switch (shape) {
        case 6: {  // diamond: a tall rhombus with just its points softened. Each side gets two extra points
                   // near its ends, so the rounding stays at the corners and the sides stay straight.
            const V2 c[4] = {{0.f, -1.15f}, {0.74f * aspect, 0.f}, {0.f, 1.15f}, {-0.74f * aspect, 0.f}};
            V2 d[12];
            for (int i = 0; i < 4; i++) {
                const V2 a0 = c[i], a1 = c[(i + 1) % 4];
                d[3 * i] = a0;
                d[3 * i + 1] = a0 * 0.85f + a1 * 0.15f;
                d[3 * i + 2] = a0 * 0.15f + a1 * 0.85f;
            }
            n = softPoly(d, 12, 3, out);
            break;
        }
        case 7:  // keyhole: a round top, tapering into a flared tail below
            n = 96;
            for (int i = 0; i < n; i++) {
                const float t = kTau * (float)i / (float)n - 0.5f * kPi;  // starting straight down, anticlockwise
                const float c = std::cos(t), s = std::sin(t);
                const float down = std::max(0.f, -s);  // 0 over the top half, 1 straight down: the tail
                const float r = 0.62f + 0.55f * std::pow(down, 6.f);
                const float w = 1.f - 0.45f * std::pow(down, 2.f);
                out[i] = {aspect * c * r * w, s * r + 0.22f};
            }
            break;
        case 8:  // flower: five round petals
            n = 120;
            for (int i = 0; i < n; i++) {
                const float t = kTau * (float)i / (float)n + 0.5f * kPi;
                const float r = 0.72f + 0.3f * std::pow(std::fabs(std::cos(2.5f * (t - 0.5f * kPi))), 1.6f);
                out[i] = {aspect * std::cos(t) * r, std::sin(t) * r};
            }
            break;
        case 10: {  // a lightning bolt (charging): two slanted strokes, offset, a broad top and a sharp tip
            const V2 c[7] = {{-0.65f, -0.15f}, {-0.15f, -0.15f}, {-0.45f, -1.25f}, {0.6f, 0.2f},
                             {0.15f, 0.2f}, {0.65f, 1.2f}, {0.05f, 1.2f}};
            n = 0;
            for (int i = 0; i < 7; i++) {  // each corner just softened (two points close to it), the edges kept straight
                const V2 q = c[i], pr = c[(i + 6) % 7], nx = c[(i + 1) % 7];
                const float k = i == 2 ? 0.04f : 0.09f;  // (the tip stays sharp)
                out[n++] = {(q.x + (pr.x - q.x) * k) * aspect, q.y + (pr.y - q.y) * k};
                out[n++] = {(q.x + (nx.x - q.x) * k) * aspect, q.y + (nx.y - q.y) * k};
            }
            break;
        }
        case 9: {  // plus: a rounded cross
            const float a = 0.34f, b = 1.f;
            const V2 c[12] = {{a, -b}, {a, -a}, {b, -a}, {b, a}, {a, a}, {a, b},
                              {-a, b}, {-a, a}, {-b, a}, {-b, -a}, {-a, -a}, {-a, -b}};
            V2 cc[12];
            for (int i = 0; i < 12; i++) cc[i] = {c[i].x * aspect, c[i].y};
            n = softPoly(cc, 12, 3, out);
            break;
        }
        default:
        case 0:  // round
            n = 64;
            genCircle(out, n, aspect, 1.f);
            break;
        case 1:  // slit: tall lens with soft points
            n = 72;
            for (int i = 0; i < n; i++) {
                const float t = kTau * (float)i / (float)n;
                const float c = std::cos(t);
                out[i] = {aspect * c * std::pow(std::fabs(c), 0.35f), std::sin(t)};
            }
            break;
        case 2:  // acorn: tall rounded cap; the eye's bottom edge cuts it off
            n = 72;
            for (int i = 0; i < n; i++) {
                const float t = kTau * (float)i / (float)n;
                const float c = std::cos(t), s = std::sin(t);
                const float x = 0.5f * aspect * std::copysign(std::pow(std::fabs(c), 0.8f), c);
                out[i] = {x, std::copysign(std::pow(std::fabs(s), 0.9f), s)};
            }
            break;
        case 3:  // heart
            n = 96;
            for (int i = 0; i < n; i++) {
                const float t = -kTau * (float)i / (float)n;
                const float s = std::sin(t);
                const float x = 16.f * s * s * s;
                const float y = 13.f * std::cos(t) - 5.f * std::cos(2 * t) - 2.f * std::cos(3 * t) - std::cos(4 * t);
                out[i] = {aspect * x / 16.f, (y + 2.5f) / 16.f};
            }
            break;
        case 4: {  // rounded five-point star (Chaikin-smoothed)
            V2 a[40], b[40];
            int m = 10;
            for (int i = 0; i < m; i++) {
                const float t = kPi * 0.5f + kTau * (float)i / (float)m;
                const float r = (i & 1) ? 0.5f : 1.08f;
                a[i] = {std::cos(t) * r * aspect, std::sin(t) * r};
            }
            for (int pass = 0; pass < 2; pass++) {
                for (int i = 0; i < m; i++) {
                    const V2 p = a[i], q = a[(i + 1) % m];
                    b[2 * i] = p * 0.75f + q * 0.25f;
                    b[2 * i + 1] = p * 0.25f + q * 0.75f;
                }
                m *= 2;
                std::memcpy(a, b, sizeof(V2) * m);
            }
            n = m;
            std::memcpy(out, a, sizeof(V2) * m);
            break;
        }
        case 5:  // ring
            n = 64;
            genCircle(out, n, aspect, 1.f);
            nh = N_HOLE;
            for (int i = 0; i < nh; i++) {
                const float t = -kTau * (float)i / (float)nh;
                hole[i] = {std::cos(t) * 0.52f * aspect, std::sin(t) * 0.52f};
            }
            break;
        case kPupilPumpkin:  // pumpkin (Halloween): squat and ribbed, with a little stem on top
            n = 96;
            for (int i = 0; i < n; i++) {
                const float t = kTau * (float)i / (float)n, c = std::cos(t), s = std::sin(t);
                float r = 0.9f + 0.07f * std::fabs(std::cos(2.5f * t));  // the ribs
                const float stem = std::max(0.f, 1.f - std::fabs(t - 0.5f * kPi) / 0.16f);  // a bump straight up: the stem
                out[i] = {aspect * c * r * 1.08f, s * r * 0.86f + 0.32f * stem * stem};
            }
            break;
        case kPupilSnowflake:  // snowflake (Christmas): six thin arms
            n = 96;
            for (int i = 0; i < n; i++) {
                const float t = kTau * (float)i / (float)n + 0.5f * kPi;
                const float arm = std::pow(std::fabs(std::cos(3.f * (t - 0.5f * kPi))), 5.f);
                const float r = 0.36f + 0.72f * arm;
                out[i] = {aspect * std::cos(t) * r, std::sin(t) * r};
            }
            break;
        case kPupilMoon: {  // crescent moon (Ramadan): a disc with a bite taken out by a smaller disc off to one
                   // side, horns up and to the right, then moved so it sits in the middle of the eye
            const float d = 0.28f, rc = 0.8f, tilt = 0.42f;  // the bite's offset and radius, and the turn (radians)
            const float k = (1.f + d * d - rc * rc) / (2.f * d), al = std::acos(k);  // where the circles cross: the horns
            const float ps = std::atan2(std::sin(al), k - d);
            const int no = 56;
            n = 96;
            V2* a = out;
            for (int i = 0; i < no; i++) {  // the outside, round from one horn to the other
                const float th = al + (kTau - 2.f * al) * (float)i / (float)(no - 1);
                a[i] = {std::cos(th), std::sin(th)};
            }
            for (int i = 0; i < n - no; i++) {  // the inside, back again
                const float u = (float)(i + 1) / (float)(n - no + 1), ph = (kTau - ps) - (kTau - 2.f * ps) * u;
                a[no + i] = {d + rc * std::cos(ph), rc * std::sin(ph)};
            }
            const float c = std::cos(tilt), s = std::sin(tilt);
            V2 lo{1e9f, 1e9f}, hi{-1e9f, -1e9f};
            for (int i = 0; i < n; i++) {
                a[i] = {c * a[i].x - s * a[i].y, s * a[i].x + c * a[i].y};
                lo = {std::min(lo.x, a[i].x), std::min(lo.y, a[i].y)};
                hi = {std::max(hi.x, a[i].x), std::max(hi.y, a[i].y)};
            }
            const V2 mid = (lo + hi) * 0.5f;
            for (int i = 0; i < n; i++) out[i] = {aspect * (a[i].x - mid.x) * 1.08f, (a[i].y - mid.y) * 1.08f};
            break;
        }
        case kPupilEidStar: {  // eight-point star (Eid): two squares, one turned an eighth; its points just softened
            V2 a[16];
            for (int i = 0; i < 16; i++) {
                const float t = kPi * 0.5f + kTau * (float)i / 16.f, r = (i & 1) ? 0.765f : 1.05f;
                a[i] = {std::cos(t) * r, std::sin(t) * r};
            }
            n = 64;
            for (int i = 0; i < 16; i++) {  // each corner trimmed a little, each side split in two
                const V2 p = a[i], q = a[(i + 1) % 16];
                out[4 * i] = p * 0.94f + q * 0.06f;
                out[4 * i + 1] = p * 0.65f + q * 0.35f;
                out[4 * i + 2] = p * 0.35f + q * 0.65f;
                out[4 * i + 3] = p * 0.06f + q * 0.94f;
            }
            for (int i = 0; i < n; i++) out[i].x *= aspect;
            break;
        }
    }
}

// The dizzy pupil: a thick spiral band (unit radius), turned by `rot` and flipped by `mirror` (-1) for the
// other eye. It's the outer edge out to the end and the inner edge back; returns the point count.
int genSpiral(V2* out, float rot, float mirror) {
    constexpr int m = 62;
    const float th1 = kTau * 1.75f, hw = 0.1f;
    for (int i = 0; i < m; i++) {
        const float u = (float)i / (float)(m - 1);
        const float th = 0.3f + u * (th1 - 0.3f), r = th / th1;
        const float w = hw * std::min(1.f, 0.4f + 2.f * u);  // thinner at the middle
        const float a = th + rot;
        out[i] = {mirror * std::cos(a) * (r + w), std::sin(a) * (r + w)};
        out[2 * m - 1 - i] = {mirror * std::cos(a) * std::max(0.f, r - w), std::sin(a) * std::max(0.f, r - w)};
    }
    return 2 * m;
}

// The quietest a room is ever taken to be, in dBFS. A sound's loudness is judged against the room's own
// background level, but never a quieter one than this; in a silent room a cough would otherwise count as
// a bang. Raise it to make it harder to startle.
constexpr float kQuietRoom = -60.f;

// The sounds it makes: little ticks, chirps and chimes, never words. It's a pet.
enum SoundKind {
    SND_TICK, SND_CLICK, SND_BEEP, SND_SET, SND_CHIME, SND_BOOP, SND_MMHM, SND_HUH, SND_TING,
    SND_WHISTLE, SND_BANG, SND_CRACKLE,  // fireworks: a rocket going up, a burst, a willow's glitter
    SND_HELLO, SND_GIGGLE, SND_YAWN, SND_EEP, SND_HMPH, SND_DONE,  // his voice: hello, a giggle, a yawn, eep!, hmph, hooray
    SND_N
};

constexpr int N_DIGIT_PTS = 32;  // points around one morphing stroke
constexpr int N_DIGIT_CLIP = N_DIGIT_PTS + 4;  // (cut by its window while a digit rolls)
// The clock's layout, in digit heights: digit width, the step between the two
// digits of a pair, and how far each pair sits from the middle of the screen.
constexpr float kDigitPitch = 0.7f, kDigitPairX = 0.88f;
inline float digitSlotX(int i) { return (i < 2 ? -kDigitPairX : kDigitPairX) + ((i & 1) ? 0.5f : -0.5f) * kDigitPitch; }

// The clock's digits as Hex draws them: chunky and soft, the weight of his eyes. Each is a few
// round-ended strokes (lines, and arcs of ovals) in digit heights, centred on the origin, kGlyphR
// either side of their middle: 0..9, 10 = "-".
struct GlyphStroke {
    bool arc;
    float a, b, c, d, e, f;  // a line: x0 y0 x1 y1; an arc: centre x y, radii x y, from and to (degrees)
};
constexpr float kGlyphR = 0.095f;
const GlyphStroke kGlyph[11][4] = {
    {{true, 0.f, 0.2f, 0.2f, 0.2f, 0.f, 180.f}, {false, -0.2f, 0.2f, -0.2f, -0.2f}, {true, 0.f, -0.2f, 0.2f, 0.2f, 180.f, 360.f},
     {false, 0.2f, -0.2f, 0.2f, 0.2f}},
    {{false, 0.04f, 0.4f, 0.04f, -0.4f}, {false, 0.04f, 0.4f, -0.14f, 0.26f}},
    {{true, 0.f, 0.2f, 0.2f, 0.2f, 160.f, -35.f}, {false, 0.1638f, 0.0853f, -0.2f, -0.4f}, {false, -0.2f, -0.4f, 0.2f, -0.4f}},
    {{true, 0.f, 0.2f, 0.19f, 0.2f, 150.f, -90.f}, {true, 0.f, -0.19f, 0.2f, 0.21f, 90.f, -150.f}},
    {{false, 0.1f, 0.4f, 0.1f, -0.4f}, {false, 0.1f, 0.4f, -0.21f, -0.12f}, {false, -0.21f, -0.12f, 0.22f, -0.12f}},
    {{false, 0.2f, 0.4f, -0.15f, 0.4f}, {false, -0.15f, 0.4f, -0.18f, 0.04f}, {true, 0.f, -0.15f, 0.2f, 0.25f, 140.f, -150.f}},
    {{true, 0.f, -0.17f, 0.2f, 0.23f, 0.f, 360.f}, {false, -0.2f, -0.17f, -0.2f, 0.18f}, {true, 0.f, 0.18f, 0.2f, 0.2f, 180.f, 45.f}},
    {{false, -0.2f, 0.4f, 0.2f, 0.4f}, {false, 0.2f, 0.4f, -0.06f, -0.4f}},
    {{true, 0.f, 0.23f, 0.165f, 0.17f, 0.f, 360.f}, {true, 0.f, -0.17f, 0.205f, 0.23f, 0.f, 360.f}},  // (8: the loops just meet)
    {{true, 0.f, 0.17f, 0.2f, 0.23f, 0.f, 360.f}, {false, 0.2f, 0.17f, 0.2f, -0.18f}, {true, 0.f, -0.18f, 0.2f, 0.2f, 0.f, -135.f}},
    {{false, -0.15f, 0.f, 0.15f, 0.f}}};
const uint8_t kGlyphN[11] = {4, 2, 3, 2, 3, 3, 3, 2, 2, 3, 1};
inline float glyphR(int d) { return d == 8 ? 0.85f * kGlyphR : kGlyphR; }  // (an 8's two loops: a little lighter, so they're open)

// how far digit d reaches either side of its middle (digit heights, its stroke width and all)
inline void glyphSpan(int d, float& x0, float& x1) {
    x0 = 1e9f, x1 = -1e9f;
    for (int s = 0; s < kGlyphN[d]; s++) {
        const GlyphStroke& g = kGlyph[d][s];
        if (!g.arc) {
            x0 = std::min(x0, std::min(g.a, g.c)), x1 = std::max(x1, std::max(g.a, g.c));
            continue;
        }
        for (int i = 0; i <= 24; i++) {
            const float an = (g.e + (g.f - g.e) * (float)i / 24.f) * kDeg, x = g.a + g.c * std::cos(an);
            x0 = std::min(x0, x), x1 = std::max(x1, x);
        }
    }
    x0 -= glyphR(d), x1 += glyphR(d);
}

// ------------------------------------------------------------ voice commands
// The board recognises a fixed list of phrases on the device (firmware/main/voice_phrases.h) and
// hands the words to pet_heard(); parseCommand turns them into a command. Only phrases it knows
// count: anything else gets a puzzled "huh?" rather than a guess. To add a command, add it to
// pet_command_t in pet.h, match its words in parseCommand, and add the phrase on the firmware side.

// A phrase split into words: has() finds a word, seq() two words one after the other.
struct Words {
    char w[32][16];
    int n = 0;
    bool has(const char* a) const {
        for (int i = 0; i < n; i++)
            if (!std::strcmp(w[i], a)) return true;
        return false;
    }
    bool seq(const char* a, const char* b) const {
        for (int i = 0; i + 1 < n; i++)
            if (!std::strcmp(w[i], a) && !std::strcmp(w[i + 1], b)) return true;
        return false;
    }
};

Words splitWords(const char* s) {  // lower case, letters and digits only ("what's" -> "whats"), "1.5" kept whole
    Words ws;
    char cur[16];
    int k = 0;
    auto flush = [&] {
        if (k && ws.n < 32) {
            cur[k] = 0;
            std::memcpy(ws.w[ws.n++], cur, (size_t)k + 1);
        }
        k = 0;
    };
    for (const char* c = s ? s : ""; *c; c++) {
        const unsigned char ch = (unsigned char)*c;
        if (ch == '\'' || ch >= 0x80) continue;  // apostrophes are dropped, curly ones (non-ASCII) too
        const bool digit = ch >= '0' && ch <= '9', alpha = (ch | 32) >= 'a' && (ch | 32) <= 'z';
        const bool point = ch == '.' && k > 0 && cur[k - 1] >= '0' && cur[k - 1] <= '9' && c[1] >= '0' && c[1] <= '9';
        if (digit || alpha || point) {
            if (k < 15) cur[k++] = alpha ? (char)(ch | 32) : (char)ch;
        } else {
            flush();
        }
    }
    flush();
    return ws;
}

// "zero" to "nineteen", and the tens up to "ninety", as numbers (-1 if it isn't one)
int numberWord(const char* w) {
    static const char* kOnes[20] = {"zero",    "one",     "two",       "three",    "four",    "five",    "six",
                                    "seven",   "eight",   "nine",      "ten",      "eleven",  "twelve",  "thirteen",
                                    "fourteen", "fifteen", "sixteen",  "seventeen", "eighteen", "nineteen"};
    static const char* kTens[8] = {"twenty", "thirty", "forty", "fifty", "sixty", "seventy", "eighty", "ninety"};
    for (int i = 0; i < 20; i++)
        if (!std::strcmp(w, kOnes[i])) return i;
    for (int i = 0; i < 8; i++)
        if (!std::strcmp(w, kTens[i])) return 20 + 10 * i;
    return -1;
}

// Seconds in a unit of time ("minutes" = 60), or 0 if it isn't one
float unitWord(const char* w) {
    static const struct {
        const char* w;
        float s;
    } kUnits[] = {{"second", 1.f}, {"seconds", 1.f}, {"sec", 1.f},     {"secs", 1.f},    {"minute", 60.f},
                  {"minutes", 60.f}, {"min", 60.f},  {"mins", 60.f},   {"hour", 3600.f}, {"hours", 3600.f},
                  {"hr", 3600.f},  {"hrs", 3600.f}};
    for (const auto& u : kUnits)
        if (!std::strcmp(w, u.w)) return u.s;
    return 0.f;
}

// "5 minutes", "an hour and a half", "half an hour", "1 hour 30 minutes",
// "ninety seconds", "twenty five minutes", "a couple of minutes" -> seconds (0 = none)
float spokenDuration(const Words& ws) {
    float total = 0.f, pending = -1.f, lastUnit = 0.f;
    for (int i = 0; i < ws.n; i++) {
        const char* w = ws.w[i];
        const char* next = i + 1 < ws.n ? ws.w[i + 1] : "";
        const float unit = unitWord(w);
        if (unit > 0.f) {
            if (pending >= 0.f) {
                total += pending * unit;
                lastUnit = unit;
            }
            pending = -1.f;
        } else if (w[0] >= '0' && w[0] <= '9') {
            pending = (float)std::atof(w);
        } else if (numberWord(w) >= 0) {
            const int v = numberWord(w);
            if (pending >= 20.f && std::fmod(pending, 10.f) == 0.f && v > 0 && v < 10) pending += (float)v;  // twenty five
            else pending = (float)v;
        } else if (!std::strcmp(w, "a") || !std::strcmp(w, "an")) {
            if (pending < 0.f && unitWord(next) > 0.f) pending = 1.f;  // "an hour"
        } else if (!std::strcmp(w, "half")) {
            if (pending >= 0.f) pending += 0.5f;                              // "one and a half minutes"
            else if (lastUnit > 0.f && i >= 2 && !std::strcmp(ws.w[i - 2], "and")) total += 0.5f * lastUnit;  // "...and a half"
            else pending = 0.5f;                                              // "half an hour"
        } else if (!std::strcmp(w, "couple")) {
            pending = 2.f;
        }
    }
    return total;
}

// A time of day: "7", "7:30", "seven thirty", "6 am", "half past seven", "quarter to eight", "19:45",
// "730" -> minutes past midnight (-1 = none). *fixed: it's sure which half of the day ("am", "pm", "in the
// morning", or past 12); otherwise it's whichever of the two comes next.
int spokenClock(const Words& ws, bool* fixed) {
    *fixed = false;
    auto num = [&](int i, int* used) -> int {  // a number at word i: "7", "twenty", "forty five", "oh five"
        *used = 0;
        if (i >= ws.n) return -1;
        const char* w = ws.w[i];
        if (w[0] >= '0' && w[0] <= '9') {
            for (const char* c = w; *c; c++)
                if (*c < '0' || *c > '9') return -1;
            *used = 1;
            return std::atoi(w);
        }
        if ((!std::strcmp(w, "oh") || !std::strcmp(w, "o")) && i + 1 < ws.n) {  // "seven oh five"
            const int v = numberWord(ws.w[i + 1]);
            if (v >= 0 && v < 10) {
                *used = 2;
                return v;
            }
            return -1;
        }
        int v = numberWord(w);
        if (v < 0) return -1;
        *used = 1;
        if (v >= 20 && v % 10 == 0 && i + 1 < ws.n) {
            const int u = numberWord(ws.w[i + 1]);
            if (u > 0 && u < 10) v += u, *used = 2;
        }
        return v;
    };
    int h = -1, m = 0, at = -1;
    for (int i = 0; i < ws.n && h < 0; i++) {
        int used = 0;
        const bool half = !std::strcmp(ws.w[i], "half"), quarter = !std::strcmp(ws.w[i], "quarter");
        if ((half || quarter) && i + 2 < ws.n && (!std::strcmp(ws.w[i + 1], "past") || !std::strcmp(ws.w[i + 1], "to"))) {
            const int v = num(i + 2, &used);
            if (v >= 0 && v <= 24 && used) {
                const bool to = !std::strcmp(ws.w[i + 1], "to");
                h = to ? (v + 23) % 24 : v;
                m = half ? 30 : to ? 45 : 15;
                at = i + 2 + used;
            }
            continue;
        }
        const int v = num(i, &used);
        if (v < 0 || !used) continue;
        if (v >= 100 && v <= 2359 && v % 100 < 60) {  // "730", "1945"
            h = v / 100, m = v % 100, at = i + used;
        } else if (v <= 24) {
            h = v, at = i + used;
            int used2 = 0;
            const int mm = num(at, &used2);
            if (mm >= 0 && mm < 60 && used2) m = mm, at += used2;
        }
    }
    if (h < 0 || h > 24 || m > 59) return -1;
    int pm = -1;  // the half of the day, if it was said
    for (int i = std::max(at, 0); i < ws.n; i++) {
        const char* w = ws.w[i];
        if (!std::strcmp(w, "am") || (!std::strcmp(w, "a") && i + 1 < ws.n && !std::strcmp(ws.w[i + 1], "m")) ||
            !std::strcmp(w, "morning"))
            pm = 0;
        else if (!std::strcmp(w, "pm") || (!std::strcmp(w, "p") && i + 1 < ws.n && !std::strcmp(ws.w[i + 1], "m")) ||
                 !std::strcmp(w, "afternoon") || !std::strcmp(w, "evening") || !std::strcmp(w, "tonight"))
            pm = 1;
        else if (!std::strcmp(w, "night"))
            pm = h == 12 ? 0 : 1;  // ("12 at night": midnight)
    }
    if (h == 24) h = 0;
    if (pm >= 0 && h <= 12) {
        h %= 12;
        if (pm) h += 12;
        *fixed = true;
    } else if (h > 12 || h == 0) {
        *fixed = true;
    }
    return h * 60 + m;
}

pet_command_t parseCommand(const char* text, float* secs) {
    if (secs) *secs = 0.f;
    const Words ws = splitWords(text);
    if (!ws.n) return PET_CMD_NONE;
    const bool timerWord = ws.has("timer") || ws.has("timers");
    const float d = spokenDuration(ws);
    if (ws.has("unmute")) return PET_CMD_UNMUTE;
    if (ws.has("stopwatch") || ws.seq("stop", "watch")) {  // (before "stop": "stop the stopwatch")
        int stops = 0;  // ("stop" said apart from the watch's own: "stop the stop watch")
        for (int i = 0; i < ws.n; i++)
            if (!std::strcmp(ws.w[i], "stop") && !(i + 1 < ws.n && !std::strcmp(ws.w[i + 1], "watch"))) stops++;
        if (stops || ws.has("pause") || ws.has("end") || ws.has("cancel")) return PET_CMD_STOPWATCH_STOP;
        if (ws.has("start") || ws.has("begin") || ws.has("go")) return PET_CMD_STOPWATCH;
        return PET_CMD_STOPWATCH_SHOW;  // (just "stopwatch": it comes up, ready)
    }
    if (ws.seq("start", "timing")) return PET_CMD_STOPWATCH;
    // the alarm clock, reminders and focus sessions (an alarm or reminder's time comes back as
    // PET_CLOCK_ARG: minutes past midnight, + 1440 if it's sure of am / pm, + 2880 every day)
    const bool offWord = ws.has("stop") || ws.has("cancel") || ws.has("off") || ws.has("delete") || ws.has("remove") ||
                         ws.has("end") || ws.has("clear") || ws.has("quit") || ws.has("finish") || ws.seq("never", "mind");
    auto clockArg = [&](int mins, bool fixed) {
        const bool daily = ws.seq("every", "day") || ws.seq("every", "morning") || ws.has("daily") || ws.has("weekday") ||
                           ws.seq("each", "day") || ws.seq("every", "night");
        return (float)mins + (fixed ? 1440.f : 0.f) + (daily ? 2880.f : 0.f);
    };
    if (ws.has("snooze")) return PET_CMD_SNOOZE;
    if (ws.has("alarm") || ws.has("alarms") || ws.seq("wake", "me") || ws.has("wakeup")) {
        if (offWord) return PET_CMD_ALARM_OFF;
        if (d > 0.f && !ws.seq("wake", "me")) {  // "an alarm in 10 minutes": that's a timer
            if (secs) *secs = clampf(d, 1.f, 24.f * 3600.f);
            return PET_CMD_TIMER;
        }
        if (d > 0.f) {  // "wake me up in 20 minutes"
            if (secs) *secs = clampf(d, 1.f, 24.f * 3600.f);
            return PET_CMD_REMIND;
        }
        bool fixed = false;
        const int at = spokenClock(ws, &fixed);
        if (at < 0) {
            if (ws.has("set") || ws.has("new") || ws.has("make") || ws.has("change") || ws.seq("wake", "me") ||
                ws.has("wakeup") || ws.has("an")) {  // no time said: wind it
                if (secs) *secs = 2.f + (clockArg(0, false) >= 2880.f ? 10.f : 0.f);
                return PET_CMD_DIAL;
            }
            if (ws.has("alarms") || (ws.seq("my", "alarm") && ws.n <= 3) || ws.has("show") || ws.has("list") || ws.has("edit"))
                return PET_CMD_ALARMS;  // "my alarms": the list
            return PET_CMD_ALARM_SHOW;  // "when's my alarm"
        }
        if (secs) *secs = clockArg(at, fixed);
        return PET_CMD_ALARM;
    }
    if (ws.has("remind") || ws.has("reminder") || ws.has("reminders")) {
        if (offWord) return PET_CMD_REMIND_OFF;
        if (d > 0.f) {
            if (secs) *secs = clampf(d, 1.f, 24.f * 3600.f);
            return PET_CMD_REMIND;
        }
        bool fixed = false;
        const int at = spokenClock(ws, &fixed);
        if (at < 0) {  // no time said: wind it
            if (secs) *secs = 3.f;
            return PET_CMD_DIAL;
        }
        if (secs) *secs = clockArg(at, fixed);
        return PET_CMD_REMIND_AT;
    }
    if (ws.has("focus") || ws.has("focusing") || ws.has("pomodoro") || ws.has("concentrate") || ws.seq("study", "session") ||
        ws.seq("work", "session") || ws.seq("focus", "mode")) {
        if (offWord) return PET_CMD_STOP;
        if ((ws.has("left") || ws.has("remaining")) || ws.seq("how", "long")) return PET_CMD_TIME_LEFT;
        if (d <= 0.f) {  // no length said: wind it (from the last one)
            if (secs) *secs = 1.f;
            return PET_CMD_DIAL;
        }
        if (secs) *secs = clampf(d, 60.f, 4.f * 3600.f);
        return PET_CMD_FOCUS;
    }
    if ((ws.has("break") || ws.has("breather")) && (ws.has("take") || ws.has("start") || ws.has("have") || ws.has("time") || ws.n <= 2) &&
        !offWord) {
        if (secs) *secs = d > 0.f ? clampf(d, 60.f, 3600.f) : 0.f;
        return PET_CMD_BREAK;
    }
    if (ws.seq("how", "long") && (ws.has("been") || ws.has("going"))) return PET_CMD_STOPWATCH_SHOW;
    if (ws.has("maze") || ws.has("game")) return PET_CMD_GAME;
    if (ws.has("dice") || ws.has("die") || ws.has("dices")) return PET_CMD_DICE;
    if (ws.has("coin") || (ws.has("heads") && ws.has("tails")) || ws.seq("heads", "or")) return PET_CMD_COIN;
    if ((ws.has("yes") && ws.has("no")) || ws.has("should") || ws.seq("yes", "or")) return PET_CMD_YESNO;
    if (ws.has("mute") || ws.seq("be", "quiet") || ws.has("shh") || ws.has("shush") || ws.has("hush") ||
        (ws.has("quiet") && ws.n <= 2))
        return PET_CMD_MUTE;
    if (d == 0.f && (ws.has("stop") || ws.has("cancel") || ws.seq("turn", "off") || ws.has("enough") || ws.seq("never", "mind")))
        return PET_CMD_STOP;
    if ((ws.has("left") || ws.has("remaining") || ws.has("remain")) &&
        (timerWord || ws.seq("how", "long") || ws.seq("how", "much") || ws.has("time")))
        return PET_CMD_TIME_LEFT;
    if (d > 0.f) {
        if (secs) *secs = clampf(d, 1.f, 24.f * 3600.f);
        return PET_CMD_TIMER;
    }
    if (timerWord) return PET_CMD_DIAL;  // "set a timer": how long? wind it (secs 0: a timer)
    if ((ws.has("time") || ws.has("clock")) && !timerWord &&
        (ws.n == 1 || ws.has("what") || ws.has("whats") || ws.has("tell") || ws.has("the") || ws.seq("time", "is")))
        return PET_CMD_TIME;
    if (ws.seq("good", "morning") || ws.has("goodmorning") || (ws.has("morning") && ws.n <= 2) ||
        ws.seq("rise", "and") || ws.seq("wake", "up"))
        return PET_CMD_MORNING;
    if (ws.seq("good", "night") || ws.has("goodnight") || ws.seq("night", "night") || ws.has("sleep") ||
        ws.has("bedtime") || ws.has("nap"))
        return PET_CMD_SLEEP;
    if ((ws.has("good") && (ws.has("boy") || ws.has("girl") || ws.has("job") || ws.has("pet") || ws.has("one"))) ||
        ws.seq("well", "done") || ws.seq("love", "you") || ws.has("cute") || ws.has("clever") || ws.has("smart"))
        return PET_CMD_PRAISE;
    return PET_CMD_NONE;
}

// The outline of a convex shape (1..4 points, counter-clockwise) puffed out
// by r: n points, evenly spaced along it. Two points make a capsule, one a dot.
void roundedPoly(const V2* P, int k, float r, V2* out, int n) {
    constexpr float kArcW = 5.f;  // (a curve gets this many times its share of the points: straight edges need few)
    float L[4];
    V2 nrm[4];
    float per = kTau * r * kArcW;
    for (int i = 0; i < k; i++) {
        const V2 e = P[(i + 1) % k] - P[i];
        L[i] = k > 1 ? len(e) : 0.f;
        nrm[i] = L[i] > 1e-6f ? V2{e.y / L[i], -e.x / L[i]} : V2{0.f, 0.f};
        per += L[i];
    }
    if (k == 1 || per - kTau * r * kArcW < 1e-6f) {  // a dot
        for (int j = 0; j < n; j++) {
            const float a = kTau * (float)j / (float)n;
            out[j] = P[0] + V2{std::cos(a), std::sin(a)} * r;
        }
        return;
    }
    for (int j = 0; j < n; j++) {
        float sArc = per * (float)j / (float)n;
        for (int i = 0; i < k; i++) {
            if (sArc < L[i]) {  // along an edge, pushed out
                out[j] = P[i] + (P[(i + 1) % k] - P[i]) * (sArc / L[i]) + nrm[i] * r;
                break;
            }
            sArc -= L[i];
            const V2 n0 = nrm[i], n1 = nrm[(i + 1) % k];
            float turn = std::atan2(n0.x * n1.y - n0.y * n1.x, dot(n0, n1));
            if (turn < 0.f) turn += kTau;
            const float arc = turn * r * kArcW;
            if (sArc < arc || i == k - 1) {  // round the corner
                const float a = std::atan2(n0.y, n0.x) + std::min(sArc, arc) / std::max(r * kArcW, 1e-6f);
                out[j] = P[(i + 1) % k] + V2{std::cos(a), std::sin(a)} * r;
                break;
            }
            sArc -= arc;
        }
    }
}


// Face -> pixels. The flat face design is wrapped onto a sphere of radius R
// (orthographic back-projection), rotated by the head, then seen through a
// perspective camera. Only the *difference* from the resting projection is
// applied, so the design looks exactly as authored when the head is centred.
// Eyes behave like discs painted on a ball: they slide toward the rim,
// squash along the direction of travel, and the far one shrinks.
// The amounts come from the look's d3.* parameters (pet_params.h); buildScene sets them up.
struct Projector {
    float R = 1.3f, F = 3.f, travel = 1.f;  // sphere radius, camera distance (less = more perspective), how far the eyes slide
    float cyw = 1, syw = 0, cpt = 1, spt = 0;  // cos and sin of the head's yaw and pitch
    V2 shift;
    V2 post;  // a flat shift on the screen after projecting (the slide: the ball's rim mustn't hold it back)
    float cx = 0, cy = 0, scale = 1;  // the face's centre in pixels, and pixels per face unit

    // Face point (u, v) on the sphere, raised d above its surface (pupils sit a little in front or
    // behind), with or without the head's turn, through the camera.
    V2 raw(float u, float v, float d, bool rotated) const {
        const float z = std::sqrt(std::max(R * R - u * u - v * v, 0.f)) + d;
        float x1 = u, y2 = v, z2 = z;
        if (rotated) {
            x1 = u * cyw + z * syw;
            const float z1 = -u * syw + z * cyw;
            y2 = v * cpt + z1 * spt;
            z2 = -v * spt + z1 * cpt;
        }
        const float s = F / (F + (R + d) - z2);
        return {x1 * s, y2 * s};
    }
    // For a screen that's mounted turned (pet_set_screen_turn: 0, 90, 180 or 270): turned() maps an
    // upright pixel to where it's drawn, and upright() maps it back.
    int turn = 0;
    float sw = 0, sh = 0;  // the screen's size
    V2 turned(V2 u) const {
        switch (turn) {
            case 90: return {sw - u.y, u.x};
            case 180: return {sw - u.x, sh - u.y};
            case 270: return {u.y, sh - u.x};
            default: return u;
        }
    }
    V2 upright(V2 q) const {
        switch (turn) {
            case 90: return {q.y, sw - q.x};
            case 180: return {sw - q.x, sh - q.y};
            case 270: return {sh - q.y, q.x};
            default: return q;
        }
    }
    V2 toPixel(V2 f, float d) const {
        // raw(f, d, true) and raw(f, d, false), sharing their sphere depth (one square root, not two)
        const float z = std::sqrt(std::max(R * R - f.x * f.x - f.y * f.y, 0.f)) + d;
        const float x1 = f.x * cyw + z * syw, z1 = -f.x * syw + z * cyw;
        const float y2 = f.y * cpt + z1 * spt, z2 = -f.y * spt + z1 * cpt;
        const float sa = F / (F + (R + d) - z2), sb = F / (F + (R + d) - z);
        const V2 a{x1 * sa, y2 * sa}, b{f.x * sb, f.y * sb};
        const float X = f.x + a.x - b.x - (1.f - travel) * shift.x + post.x;
        const float Y = f.y + a.y - b.y - (1.f - travel) * shift.y + post.y;
        return turned({cx + X * scale, cy - Y * scale});
    }
};

// One eye's local coordinates -> pixels: its tilt, the left eye's mirroring and the head's roll, then
// the eye's scale S and the projection.
struct EyeXform {
    const Projector* pr = nullptr;
    V2 c;
    float ct = 1, st = 0, mir = 1;
    float cr = 1, sr = 0;    // head roll
    float cr2 = 1, sr2 = 0;  // half the roll: pupils counter-rotate to keep looking at you
    Mat2 S;
    V2 local(V2 p, float d = 0.f) const {
        V2 r{p.x * ct - p.y * st, p.x * st + p.y * ct};
        r.x *= mir;
        r = {r.x * cr - r.y * sr, r.x * sr + r.y * cr};
        return pr->toPixel(c + mul(S, r), d);
    }
    // Face-space offset from the eye's centre, with no tilt or mirroring: the gaze and the light
    // come from the same direction for both eyes.
    V2 face(V2 off, float d = 0.f) const {
        off = {off.x * cr2 - off.y * sr2, off.x * sr2 + off.y * cr2};
        return pr->toPixel(c + mul(S, off), d);
    }
};

// Squash and stretch for a fast move: stretched along the velocity v (by up to maxAmt) and thinned
// across it by half as much. gain sets how much speed it takes.
Mat2 velocityStretch(V2 v, float gain, float maxAmt) {
    const float sp = len(v);
    if (sp < 1e-4f || gain <= 0.f) return {};
    const float a = clampf(sp * gain, 0.f, maxAmt);
    return axisScale(v * (1.f / sp), 1.f + a, 1.f - 0.5f * a);
}

struct RGB {
    float r, g, b;
};
constexpr RGB kOrbLight{1.f, 0.97f, 0.9f};  // the boot's ball of light, and the eyes' colour as they split out of it
// Colours are stored in the parameter table as 0xRRGGBB in a float
RGB unpack(float packed) {
    const uint32_t c = (uint32_t)packed;
    return {(float)((c >> 16) & 255) / 255.f, (float)((c >> 8) & 255) / 255.f, (float)(c & 255) / 255.f};
}
inline RGB mixc(RGB a, RGB b, float k) { return RGB{a.r + (b.r - a.r) * k, a.g + (b.g - a.g) * k, a.b + (b.b - a.b) * k}; }
inline void mix(RGB& a, const RGB& b, float t) {
    a.r += (b.r - a.r) * t;
    a.g += (b.g - a.g) * t;
    a.b += (b.b - a.b) * t;
}

// Everything one eye needs to be drawn, built by buildEye each frame, in pixels: two flat layers
// (body and pupil), and lids that are cut out of the body. Each is a filled
// polygon.
struct EyeScene {
    bool on = false;
    V2 body[N_BODY];
    V2 lidT[N_LID];
    int nLidT = 0;
    V2 lidB[N_LID];
    int nLidB = 0;
    bool pupilOn = false;
    V2 pupil[N_PUPIL];
    int nPupil = 0;
    V2 hole[N_HOLE];
    int nHole = 0;
    V2 digit[28][N_DIGIT_CLIP];  // the clock / timer: its eye melts into these strokes
    int digitN[28] = {};
    int nDigit = 0;
    bool digitUnion = false;     // strokes overlap (melting): fill them as a union
    float bodyK = 1.f;           // how much of the eye itself is left (0 = it's all digits)
    float light = 0.f;           // 0 = its own colours, 1 = the boot's ball of light (as the eyes split out of it)
    V2 twin[N_BODY];             // while the two eyes are splitting and still joined: the other eye's outline and
    bool twinOn = false;         // the neck, filled together with this one as a single shape (mergeEyes)
    V2 neck[N_NECK];
    int nNeck = 0;
    Box box;                     // its bounds on screen, so the renderer can skip bands it doesn't touch
};

// Blinks are timed by blinkValue (further down). No lid is drawn over the eye: it squashes shut
// (buildEye), and the opening half of a blink doubles as waking up.
//
// Sequences are choreography written as timed keys. Each key can switch to a pose (at its own speed)
// and fire one small action; keys at the same time all happen together. They're used for waking up,
// dozing off, the idle bits and the bigger reactions. In the idle bits, sideways values (x, roll,
// yaw) are mirrored at random, so it doesn't always do them the same way round. To make a new idle
// bit, write a SeqKey table like the ones below and add it to the end of kBits.
enum SeqAct {
    ACT_NONE,
    ACT_BLINK,   // a = how long it stays shut (s), b = slowness (1 = normal)
    ACT_BOUNCE,  // a = jelly kick (- squash, + stretch tall)
    ACT_GLANCE,  // a = how many looks around the room
    ACT_SHIVER,  // a = seconds, b = amount
    ACT_SLEEP,   // fall asleep
    ACT_END,     // the sequence is over
    ACT_LOOK,    // head + eyes turn to (a, b)
    ACT_EYES,    // pupils only, offset (a, b), gliding over c seconds
    ACT_ARC,     // pupils sweep around a circle from angle a to b (deg) over c seconds
    ACT_HEAD,    // head roll a (deg) and turn b
    ACT_LEAN,    // a: < 1 leans back, > 1 leans in
    ACT_KICK,    // jolt the head: velocity a (turn), b (nod)
    ACT_CROSS,   // cross-eyed for a seconds
    ACT_HOME,    // let go of look / eyes / head / lean
    ACT_LOOK_POKE,  // look toward where it was poked, a = how far
    ACT_WAKEUP,     // go straight into the tired wake-up
    ACT_BUZZ,       // haptics: a pulse of strength a for b seconds
    ACT_SPARKLE,    // a burst of a sparkles, size b
    ACT_SOUND,      // play sound a (SoundKind)
    ACT_JELLY,      // one eye's own squash & stretch: kick a (- squash, + stretch), b = which eye of the
                    // pose (+1 its right, -1 its left, 0 both)
    ACT_GLINT,      // a twinkle by an eye's outer corner: a = which eye of the pose (as ACT_JELLY), b = size
    ACT_SLIDE,      // off the screen and back in from the other side: a = 0 either way, 1 sideways, 2 up/down
    ACT_LOVE,       // heart eyes (its pupils pop into beating hearts) for a seconds, and hearts float up
    ACT_TRYON,      // the first boot's eye picking: a = 0 another look to try, 1 back to its own, 2 the glad
                    // burst for it (sparkles, more if it's rare)
};
struct SeqKey {
    float at;     // seconds from the start
    int expr;     // pose to move to (-1 = keep)
    float speed;  // how quickly to get there (1 = normal)
    int act;      // a SeqAct, with its arguments below
    float a, b, c = 0.f;  // c: only some actions use it
};
// Tired wake-up: crack the eyes open, nod off a little (the head dipping),
// stretch (squeezed shut, wide, trembling), a crunch and pop awake, stretched
// tall, one eye then the other; a double blink and a look around.
constexpr SeqKey kWake[] = {
    {0.00f, XP_GROGGY, 0.28f, ACT_BOUNCE, 0.3f, 0.f},   // eyes crack open, slowly
    {1.00f, -1, 0.f, ACT_BLINK, 0.3f, 1.5f},             // a heavy, slow blink: nodding off again...
    {1.00f, -1, 0.f, ACT_KICK, 0.f, -1.2f},              // the head dips with it
    {1.60f, -1, 0.f, ACT_KICK, 0.f, 1.4f},               // ...and back up
    {2.10f, XP_STRETCH, 0.5f, ACT_NONE, 0.f, 0.f},       // the stretch: squeezed shut, stretched wide, reaching up
    {2.70f, -1, 0.f, ACT_SHIVER, 0.6f, 0.45f},           // a trembly peak
    {3.25f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},            // a little crunch...
    {3.40f, XP_POP, 1.6f, ACT_BOUNCE, 1.4f, 0.f},        // ...pop! wide awake, stretched tall
    {3.40f, -1, 0.f, ACT_KICK, 0.f, 2.f},
    {3.40f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},              // one eye, then the other
    {3.46f, -1, 0.f, ACT_JELLY, 0.6f, -1.f},
    {3.95f, PET_EXPR_NEUTRAL, 1.f, ACT_BLINK, 0.f, 1.f},
    {4.30f, -1, 0.f, ACT_BLINK, 0.f, 1.f},               // double blink
    {4.65f, -1, 0.f, ACT_GLANCE, 2.f, 0.f},              // looks around the room
    {6.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Falling asleep: drowsy, a big breath in, a yawn (stretched wide, trembling),
// heavier lids and a slow blink; the head drops like a weight, it jerks awake,
// eyes flicking open, then heavy lids again and it melts into sleep.
constexpr SeqKey kFallAsleep[] = {
    {0.00f, PET_EXPR_SLEEPY, 0.5f, ACT_NONE, 0.f, 0.f},
    {0.90f, XP_INHALE, 0.7f, ACT_LEAN, 1.03f, 0.f},     // a big breath in (filling up, tall)...
    {1.35f, XP_YAWN, 0.45f, ACT_BOUNCE, 0.5f, 0.f},     // ...the yawn: squeezed shut, stretched wide, head back
    {1.95f, -1, 0.f, ACT_SHIVER, 0.9f, 0.35f},           // yawn tremble
    {2.75f, XP_DROWSY, 0.35f, ACT_BOUNCE, -0.5f, 0.f},  // settle, heavier than before (a little squash)
    {2.75f, -1, 0.f, ACT_KICK, 0.f, -1.f},
    {2.75f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {3.45f, -1, 0.f, ACT_BLINK, 0.45f, 1.8f},            // a slow, heavy blink
    {5.00f, XP_NOD, 0.4f, ACT_NONE, 0.f, 0.f},          // the head drops...
    {5.70f, -1, 0.f, ACT_KICK, 0.f, -1.5f},              // falling faster, like a weight
    {5.85f, XP_POP, 4.f, ACT_KICK, 0.f, 3.5f},          // ...and it jerks awake! eyes flicking open
    {5.85f, -1, 0.f, ACT_BOUNCE, 1.f, 0.f},
    {5.85f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},
    {6.10f, XP_DROWSY, 1.2f, ACT_BOUNCE, -0.3f, 0.f},   // heavy lids again
    {6.80f, PET_EXPR_ASLEEP, 0.3f, ACT_LEAN, 0.97f, 0.f},  // and drifts off
    {7.60f, -1, 0.f, ACT_BOUNCE, -0.35f, 0.f},           // melting into sleep
    {8.50f, -1, 0.f, ACT_SLEEP, 0.f, 0.f},
};

// Idle bits: little things it does on its own now and then, when nobody is playing with it, on top of
// the head tilts. kBits (further down) lists them all with how likely each one is and which moods it
// suits; that's the place to make one more or less common.
constexpr SeqKey kBitLookAround[] = {  // a slow, nosy look round, reacting at each stop
    {0.00f, -1, 0.f, ACT_LOOK, 0.75f, 0.05f, 1.3f},
    {0.25f, -1, 0.f, ACT_BLINK, 0.f, 1.f},              // blinks as the head turns, like real eyes
    {1.00f, XP_NOTICE, 0.7f, ACT_HEAD, 7.f, 0.f},       // oh? (tilts toward it)
    {1.00f, -1, 0.f, ACT_BOUNCE, 0.45f, 0.f},           // perks up: a stretch
    {2.50f, PET_EXPR_NEUTRAL, 0.7f, ACT_LOOK, -0.72f, 0.28f, 2.1f},
    {2.50f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.50f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.20f, PET_EXPR_CURIOUS, 0.7f, ACT_HEAD, -10.f, 0.f},  // what's that over there?
    {4.20f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},                 // the big eye pops: a raised brow
    {5.60f, PET_EXPR_NEUTRAL, 0.8f, ACT_LOOK, 0.18f, -0.4f, 1.4f},
    {5.60f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {6.40f, XP_PEER, 0.6f, ACT_BOUNCE, -0.3f, 0.f},     // hmm, a closer look (narrowing: a squash)
    {7.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_LOOK, 0.f, 0.f, 1.2f},
    {8.10f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {8.70f, -1, 0.f, ACT_HOME, 0.f, 0.f},
    {8.80f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Double take: a glance, back, then the wind-up (a squint, pulling back) and the
// take: stretched tall, the head snapping over.
constexpr SeqKey kBitDoubleTake[] = {
    {0.00f, -1, 0.f, ACT_LOOK, 0.55f, -0.05f},   // a casual glance...
    {0.45f, -1, 0.f, ACT_LOOK, 0.f, 0.f},         // ...back...
    {0.80f, XP_PEER, 4.f, ACT_BOUNCE, -0.6f, 0.f},  // ...wait. (a squint, pulling back: the wind-up)
    {0.80f, -1, 0.f, ACT_LEAN, 0.95f, 0.f},
    {1.00f, XP_POP, 3.f, ACT_LOOK, 0.85f, 0.08f},  // what?!
    {1.00f, -1, 0.f, ACT_BOUNCE, 1.6f, 0.f},       // stretched tall
    {1.00f, -1, 0.f, ACT_KICK, 4.f, 1.5f},         // the head snaps over
    {1.00f, -1, 0.f, ACT_LEAN, 1.05f, 0.f},
    {1.45f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {2.15f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},
    {2.20f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {3.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Something down there: it leans in and squints, studies it, and gives a little nod.
constexpr SeqKey kBitPeer[] = {
    {0.00f, -1, 0.f, ACT_LOOK, 0.4f, -0.4f},          // something down there...
    {0.00f, -1, 0.f, ACT_LEAN, 0.97f, 0.f},           // pulls back a hair first
    {0.30f, XP_PEER, 0.6f, ACT_LEAN, 1.f, 0.f},       // ...leans in and squints
    {0.30f, -1, 0.f, ACT_BOUNCE, -0.35f, 0.f},
    {1.30f, -1, 0.f, ACT_EYES, 0.12f, 0.03f, 0.3f},  // studies it
    {1.90f, -1, 0.f, ACT_EYES, -0.12f, 0.f, 0.35f},
    {2.45f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.25f},
    {2.45f, -1, 0.f, ACT_KICK, 0.f, -1.4f},           // hm. (a little nod)
    {2.90f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {2.90f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},          // opens back up
    {3.00f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {3.80f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Huh? The pupils dart to something, the head follows, and one eye pops like a raised brow.
constexpr SeqKey kBitNotice[] = {
    {0.00f, -1, 0.f, ACT_EYES, 0.5f, 0.15f},              // the pupils dart first...
    {0.18f, XP_NOTICE, 1.5f, ACT_LOOK, 0.5f, 0.15f},      // ...the head follows
    {0.18f, -1, 0.f, ACT_EYES, 0.f, 0.f},
    {0.18f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},              // perks up
    {0.55f, -1, 0.f, ACT_HEAD, -10.f, 0.f},                // huh?
    {0.55f, -1, 0.f, ACT_JELLY, 0.7f, -1.f},               // one eye pops, like a brow
    {1.95f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.05f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},
    {2.10f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.90f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kBitHum[] = {  // a happy little tune: sways side to side
    {0.00f, PET_EXPR_HAPPY, 0.9f, ACT_NONE, 0.f, 0.f},
    {0.35f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {0.35f, -1, 0.f, ACT_EYES, -0.08f, -0.03f, 0.3f},  // the pupils sway a beat behind
    {0.80f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {0.80f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},          // each beat a little squash...
    {0.80f, -1, 0.f, ACT_KICK, 0.f, -0.9f},            // ...and a dip: the head swings on an arc
    {0.80f, -1, 0.f, ACT_EYES, 0.08f, -0.03f, 0.3f},
    {1.25f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {1.25f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},
    {1.25f, -1, 0.f, ACT_KICK, 0.f, -0.9f},
    {1.25f, -1, 0.f, ACT_EYES, -0.08f, -0.03f, 0.3f},
    {1.70f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {1.70f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},
    {1.70f, -1, 0.f, ACT_KICK, 0.f, -0.9f},
    {1.70f, -1, 0.f, ACT_EYES, 0.08f, -0.03f, 0.3f},
    {2.15f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.15f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.35f},
    {2.45f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {3.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// An eye roll: the pupils go up and over, the head tipping back with them, then it drops. Ugh.
constexpr SeqKey kBitEyeRoll[] = {
    {0.00f, PET_EXPR_BORED, 0.8f, ACT_EYES, -1.f, 0.f, 0.35f},   // pupils off to one side...
    {0.55f, -1, 0.f, ACT_ARC, 180.f, 0.f, 0.75f},          // ...up and over
    {0.80f, -1, 0.f, ACT_KICK, 0.f, 1.4f},                 // the head tips back with them
    {1.30f, -1, 0.f, ACT_EYES, 0.f, -0.1f, 0.3f},
    {1.30f, -1, 0.f, ACT_KICK, 0.f, -1.8f},                // ugh: it drops
    {1.30f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {1.40f, -1, 0.f, ACT_LEAN, 0.95f, 0.f},
    {1.75f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {1.90f, -1, 0.f, ACT_BLINK, 0.1f, 1.3f},
    {2.40f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {3.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A big sigh: a deep breath in, then it deflates.
constexpr SeqKey kBitSigh[] = {
    {0.00f, XP_INHALE, 0.6f, ACT_LEAN, 1.02f, 0.f},  // a deep breath in (it fills up, stretching tall)...
    {1.05f, XP_SIGH, 0.4f, ACT_BOUNCE, -0.45f, 0.f},  // ...and out: it deflates
    {1.05f, -1, 0.f, ACT_LEAN, 0.96f, 0.f},
    {1.05f, -1, 0.f, ACT_KICK, 0.f, -1.2f},
    {1.55f, -1, 0.f, ACT_BLINK, 0.15f, 1.5f},
    {3.10f, PET_EXPR_NEUTRAL, 0.6f, ACT_LEAN, 1.f, 0.f},
    {4.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Daydreaming: the gaze drifts up and away, then it snaps out of it with a double blink.
constexpr SeqKey kBitDaydream[] = {
    {0.00f, -1, 0.f, ACT_LOOK, 0.4f, 0.5f},  // gaze drifts up and away
    {0.25f, XP_DREAMY, 0.35f, ACT_HEAD, 5.f, 0.f},
    {1.90f, -1, 0.f, ACT_LOOK, 0.25f, 0.6f},
    {3.10f, -1, 0.f, ACT_BLINK, 0.1f, 1.6f},  // a slow, faraway blink
    {4.20f, XP_POP, 2.f, ACT_HOME, 0.f, 0.f},  // snaps out of it
    {4.20f, -1, 0.f, ACT_BOUNCE, -0.9f, 0.f},
    {4.20f, -1, 0.f, ACT_KICK, 1.6f, 0.8f},    // whoa, where was I
    {4.35f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.70f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.90f, PET_EXPR_NEUTRAL, 1.f, ACT_NONE, 0.f, 0.f},
    {5.50f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A sneeze, with a false alarm first. The buzz is a short pulse of the haptics on the "choo".
constexpr SeqKey kBitSneeze[] = {
    {0.00f, XP_AH, 0.9f, ACT_NONE, 0.f, 0.f},     // ah...
    {0.75f, XP_INHALE, 1.3f, ACT_NONE, 0.f, 0.f}, // false alarm
    {1.05f, XP_AH, 1.6f, ACT_BOUNCE, 0.6f, 0.f},  // ah...!
    {1.80f, XP_CHOO, 5.f, ACT_BOUNCE, -2.2f, 0.f}, // choo!
    {1.80f, -1, 0.f, ACT_KICK, 0.f, -5.f},
    {1.80f, -1, 0.f, ACT_BUZZ, 0.85f, 0.07f},
    {1.85f, -1, 0.f, ACT_SHIVER, 0.25f, 0.6f},
    {2.30f, PET_EXPR_NEUTRAL, 1.2f, ACT_NONE, 0.f, 0.f},
    {2.65f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {3.00f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {3.70f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Three hiccups, about a second apart, each a jolt up and a tiny buzz.
constexpr SeqKey kBitHiccups[] = {
    {0.30f, XP_HIC, 4.f, ACT_BOUNCE, 1.5f, 0.f},
    {0.30f, -1, 0.f, ACT_KICK, 0.f, 4.f},
    {0.30f, -1, 0.f, ACT_BUZZ, 0.5f, 0.03f},
    {0.55f, PET_EXPR_NEUTRAL, 1.f, ACT_NONE, 0.f, 0.f},
    {1.55f, XP_HIC, 4.f, ACT_BOUNCE, 1.5f, 0.f},
    {1.55f, -1, 0.f, ACT_KICK, 0.f, 4.f},
    {1.55f, -1, 0.f, ACT_BUZZ, 0.5f, 0.03f},
    {1.80f, PET_EXPR_NEUTRAL, 1.f, ACT_NONE, 0.f, 0.f},
    {2.60f, XP_HIC, 4.f, ACT_BOUNCE, 1.5f, 0.f},
    {2.60f, -1, 0.f, ACT_KICK, 0.f, 4.f},
    {2.60f, -1, 0.f, ACT_BUZZ, 0.5f, 0.03f},
    {2.60f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},  // the third catches one eye more
    {2.85f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {3.25f, -1, 0.f, ACT_BLINK, 0.1f, 1.2f},
    {4.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Cross-eyed at its own nose for a moment, then it shakes it off.
constexpr SeqKey kBitCrossEyed[] = {
    {0.00f, XP_NOTICE, 1.2f, ACT_CROSS, 1.4f, 0.f},  // looks at its own nose
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {1.45f, PET_EXPR_NEUTRAL, 1.4f, ACT_HEAD, 0.f, 0.09f},  // shakes it off
    {1.45f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {1.45f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {1.60f, -1, 0.f, ACT_HEAD, 0.f, -0.09f},
    {1.75f, -1, 0.f, ACT_HEAD, 0.f, 0.05f},
    {1.90f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.00f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.70f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A sly wink, on the move: a little crouch, then a quick swing of the head (its
// eyes staying on you, so the winking eye ends up facing you), and partway
// through the swing the eye squeezes shut, squashed wide and pushed up,
// leaning right into it, the head tipping toward it, with a glint and a ting.
// The turn lands while it's still winking (the other eye squashes as it
// settles); a beat, then it pops open, stretching past round, and eases back.
constexpr SeqKey kBitWink[] = {
    {0.00f, XP_SLY, 1.6f, ACT_BOUNCE, -0.25f, 0.f},          // a little crouch...
    {0.00f, -1, 0.f, ACT_HEAD, 2.f, 0.f},                    // tipping the other way, just a touch
    {0.10f, -1, 0.f, ACT_LOOK, -0.42f, 0.06f, 0.36f},        // ...then a quick swing of the head...
    {0.10f, -1, 0.f, ACT_KICK, -2.f, 0.f},
    {0.10f, -1, 0.f, ACT_EYES, 0.26f, -0.03f, 0.26f},        // ...its eyes staying on you...
    {0.10f, -1, 0.f, ACT_HEAD, -3.f, 0.f},
    {0.14f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},                  // that eye opens a touch: the wind-up
    {0.20f, PET_EXPR_WINK, 7.f, ACT_JELLY, -1.1f, 1.f},      // ...and it winks on the way. Squeeze!
    {0.20f, -1, 0.f, ACT_LEAN, 1.06f, 0.f},                  // leaning right into it
    {0.20f, -1, 0.f, ACT_HEAD, -6.f, 0.f},                   // tipping toward it
    {0.20f, -1, 0.f, ACT_KICK, 0.f, -1.8f},
    {0.20f, -1, 0.f, ACT_BUZZ, 0.45f, 0.03f},
    {0.24f, -1, 0.f, ACT_GLINT, 1.f, 0.09f},                 // a glint
    {0.24f, -1, 0.f, ACT_SOUND, (float)SND_TING, 0.f},
    {0.46f, -1, 0.f, ACT_JELLY, -0.4f, -1.f},                // the turn lands: the other eye squashes...
    {0.46f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},                // ...and it settles, still winking
    {0.95f, XP_SLY, 2.4f, ACT_JELLY, 1.f, 1.f},              // pops open, stretching past round
    {0.95f, -1, 0.f, ACT_HEAD, -2.f, 0.f},
    {0.95f, -1, 0.f, ACT_LEAN, 1.02f, 0.f},                  // easing back
    {1.30f, PET_EXPR_HAPPY, 1.f, ACT_LOOK, 0.f, 0.f, 0.55f},  // and home on an arc
    {1.38f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.4f},
    {1.75f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {1.75f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {2.15f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {2.80f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kBitSlowBlink[] = {  // the slow, trusting cat blink
    {0.00f, XP_CONTENT, 0.7f, ACT_NONE, 0.f, 0.f},
    {0.65f, -1, 0.f, ACT_BLINK, 0.35f, 1.6f},
    {0.65f, -1, 0.f, ACT_HEAD, 4.f, 0.f},
    {0.65f, -1, 0.f, ACT_LEAN, 1.03f, 0.f},  // leaning in a little: trust
    {2.60f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.60f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {2.90f, PET_EXPR_NEUTRAL, 0.7f, ACT_NONE, 0.f, 0.f},
    {3.70f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// A fly! Its eyes dart after it as it zips about (the head trails behind), it
// lands on its nose: cross-eyed. A shake of the head, and it watches it go.
constexpr SeqKey kBitFly[] = {
    {0.00f, XP_NOTICE, 1.8f, ACT_LOOK, 0.55f, 0.45f},  // what's that?
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {0.38f, -1, 0.f, ACT_LOOK, -0.3f, 0.6f},
    {0.62f, -1, 0.f, ACT_LOOK, 0.25f, 0.25f},
    {0.84f, -1, 0.f, ACT_LOOK, -0.55f, 0.1f},
    {1.08f, -1, 0.f, ACT_LOOK, 0.35f, -0.15f},
    {1.30f, -1, 0.f, ACT_LOOK, 0.f, 0.32f},
    {1.62f, PET_EXPR_CURIOUS, 1.3f, ACT_LOOK, 0.f, -0.05f},  // ...it landed on its nose
    {1.62f, -1, 0.f, ACT_CROSS, 1.25f, 0.f},
    {1.62f, -1, 0.f, ACT_BOUNCE, -0.7f, 0.f},
    {2.90f, PET_EXPR_BORED, 1.5f, ACT_HEAD, 0.f, 0.1f},  // shoo
    {2.90f, -1, 0.f, ACT_BLINK, 0.f, 0.8f},
    {2.90f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {3.04f, -1, 0.f, ACT_HEAD, 0.f, -0.1f},
    {3.18f, -1, 0.f, ACT_HEAD, 0.f, 0.07f},
    {3.32f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.50f, XP_NOTICE, 1.2f, ACT_LOOK, 0.65f, 0.55f},  // there it goes
    {4.30f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {4.40f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {5.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Hmm... aha! Eyes up and away, searching (little darts), then the idea pops.
constexpr SeqKey kBitThink[] = {
    {0.00f, XP_PEER, 0.8f, ACT_LOOK, -0.45f, 0.45f},
    {0.55f, -1, 0.f, ACT_EYES, -0.14f, 0.05f, 0.05f},
    {0.95f, -1, 0.f, ACT_EYES, 0.1f, -0.04f, 0.05f},
    {1.35f, -1, 0.f, ACT_EYES, -0.06f, 0.1f, 0.05f},
    {1.70f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {1.95f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},     // thinking hard: scrunched
    {2.15f, XP_POP, 3.f, ACT_LOOK, 0.f, 0.02f},  // aha!
    {2.15f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.f},
    {2.15f, -1, 0.f, ACT_BOUNCE, 1.3f, 0.f},     // stretched tall
    {2.15f, -1, 0.f, ACT_KICK, 0.f, 2.f},
    {2.15f, -1, 0.f, ACT_SOUND, (float)SND_BOOP, 0.f},
    {2.60f, PET_EXPR_HAPPY, 1.2f, ACT_HEAD, 0.f, 0.f},
    {3.35f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {3.45f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.10f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Shy: it looks down and away, sneaks a peek at you, gets caught, and smiles.
constexpr SeqKey kBitShy[] = {
    {0.00f, XP_CONTENT, 0.8f, ACT_LOOK, -0.45f, -0.38f},
    {0.00f, -1, 0.f, ACT_LEAN, 0.96f, 0.f},
    {1.15f, -1, 0.f, ACT_EYES, 0.42f, 0.33f, 0.f},  // a peek
    {1.65f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.f},      // caught! away again
    {1.65f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {1.65f, -1, 0.f, ACT_BOUNCE, -0.6f, 0.f},       // a flinch
    {1.65f, -1, 0.f, ACT_KICK, -1.5f, -0.8f},       // ducking away
    {2.45f, PET_EXPR_HAPPY, 0.8f, ACT_LOOK, 0.f, 0.f},  // a little smile
    {2.45f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {3.25f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {3.90f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// Off it goes: a wind-up (a squash), it zips off the screen, a beat of nothing,
// then it slides back in from the other side, overshoots a hair and squashes as
// it lands: ta-da. Sideways or up and down. It just slides, eyes front: it
// doesn't look where it's going.
constexpr SeqKey kBitSlide[] = {
    {0.00f, XP_NOTICE, 1.6f, ACT_SLIDE, 0.f, 0.f},
    {0.00f, -1, 0.f, ACT_LOOK, 0.f, 0.f, 0.2f},  // looking straight ahead the whole way
    {0.86f, XP_POP, 2.f, ACT_NONE, 0.f, 0.f},               // back! (coming in wide-eyed)
    {1.35f, PET_EXPR_HAPPY, 1.3f, ACT_BOUNCE, -0.5f, 0.f},  // ta-da
    {1.35f, -1, 0.f, ACT_HOME, 0.f, 0.f},
    {1.60f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.30f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {2.90f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// Peeking up at you: the head dips right down (the eyes low on its face), then
// the pupils roll up to look at you from under, big and soft, with a little
// tilt and a slow blink. Cute.
constexpr SeqKey kBitPeekUp[] = {
    {0.00f, -1, 0.f, ACT_LOOK, 0.f, -0.72f, 0.55f},          // the head dips...
    {0.00f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.f},
    {0.45f, -1, 0.f, ACT_BOUNCE, -0.35f, 0.f},               // settling down there
    {0.60f, XP_PUPPY, 0.9f, ACT_EYES, 0.f, 1.15f, 0.35f},    // ...and the pupils roll up to you
    {0.95f, -1, 0.f, ACT_JELLY, 0.4f, 1.f},
    {1.05f, -1, 0.f, ACT_HEAD, 6.f, 0.f},                    // a little tilt
    {1.70f, -1, 0.f, ACT_BLINK, 0.1f, 1.4f},                 // a slow blink, still looking up
    {2.70f, PET_EXPR_NEUTRAL, 0.8f, ACT_LOOK, 0.f, 0.f, 0.7f},  // and back up
    {2.70f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.5f},
    {2.70f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.40f, -1, 0.f, ACT_HOME, 0.f, 0.f},
    {3.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// ...and the other way: the head tips right up, and it looks down at you over the top.
constexpr SeqKey kBitPeekDown[] = {
    {0.00f, -1, 0.f, ACT_LOOK, 0.f, 0.72f, 0.55f},           // the head lifts...
    {0.00f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.f},
    {0.45f, -1, 0.f, ACT_BOUNCE, 0.35f, 0.f},
    {0.60f, XP_PUPPY, 0.9f, ACT_EYES, 0.f, -1.15f, 0.35f},   // ...and the pupils drop to you
    {0.95f, -1, 0.f, ACT_JELLY, 0.4f, -1.f},
    {1.05f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {1.70f, -1, 0.f, ACT_BLINK, 0.1f, 1.4f},
    {2.70f, PET_EXPR_NEUTRAL, 0.8f, ACT_LOOK, 0.f, 0.f, 0.7f},
    {2.70f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.5f},
    {2.70f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.40f, -1, 0.f, ACT_HOME, 0.f, 0.f},
    {3.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// Tossed up gently and caught: squeezed with glee by the catch, a giggly wiggle,
// then a huge smile up at you (again! again!).
constexpr SeqKey kTossFun[] = {
    {0.00f, PET_EXPR_JOY, 4.f, ACT_KICK, 0.f, -2.f},  // caught! (the catch pushes it down)
    {0.00f, -1, 0.f, ACT_JELLY, -0.6f, 1.f},
    {0.16f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {0.16f, -1, 0.f, ACT_KICK, 0.f, 1.6f},
    {0.16f, -1, 0.f, ACT_JELLY, -0.4f, -1.f},
    {0.32f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {0.32f, -1, 0.f, ACT_KICK, 0.f, 1.4f},
    {0.32f, -1, 0.f, ACT_JELLY, -0.4f, 1.f},
    {0.48f, -1, 0.f, ACT_HEAD, 4.f, 0.f},
    {0.48f, -1, 0.f, ACT_KICK, 0.f, 1.f},
    {0.66f, XP_BEAM, 1.8f, ACT_HEAD, 0.f, 0.f},  // and beams up at you
    {0.66f, -1, 0.f, ACT_BOUNCE, 0.9f, 0.f},
    {0.66f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {0.66f, -1, 0.f, ACT_LOOK, 0.f, 0.25f},
    {1.80f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.85f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Thrown too high, or landed hard: scared stiff, shrinking back, eyes darting
// about (what was that?), then a bit shaken.
constexpr SeqKey kTossScared[] = {
    {0.00f, PET_EXPR_SCARED, 4.f, ACT_SHIVER, 1.4f, 0.9f},
    {0.00f, -1, 0.f, ACT_KICK, 0.f, -3.f},
    {0.00f, -1, 0.f, ACT_LEAN, 0.92f, 0.f},
    {0.25f, -1, 0.f, ACT_LOOK, -0.3f, 0.1f},
    {0.55f, -1, 0.f, ACT_LOOK, 0.35f, 0.05f},
    {0.85f, -1, 0.f, ACT_LOOK, 0.f, 0.f},
    {1.40f, PET_EXPR_SAD, 0.9f, ACT_LEAN, 0.96f, 0.f},  // shaken up
    {1.40f, -1, 0.f, ACT_BLINK, 0.1f, 1.3f},
    {2.60f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {3.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// Praised ("good boy", "well done"...): hearts in its eyes (the pupils pop into beating hearts),
// more hearts floating up from the bottom, a happy swoon side to side, then glad eyes.
constexpr SeqKey kLove[] = {
    {0.00f, PET_EXPR_LOVE, 2.2f, ACT_LOVE, 2.8f, 0.f},
    {0.00f, -1, 0.f, ACT_LOOK, 0.f, 0.05f, 0.35f},  // gazing at you
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.8f, 0.f},  // aww: it swells up
    {0.00f, -1, 0.f, ACT_SOUND, (float)SND_BOOP, 0.f},
    {0.30f, -1, 0.f, ACT_HEAD, 8.f, 0.f},     // a swoon, side to side
    {0.30f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {1.10f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {1.90f, -1, 0.f, ACT_HEAD, 5.f, 0.f},
    {2.90f, XP_DELIGHT, 1.2f, ACT_HEAD, 0.f, 0.f},
    {2.90f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {3.70f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {3.80f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// ---- touch reactions
// Each row is {time in s, pose to move to (-1 keeps the current one), how fast to get there, action,
// a, b[, c]}; see SeqAct above for what a/b/c mean per action. To retime a reaction, shift the `at`
// column; to make it bigger or smaller, scale the BOUNCE/KICK/JELLY numbers. The keys must stay in time
// order (the static_asserts further down check that).
//
// Poked: the push squashes it and knocks it back a hair (the eye nearest the finger most), then it pops
// open, stretched tall, springs back toward you and gives a happy wiggle. Poke it a third and fourth time
// in a row and it stops being fun (kPokeHey, kPokeMad). These play mirrored by seqSide, so "its right
// eye" (b = +1 in ACT_JELLY) is always the one nearest your finger.
constexpr SeqKey kPoke[] = {
    {0.00f, PET_EXPR_JOY, 5.f, ACT_BOUNCE, -1.3f, 0.f},  // squeeze (the finger's push)
    {0.00f, -1, 0.f, ACT_JELLY, -0.8f, 1.f},             // the eye by the finger flinches most
    {0.00f, -1, 0.f, ACT_KICK, -2.2f, -1.f},             // knocked a little away from it
    {0.22f, XP_DELIGHT, 2.4f, ACT_BOUNCE, 1.f, 0.f},     // pops open, stretched tall
    {0.22f, -1, 0.f, ACT_LOOK_POKE, 0.5f, 0.f},          // looking at you
    {0.22f, -1, 0.f, ACT_KICK, 2.5f, 0.8f},              // and springs back toward the finger
    {0.27f, -1, 0.f, ACT_JELLY, 0.6f, -1.f},             // the other eye pops a beat later
    {0.55f, -1, 0.f, ACT_HEAD, 5.f, 0.f},                // a happy little wiggle
    {0.80f, -1, 0.f, ACT_HEAD, -3.f, 0.f},
    {1.05f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {1.50f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.60f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kPokeGasp[] = {  // oh! a surprised pop, then a pleased little smile
    {0.00f, PET_EXPR_SURPRISED, 4.f, ACT_BOUNCE, 1.1f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, 0.f, 1.6f},
    {0.00f, -1, 0.f, ACT_LOOK_POKE, 0.4f, 0.f},
    {0.05f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {0.55f, PET_EXPR_HAPPY, 1.8f, ACT_BOUNCE, 0.4f, 0.f},
    {0.60f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {0.90f, -1, 0.f, ACT_HEAD, -4.f, 0.f},
    {1.20f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {1.60f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.70f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kPokeBright[] = {  // a squeeze, then bright-eyed: you poked me!
    {0.00f, PET_EXPR_JOY, 5.f, ACT_BOUNCE, -1.2f, 0.f},
    {0.00f, -1, 0.f, ACT_JELLY, -0.8f, 1.f},
    {0.20f, PET_EXPR_EXCITED, 2.6f, ACT_BOUNCE, 1.2f, 0.f},
    {0.20f, -1, 0.f, ACT_LOOK_POKE, 0.5f, 0.f},
    {0.20f, -1, 0.f, ACT_KICK, 0.f, 1.4f},
    {0.20f, -1, 0.f, ACT_SPARKLE, 3.f, 0.06f},
    {0.25f, -1, 0.f, ACT_JELLY, 0.6f, -1.f},
    {0.60f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},
    {0.95f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {1.60f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.70f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kPokeTeehee[] = {  // tee-hee: squeezed into > <, shaking with it, then a happy look at you
    {0.00f, PET_EXPR_LAUGHING, 5.f, ACT_BOUNCE, -1.f, 0.f},
    {0.00f, -1, 0.f, ACT_JELLY, -0.6f, 1.f},
    {0.15f, -1, 0.f, ACT_KICK, 0.f, 1.2f},
    {0.30f, -1, 0.f, ACT_KICK, 0.f, -1.f},
    {0.45f, -1, 0.f, ACT_KICK, 0.f, 1.f},
    {0.60f, -1, 0.f, ACT_KICK, 0.f, -0.8f},
    {0.85f, PET_EXPR_HAPPY, 1.8f, ACT_LOOK_POKE, 0.4f, 0.f},
    {0.85f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {1.60f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.70f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Plugged in: "oh?" and a look down at the cable, a zap of power, then its pupils turn into lightning
// bolts and it crackles as it charges up, the eyes swelling in pulses while little bolts rise (loveStep
// spawns those). Ends with a crouch and a big "powered up!" spring.
constexpr SeqKey kCharge[] = {
    {0.00f, XP_NOTICE, 2.5f, ACT_LOOK, 0.f, -0.55f, 0.2f},
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {0.40f, XP_STARTLE, 4.f, ACT_SHIVER, 0.35f, 0.7f},   // zap!
    {0.40f, -1, 0.f, ACT_BOUNCE, -1.f, 0.f},
    {0.40f, -1, 0.f, ACT_BUZZ, 0.8f, 0.05f},
    {0.75f, XP_CHARGED, 2.f, ACT_LOOK, 0.f, 0.05f, 0.3f},  // charging up: its pupils turn to lightning
    {0.75f, -1, 0.f, ACT_SHIVER, 1.2f, 0.4f},
    {0.90f, -1, 0.f, ACT_JELLY, 0.3f, 0.f},
    {0.90f, -1, 0.f, ACT_BUZZ, 0.3f, 0.03f},
    {1.20f, -1, 0.f, ACT_JELLY, 0.45f, 0.f},
    {1.20f, -1, 0.f, ACT_BUZZ, 0.45f, 0.03f},
    {1.50f, -1, 0.f, ACT_JELLY, 0.6f, 0.f},
    {1.50f, -1, 0.f, ACT_BUZZ, 0.6f, 0.03f},
    {1.75f, -1, 0.f, ACT_BOUNCE, -0.9f, 0.f},             // a crouch...
    {1.95f, -1, 0.f, ACT_BOUNCE, 1.8f, 0.f},  // ...powered up!
    {1.95f, -1, 0.f, ACT_KICK, 0.f, 2.6f},
    {1.95f, -1, 0.f, ACT_SPARKLE, 8.f, 0.07f},
    {1.95f, -1, 0.f, ACT_BUZZ, 0.9f, 0.06f},
    {2.15f, -1, 0.f, ACT_GLINT, 1.f, 0.09f},
    {2.40f, -1, 0.f, ACT_BOUNCE, 0.8f, 0.f},
    {3.20f, XP_CONTENT, 1.f, ACT_HOME, 0.f, 0.f},          // ahh
    {3.30f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {4.10f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {4.50f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Showing his battery (the PWR button): the screen fills with liquid to the charge level, and he looks
// down as it pours in, his eyes riding up with it, then shows how he feels about it. Full: chuffed (chin
// up, a glint, a happy wiggle). About half: fine, a little nod, watching the bubbles. Low: a sigh, droopy,
// then a puppy look up at you as if to ask for a charge. Nearly empty: he runs down, nods off and catches
// himself. Charging: bolt eyes, buzzing, following the bubbles up. Each runs about 6.5 s, the time the
// liquid stays on screen; if the battery display is put away early, the sequence is dropped with it.
constexpr SeqKey kBattFull[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.2f},  // oh? down there
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},
    {0.20f, -1, 0.f, ACT_LOOK, 0.f, 0.45f, 0.8f},           // riding up with it
    {1.05f, PET_EXPR_PROUD, 1.4f, ACT_BOUNCE, 1.f, 0.f},    // all full!
    {1.05f, -1, 0.f, ACT_KICK, 0.f, 1.6f},
    {1.20f, -1, 0.f, ACT_GLINT, 1.f, 0.09f},
    {1.25f, -1, 0.f, ACT_BUZZ, 0.4f, 0.04f},
    {2.30f, -1, 0.f, ACT_LOOK, 0.f, 0.05f, 0.5f},           // back to you
    {2.50f, XP_GIDDY, 1.3f, ACT_JELLY, 0.5f, 1.f},          // a happy wiggle
    {2.75f, -1, 0.f, ACT_JELLY, 0.5f, -1.f},
    {3.00f, -1, 0.f, ACT_JELLY, 0.4f, 1.f},
    {3.40f, PET_EXPR_HAPPY, 1.f, ACT_EYES, 0.3f, -0.3f, 0.6f},  // watching a bubble go up
    {4.20f, -1, 0.f, ACT_EYES, 0.25f, 0.2f, 1.1f},
    {5.40f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {5.50f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.4f},
    {6.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kBattOk[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.2f},
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},
    {0.20f, -1, 0.f, ACT_LOOK, 0.f, 0.f, 0.8f},
    {1.10f, XP_CONTENT, 1.2f, ACT_KICK, 0.f, -1.f},         // mm, fine: a little nod
    {1.40f, -1, 0.f, ACT_KICK, 0.f, 0.8f},
    {1.60f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {2.40f, -1, 0.f, ACT_EYES, -0.3f, -0.35f, 0.5f},        // a bubble...
    {3.00f, -1, 0.f, ACT_EYES, -0.25f, 0.f, 1.1f},          // ...up it goes
    {3.30f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {4.30f, PET_EXPR_HAPPY, 0.9f, ACT_EYES, 0.3f, -0.2f, 0.5f},
    {4.90f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.6f},
    {5.00f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {5.60f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {6.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kBattLow[] = {  // running low: a sigh, droopy, and a "charge me?" look up at you
    {0.00f, XP_DROWSY, 1.2f, ACT_LOOK, 0.f, -0.55f, 0.5f},
    {0.90f, XP_SIGH, 0.8f, ACT_BOUNCE, -0.6f, 0.f},          // a sigh
    {0.90f, -1, 0.f, ACT_KICK, 0.f, -1.2f},
    {1.80f, XP_DROOP, 0.7f, ACT_BLINK, 0.4f, 1.8f},          // a long, heavy blink
    {3.00f, XP_PUPPY, 0.9f, ACT_LOOK, 0.f, 0.15f, 0.7f},     // charge me?
    {3.20f, -1, 0.f, ACT_BUZZ, 0.3f, 0.12f},
    {4.40f, PET_EXPR_POUTY, 0.8f, ACT_NONE, 0.f, 0.f},
    {5.30f, -1, 0.f, ACT_BLINK, 0.4f, 1.8f},
    {6.40f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kBattEmpty[] = {  // nearly out: running down, nodding off, catching himself, pleading
    {0.00f, XP_DROWSY, 0.9f, ACT_LOOK, 0.f, -0.6f, 0.7f},    // looking at how little is left
    {0.20f, -1, 0.f, ACT_BUZZ, 0.35f, 0.15f},                // slow, low buzzes rather than a zap
    {0.80f, -1, 0.f, ACT_BUZZ, 0.35f, 0.15f},
    {1.00f, XP_NOD, 0.6f, ACT_KICK, 0.f, -1.6f},             // running down: his head sinks...
    {1.20f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {1.40f, -1, 0.f, ACT_BLINK, 0.9f, 2.2f},                 // ...eyes falling shut
    {2.90f, XP_DROWSY, 1.4f, ACT_KICK, 0.f, 1.f},            // catches himself
    {3.30f, XP_PUPPY, 0.8f, ACT_LOOK, 0.f, 0.15f, 0.9f},     // please?
    {4.40f, -1, 0.f, ACT_BLINK, 0.6f, 2.f},
    {5.30f, XP_DROOP, 0.6f, ACT_KICK, 0.f, -1.f},
    {6.40f, PET_EXPR_NEUTRAL, 0.6f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kBattCharge[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.2f},
    {0.20f, -1, 0.f, ACT_LOOK, 0.f, -0.05f, 0.8f},
    {1.05f, XP_CHARGED, 2.f, ACT_SHIVER, 0.7f, 0.3f},        // filling up: bolt eyes, buzzing
    {1.05f, -1, 0.f, ACT_BUZZ, 0.3f, 0.04f},
    {1.40f, -1, 0.f, ACT_JELLY, 0.35f, 0.f},
    {1.90f, -1, 0.f, ACT_EYES, 0.25f, -0.4f, 0.4f},          // a bubble...
    {2.30f, -1, 0.f, ACT_EYES, 0.2f, 0.25f, 1.f},            // ...all the way up
    {2.40f, -1, 0.f, ACT_JELLY, 0.35f, 0.f},
    {3.40f, -1, 0.f, ACT_EYES, -0.3f, -0.4f, 0.4f},
    {3.80f, -1, 0.f, ACT_EYES, -0.25f, 0.25f, 1.f},
    {4.20f, -1, 0.f, ACT_GLINT, 1.f, 0.08f},
    {4.90f, XP_CONTENT, 1.f, ACT_EYES, 0.f, 0.f, 0.5f},      // ahh
    {5.10f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {6.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// More ways to take being plugged in (one picked at random, never the same twice running):
// a drink of it (looking down at the cable, content, the eyes rising with each gulp, then beaming);
constexpr SeqKey kChargeSip[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.25f},  // oh? down there
    {0.45f, XP_CONTENT, 1.2f, ACT_BLINK, 0.15f, 1.3f},       // mm
    {0.90f, XP_BLISS, 0.9f, ACT_LOOK, 0.f, 0.35f, 1.6f},      // drinking it in: the eyes rise with it
    {1.00f, -1, 0.f, ACT_KICK, 0.f, 0.5f},                    // (gulp)
    {1.00f, -1, 0.f, ACT_BUZZ, 0.25f, 0.03f},
    {1.45f, -1, 0.f, ACT_KICK, 0.f, 0.5f},
    {1.45f, -1, 0.f, ACT_BUZZ, 0.3f, 0.03f},
    {1.90f, -1, 0.f, ACT_KICK, 0.f, 0.6f},
    {1.90f, -1, 0.f, ACT_BUZZ, 0.35f, 0.03f},
    {2.60f, XP_BEAM, 1.3f, ACT_KICK, 0.f, 1.4f},              // full of it
    {2.70f, -1, 0.f, ACT_GLINT, 1.f, 0.08f},
    {3.50f, XP_CONTENT, 1.f, ACT_HOME, 0.f, 0.f},
    {3.70f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {4.40f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {4.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// jump-started (running on fumes, then a jolt: wide awake, a look round, chuffed);
constexpr SeqKey kChargeJolt[] = {
    {0.00f, XP_DROWSY, 1.6f, ACT_LOOK, 0.f, -0.3f, 0.3f},
    {0.38f, XP_STARTLE, 4.f, ACT_KICK, 0.f, 2.2f},            // jolt!
    {0.38f, -1, 0.f, ACT_BUZZ, 0.9f, 0.06f},
    {0.38f, -1, 0.f, ACT_SHIVER, 0.3f, 0.6f},
    {0.80f, XP_POP, 2.5f, ACT_JELLY, 0.5f, 1.f},              // wide awake
    {0.86f, -1, 0.f, ACT_JELLY, 0.5f, -1.f},
    {1.00f, -1, 0.f, ACT_GLANCE, 2.f, 0.f},                   // what? where?
    {2.40f, PET_EXPR_JOY, 1.6f, ACT_KICK, 0.f, 1.6f},         // oh, that: yes!
    {2.40f, -1, 0.f, ACT_SPARKLE, 6.f, 0.06f},
    {2.45f, -1, 0.f, ACT_BUZZ, 0.5f, 0.05f},
    {3.50f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {3.70f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// humming with it (eyes squeezed shut, trembling as the buzz builds, then they snap open: bolts!).
constexpr SeqKey kChargeHum[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.2f},
    {0.40f, XP_GROOVE_SHUT, 1.8f, ACT_SHIVER, 1.15f, 0.35f},   // feeling it
    {0.40f, -1, 0.f, ACT_LOOK, 0.f, 0.1f, 0.4f},
    {0.55f, -1, 0.f, ACT_BUZZ, 0.2f, 0.03f},
    {0.85f, -1, 0.f, ACT_BUZZ, 0.3f, 0.03f},
    {1.10f, -1, 0.f, ACT_BUZZ, 0.4f, 0.03f},
    {1.30f, -1, 0.f, ACT_BUZZ, 0.5f, 0.03f},
    {1.45f, -1, 0.f, ACT_BUZZ, 0.6f, 0.03f},
    {1.58f, XP_CHARGED, 2.5f, ACT_KICK, 0.f, 2.f},              // zing!
    {1.58f, -1, 0.f, ACT_SPARKLE, 8.f, 0.07f},
    {1.58f, -1, 0.f, ACT_BUZZ, 0.8f, 0.06f},
    {2.00f, -1, 0.f, ACT_EYES, 0.3f, 0.2f, 0.12f},              // zippy little looks
    {2.40f, -1, 0.f, ACT_EYES, -0.3f, 0.2f, 0.12f},
    {2.80f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.2f},
    {3.30f, XP_GIDDY, 1.3f, ACT_JELLY, 0.4f, 1.f},
    {3.55f, -1, 0.f, ACT_JELLY, 0.4f, -1.f},
    {4.30f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {4.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// The battery again, each level a second way to feel about it. Full: showing off (a happy sway, smug).
constexpr SeqKey kBattFull2[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.2f},
    {0.20f, -1, 0.f, ACT_LOOK, 0.f, 0.45f, 0.8f},
    {1.05f, PET_EXPR_JOY, 1.6f, ACT_KICK, 0.f, 1.8f},       // all of it!
    {1.05f, -1, 0.f, ACT_SPARKLE, 6.f, 0.06f},
    {1.10f, -1, 0.f, ACT_BUZZ, 0.4f, 0.04f},
    {1.50f, -1, 0.f, ACT_HEAD, 7.f, 0.f},                    // a happy sway
    {1.90f, -1, 0.f, ACT_HEAD, -7.f, 0.f},
    {2.30f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.60f, PET_EXPR_PROUD, 1.2f, ACT_LOOK, 0.f, 0.15f, 0.5f},
    {2.80f, -1, 0.f, ACT_GLINT, 1.f, 0.09f},
    {3.80f, XP_SMUG, 1.f, ACT_EYES, 0.3f, -0.3f, 0.6f},     // a look at it: not bad
    {4.80f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.5f},
    {5.40f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {6.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// About half: squinting at it, a tilt one way and the other (eh), a nod: it'll do.
constexpr SeqKey kBattOk2[] = {
    {0.00f, XP_PEER, 1.4f, ACT_LOOK, 0.f, -0.5f, 0.4f},
    {1.20f, PET_EXPR_CURIOUS, 1.f, ACT_HEAD, 8.f, 0.f},
    {2.00f, -1, 0.f, ACT_HEAD, -5.f, 0.f},
    {2.60f, XP_CONTENT, 1.f, ACT_HEAD, 0.f, 0.f},
    {2.60f, -1, 0.f, ACT_LOOK, 0.f, 0.05f, 0.5f},
    {2.90f, -1, 0.f, ACT_KICK, 0.f, -0.9f},
    {3.10f, -1, 0.f, ACT_KICK, 0.f, 0.7f},
    {3.60f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {4.40f, PET_EXPR_HAPPY, 0.9f, ACT_EYES, -0.3f, -0.3f, 0.5f},
    {5.20f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.6f},
    {6.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Low: uh oh! a look round (for a charger?), then puppy eyes at you.
constexpr SeqKey kBattLow2[] = {
    {0.00f, XP_NOTICE, 2.f, ACT_LOOK, 0.f, -0.55f, 0.3f},
    {0.90f, PET_EXPR_SURPRISED, 1.6f, ACT_KICK, 0.f, 1.2f},
    {1.50f, PET_EXPR_ANXIOUS, 1.f, ACT_GLANCE, 1.f, 0.f},
    {3.30f, XP_PUPPY, 0.9f, ACT_LOOK, 0.f, 0.15f, 0.6f},
    {3.50f, -1, 0.f, ACT_BUZZ, 0.3f, 0.12f},
    {4.60f, PET_EXPR_POUTY, 0.8f, ACT_NONE, 0.f, 0.f},
    {5.40f, -1, 0.f, ACT_BLINK, 0.4f, 1.8f},
    {6.40f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Nearly out: flickering, the eyes falling shut longer each time, a jolt back, please?
constexpr SeqKey kBattEmpty2[] = {
    {0.00f, XP_DROOP, 0.8f, ACT_LOOK, 0.f, -0.6f, 0.8f},
    {0.30f, -1, 0.f, ACT_BUZZ, 0.3f, 0.15f},
    {1.00f, -1, 0.f, ACT_BLINK, 0.25f, 1.6f},
    {1.80f, -1, 0.f, ACT_BLINK, 0.35f, 2.f},
    {2.80f, XP_NOD, 0.6f, ACT_BLINK, 0.5f, 2.2f},
    {2.80f, -1, 0.f, ACT_KICK, 0.f, -1.4f},
    {3.90f, XP_STARTLE, 3.f, ACT_KICK, 0.f, 1.4f},             // !
    {4.30f, XP_PUPPY, 0.8f, ACT_LOOK, 0.f, 0.15f, 0.8f},
    {5.60f, XP_DROOP, 0.6f, ACT_BLINK, 0.6f, 2.f},
    {6.40f, PET_EXPR_NEUTRAL, 0.6f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Charging: watching it fill, a bubble up one side and up the other, then a zing of bolts.
constexpr SeqKey kBattCharge2[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, -0.55f, 0.2f},
    {0.60f, XP_DELIGHT, 1.4f, ACT_EYES, -0.35f, -0.45f, 0.3f},
    {1.00f, -1, 0.f, ACT_EYES, -0.3f, 0.3f, 0.9f},
    {1.90f, -1, 0.f, ACT_EYES, 0.35f, -0.45f, 0.3f},
    {2.30f, -1, 0.f, ACT_EYES, 0.3f, 0.3f, 0.9f},
    {2.30f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {3.30f, XP_CHARGED, 2.f, ACT_SHIVER, 0.6f, 0.3f},
    {3.30f, -1, 0.f, ACT_BUZZ, 0.3f, 0.04f},
    {3.30f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.30f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.3f},
    {4.40f, XP_CONTENT, 1.f, ACT_BLINK, 0.2f, 1.3f},
    {6.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {6.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kPokeNose[] = {  // boop! right between the eyes: it goes cross-eyed at your finger, then giggles
    {0.00f, XP_NOTICE, 4.f, ACT_CROSS, 0.45f, 0.f},
    {0.00f, -1, 0.f, ACT_BOUNCE, -1.f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, 0.f, -1.6f},
    {0.00f, -1, 0.f, ACT_LEAN, 0.96f, 0.f},
    {0.45f, PET_EXPR_JOY, 4.f, ACT_BOUNCE, -0.8f, 0.f},
    {0.45f, -1, 0.f, ACT_KICK, 0.f, 1.5f},
    {0.45f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {0.62f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {0.75f, XP_DELIGHT, 2.2f, ACT_BOUNCE, 0.9f, 0.f},
    {0.75f, -1, 0.f, ACT_LOOK_POKE, 0.3f, 0.f},
    {1.80f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.90f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kPokeEye[] = {  // poked right in the eye: that one squeezes shut, it pulls away, then laughs it off
    {0.00f, XP_FLINCH, 6.f, ACT_JELLY, -1.4f, 1.f},
    {0.00f, -1, 0.f, ACT_BOUNCE, -0.6f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, -2.f, 0.f},
    {0.00f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {0.38f, PET_EXPR_JOY, 3.f, ACT_HEAD, 0.f, 0.f},
    {0.38f, -1, 0.f, ACT_BOUNCE, -0.6f, 0.f},
    {0.62f, XP_DELIGHT, 2.2f, ACT_BOUNCE, 0.9f, 0.f},
    {0.62f, -1, 0.f, ACT_LOOK_POKE, 0.5f, 0.f},
    {0.62f, -1, 0.f, ACT_JELLY, 0.7f, 1.f},  // the poked eye pops back open, wide
    {1.60f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {1.70f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// The third poke in a row: hey! A flinch, then unimpressed: it puffs up and huffs.
constexpr SeqKey kPokeHey[] = {
    {0.00f, XP_STARTLE, 4.f, ACT_BOUNCE, -1.2f, 0.f},  // a flinch...
    {0.00f, -1, 0.f, ACT_JELLY, -0.8f, 1.f},
    {0.00f, -1, 0.f, ACT_KICK, -2.5f, 0.f},
    {0.00f, -1, 0.f, ACT_LOOK_POKE, 0.7f, 0.f},
    {0.35f, PET_EXPR_ANNOYED, 1.6f, ACT_BOUNCE, 0.45f, 0.f},  // ...then hmph: it puffs up...
    {0.35f, -1, 0.f, ACT_LEAN, 0.96f, 0.f},
    {0.70f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},  // ...and huffs out, turning away a little
    {0.70f, -1, 0.f, ACT_HEAD, -4.f, 0.f},
    {2.00f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {2.10f, -1, 0.f, ACT_BLINK, 0.05f, 1.2f},
    {2.70f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// The fourth and any after it: a flinch, then it winds up and stomps, fuming, turns away from your
// finger and peeks back, still grumpy. Pokes count as "in a row" while each comes within 3 s of the last.
constexpr SeqKey kPokeMad[] = {
    {0.00f, XP_STARTLE, 4.f, ACT_BOUNCE, -1.f, 0.f},  // a flinch
    {0.00f, -1, 0.f, ACT_KICK, -3.f, 0.f},
    {0.18f, PET_EXPR_ANGRY, 3.f, ACT_BOUNCE, 0.7f, 0.f},  // winds up, puffing up...
    {0.18f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {0.18f, -1, 0.f, ACT_LOOK_POKE, 0.8f, 0.f},
    {0.40f, -1, 0.f, ACT_BOUNCE, -1.6f, 0.f},  // ...HMPH, a stomp
    {0.40f, -1, 0.f, ACT_KICK, 0.f, -3.f},
    {0.40f, -1, 0.f, ACT_SHIVER, 0.8f, 0.5f},   // fuming
    {0.40f, -1, 0.f, ACT_BUZZ, 0.6f, 0.08f},
    {0.95f, -1, 0.f, ACT_LOOK, -0.75f, 0.05f},  // and turns away from your finger
    {0.95f, -1, 0.f, ACT_HEAD, 8.f, 0.f},       // humph
    {0.95f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {2.60f, -1, 0.f, ACT_LOOK_POKE, 0.5f, 0.f},  // peeks back...
    {2.60f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.00f, PET_EXPR_ANNOYED, 1.f, ACT_NONE, 0.f, 0.f},  // ...still grumpy
    {3.80f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {4.50f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Double tap: a giggle, the eyes squeezed into happy arcs and bobbing, then delighted.
constexpr SeqKey kGiggle[] = {
    {0.00f, PET_EXPR_LAUGHING, 3.f, ACT_BOUNCE, -0.8f, 0.f},
    {0.00f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, 0.f, 2.f},
    {0.00f, -1, 0.f, ACT_JELLY, -0.5f, 1.f},  // each "he" squeezes one eye, alternating
    {0.18f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {0.18f, -1, 0.f, ACT_KICK, 0.f, 2.f},
    {0.18f, -1, 0.f, ACT_JELLY, -0.5f, -1.f},
    {0.36f, -1, 0.f, ACT_HEAD, 5.f, 0.f},
    {0.36f, -1, 0.f, ACT_KICK, 0.f, 1.6f},
    {0.36f, -1, 0.f, ACT_JELLY, -0.4f, 1.f},
    {0.54f, -1, 0.f, ACT_HEAD, -3.f, 0.f},
    {0.54f, -1, 0.f, ACT_KICK, 0.f, 1.2f},
    {0.54f, -1, 0.f, ACT_JELLY, -0.3f, -1.f},
    {0.75f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {0.90f, XP_DELIGHT, 1.6f, ACT_LOOK_POKE, 0.4f, 0.f},
    {0.90f, -1, 0.f, ACT_BOUNCE, 0.7f, 0.f},
    {1.80f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Swiped: knocked sideways, eyes wide, a wobble, then it settles. Mirrored to the side the swipe was on.
constexpr SeqKey kFlick[] = {
    {0.00f, XP_STARTLE, 3.f, ACT_BOUNCE, -1.f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, 6.f, 0.f},  // in the direction of the swipe
    {0.00f, -1, 0.f, ACT_HEAD, 9.f, 0.f},
    {0.00f, -1, 0.f, ACT_JELLY, -0.7f, -1.f},  // the eye on the side it was hit from squashes
    {0.35f, -1, 0.f, ACT_HEAD, -5.f, 0.f},
    {0.65f, -1, 0.f, ACT_HEAD, 2.f, 0.f},
    {0.90f, PET_EXPR_NEUTRAL, 1.f, ACT_HEAD, 0.f, 0.f},
    {1.00f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {1.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Petted, then let go: blissful, a contented breath in and out, a slow happy
// blink, and a little nuzzle of the air where your finger was.
constexpr SeqKey kPetAfter[] = {
    {0.00f, XP_BLISS, 0.8f, ACT_BOUNCE, 0.35f, 0.f},  // a contented breath in...
    {0.00f, -1, 0.f, ACT_LEAN, 1.02f, 0.f},
    {0.55f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},  // ...and out
    {0.55f, -1, 0.f, ACT_KICK, 0.f, -1.f},
    {0.75f, -1, 0.f, ACT_BLINK, 0.25f, 1.7f},  // a slow, happy blink
    {1.70f, -1, 0.f, ACT_HEAD, 5.f, 0.f},     // nuzzling the air
    {2.40f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {2.70f, PET_EXPR_NEUTRAL, 0.6f, ACT_HOME, 0.f, 0.f},
    {3.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// ---- greetings, when you come back (greet() picks one by how long you were gone)
// Back after an hour or more: a happy wiggle. A crouch and a spring up (oh!), then it wiggles, each
// swing dipping on an arc and landing with a squash, the eyes squeezing in turn, and ends on big, glad
// eyes.
constexpr SeqKey kGreetWiggle[] = {
    {0.00f, XP_NOTICE, 2.5f, ACT_BOUNCE, -0.5f, 0.f},  // oh! a little crouch...
    {0.00f, -1, 0.f, ACT_LEAN, 0.97f, 0.f},
    {0.16f, -1, 0.f, ACT_BOUNCE, 1.2f, 0.f},          // ...and up, stretched tall
    {0.16f, -1, 0.f, ACT_KICK, 0.f, 2.f},
    {0.16f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {0.30f, PET_EXPR_HAPPY, 1.8f, ACT_HEAD, 7.f, 0.f},  // a happy wiggle: each swing dips on an arc
    {0.30f, -1, 0.f, ACT_KICK, 0.f, -0.8f},
    {0.30f, -1, 0.f, ACT_BOUNCE, -0.6f, 0.f},          // and lands with a squash, one eye more than the other
    {0.30f, -1, 0.f, ACT_JELLY, -0.5f, 1.f},
    {0.30f, -1, 0.f, ACT_SOUND, (float)SND_BOOP, 0.f},
    {0.54f, -1, 0.f, ACT_HEAD, -7.f, 0.f},
    {0.54f, -1, 0.f, ACT_KICK, 0.f, -0.8f},
    {0.54f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {0.54f, -1, 0.f, ACT_JELLY, -0.5f, -1.f},
    {0.54f, -1, 0.f, ACT_BUZZ, 0.35f, 0.03f},
    {0.78f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {0.78f, -1, 0.f, ACT_KICK, 0.f, -0.6f},
    {0.78f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {0.78f, -1, 0.f, ACT_JELLY, -0.4f, 1.f},
    {0.78f, -1, 0.f, ACT_BUZZ, 0.35f, 0.03f},
    {1.00f, -1, 0.f, ACT_HEAD, -4.f, 0.f},
    {1.00f, -1, 0.f, ACT_JELLY, -0.3f, -1.f},
    {1.25f, XP_DELIGHT, 1.2f, ACT_HEAD, 0.f, 0.f},     // then big, glad eyes
    {1.25f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},
    {1.25f, -1, 0.f, ACT_LEAN, 1.02f, 0.f},
    {2.30f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {3.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Back after most of a day (20 hours or more, if it trusts you enough): a big, sparkly reunion. Huh? A
// squint, leaning in as if to ask "is that...", then the double take: stretched tall, eyes huge. Then a
// big squeeze of joy with sparkles, bouncing up and down (stretch, squash, the eyes in turn), and it
// melts into heart eyes.
constexpr SeqKey kGreetReunion[] = {
    {0.00f, XP_NOTICE, 2.f, ACT_BOUNCE, -0.3f, 0.f},   // huh?
    {0.25f, XP_PEER, 3.f, ACT_LEAN, 1.06f, 0.f},       // is that...
    {0.25f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {0.70f, XP_POP, 3.5f, ACT_BOUNCE, 1.6f, 0.f},     // ...you?! stretched tall, eyes huge
    {0.70f, -1, 0.f, ACT_KICK, 0.f, 2.5f},
    {0.70f, -1, 0.f, ACT_LEAN, 0.98f, 0.f},
    {0.70f, -1, 0.f, ACT_BUZZ, 0.6f, 0.04f},
    {1.05f, PET_EXPR_JOY, 3.f, ACT_BOUNCE, -1.4f, 0.f},  // it is! a big squeeze
    {1.05f, -1, 0.f, ACT_SPARKLE, 8.f, 0.06f},
    {1.05f, -1, 0.f, ACT_SOUND, (float)SND_SET, 0.f},
    {1.05f, -1, 0.f, ACT_KICK, 0.f, 3.f},
    {1.05f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {1.30f, -1, 0.f, ACT_HEAD, 8.f, 0.f},              // bouncing for joy: up on a stretch,
    {1.30f, -1, 0.f, ACT_KICK, 0.f, -1.f},             // down on a squash, the eyes in turn
    {1.42f, -1, 0.f, ACT_BOUNCE, -1.f, 0.f},
    {1.42f, -1, 0.f, ACT_JELLY, -0.5f, 1.f},
    {1.42f, -1, 0.f, ACT_BUZZ, 0.45f, 0.03f},
    {1.60f, -1, 0.f, ACT_HEAD, -8.f, 0.f},
    {1.60f, -1, 0.f, ACT_KICK, 0.f, -1.f},
    {1.78f, -1, 0.f, ACT_BOUNCE, -1.f, 0.f},
    {1.78f, -1, 0.f, ACT_JELLY, -0.5f, -1.f},
    {1.78f, -1, 0.f, ACT_SPARKLE, 6.f, 0.05f},
    {1.78f, -1, 0.f, ACT_BUZZ, 0.45f, 0.03f},
    {1.92f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {2.10f, -1, 0.f, ACT_BOUNCE, -0.7f, 0.f},
    {2.10f, -1, 0.f, ACT_JELLY, -0.4f, 1.f},
    {2.22f, -1, 0.f, ACT_HEAD, -3.f, 0.f},
    {2.52f, PET_EXPR_LOVE, 1.4f, ACT_LOVE, 1.3f, 0.f}, // heart eyes: kept for special occasions like this
    {2.52f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.52f, -1, 0.f, ACT_BOUNCE, 0.8f, 0.f},
    {2.52f, -1, 0.f, ACT_LEAN, 1.02f, 0.f},
    {2.52f, -1, 0.f, ACT_SPARKLE, 4.f, 0.045f},
    {3.80f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {3.90f, -1, 0.f, ACT_BLINK, 0.1f, 1.3f},
    {4.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Back after a week or more: shy at first, since it's been a while, then it warms up. It shrinks away,
// peeks, ducks away again, straightens up and springs into a glad hello.
constexpr SeqKey kGreetShy[] = {
    {0.00f, XP_NOTICE, 1.f, ACT_BOUNCE, 0.4f, 0.f},          // oh. hi.
    {0.70f, PET_EXPR_SAD, 0.7f, ACT_LOOK, -0.5f, -0.45f},     // shrinks, looking down and away
    {0.70f, -1, 0.f, ACT_LEAN, 0.94f, 0.f},
    {0.70f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {0.70f, -1, 0.f, ACT_KICK, -1.2f, -0.6f},
    {2.00f, PET_EXPR_CURIOUS, 0.8f, ACT_LOOK, -0.1f, -0.12f},  // a peek at you (one eye opens wider)...
    {2.00f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},
    {2.70f, PET_EXPR_SAD, 0.9f, ACT_LOOK, -0.45f, -0.4f},     // ...and away again
    {2.70f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {2.70f, -1, 0.f, ACT_KICK, -1.f, 0.f},
    {3.50f, PET_EXPR_HAPPY, 0.7f, ACT_LOOK, 0.f, 0.f},         // warming up, straightening up
    {3.50f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {3.50f, -1, 0.f, ACT_BOUNCE, 0.3f, 0.f},
    {4.10f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},                  // a little crouch...
    {4.30f, XP_DELIGHT, 1.f, ACT_BOUNCE, 1.f, 0.f},            // ...and glad after all
    {4.30f, -1, 0.f, ACT_KICK, 0.f, 1.5f},
    {4.30f, -1, 0.f, ACT_SPARKLE, 4.f, 0.045f},
    {4.30f, -1, 0.f, ACT_SOUND, (float)SND_BOOP, 0.f},
    {5.30f, PET_EXPR_NEUTRAL, 0.7f, ACT_HOME, 0.f, 0.f},
    {5.40f, -1, 0.f, ACT_BLINK, 0.1f, 1.4f},
    {6.10f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Back after a few minutes (3 or more): a glance. A little dip, then it perks up, stretched a touch with
// the head lifting, a quick smile and a tilt.
constexpr SeqKey kGreetGlance[] = {
    {0.00f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {0.10f, XP_NOTICE, 2.5f, ACT_BOUNCE, 0.9f, 0.f},
    {0.10f, -1, 0.f, ACT_KICK, 0.f, 1.4f},
    {0.10f, -1, 0.f, ACT_LEAN, 1.03f, 0.f},
    {0.55f, PET_EXPR_HAPPY, 1.4f, ACT_HEAD, 4.f, 0.f},
    {0.55f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {1.20f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},
    {1.25f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {1.80f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Still holding a grudge (grudgeW over 0.35, however long you were away): the cold shoulder. It puffs up
// and turns away with a huff, gives you a sideways look, and huffs again.
constexpr SeqKey kGreetSulk[] = {
    {0.00f, XP_NOTICE, 1.2f, ACT_BOUNCE, 0.4f, 0.f},          // oh. it's you.
    {0.35f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},                   // a breath in, puffing up...
    {0.35f, -1, 0.f, ACT_LEAN, 1.02f, 0.f},
    {0.55f, PET_EXPR_ANNOYED, 1.4f, ACT_LOOK, -0.7f, 0.05f},   // ...hmph: turns away with a huff
    {0.55f, -1, 0.f, ACT_HEAD, 8.f, 0.f},
    {0.55f, -1, 0.f, ACT_BOUNCE, -0.7f, 0.f},
    {0.55f, -1, 0.f, ACT_KICK, -2.f, -0.8f},
    {0.55f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {2.20f, PET_EXPR_SUSPICIOUS, 1.f, ACT_LOOK, -0.15f, 0.f},  // a sideways look
    {2.20f, -1, 0.f, ACT_HEAD, 3.f, 0.f},
    {2.20f, -1, 0.f, ACT_JELLY, 0.4f, 1.f},
    {3.30f, PET_EXPR_ANNOYED, 0.8f, ACT_HEAD, 0.f, 0.f},       // another little huff
    {3.30f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},
    {3.90f, PET_EXPR_NEUTRAL, 0.6f, ACT_HOME, 0.f, 0.f},
    {4.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// ---- voice command replies
// Understood (a nod and a contented squint), not understood (a tilt of the head: huh?), or understood
// but there's nothing to do (a little head shake). Kept short so they don't get in the way of whatever
// the command sets off.
constexpr SeqKey kGotIt[] = {
    {0.00f, XP_CONTENT, 2.5f, ACT_KICK, 0.f, -3.f},
    {0.12f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {0.45f, PET_EXPR_NEUTRAL, 1.2f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kHuh[] = {
    {0.00f, XP_NOTICE, 1.5f, ACT_HEAD, 13.f, 0.f},
    {0.00f, -1, 0.f, ACT_LOOK, 0.1f, 0.15f},
    {1.10f, PET_EXPR_NEUTRAL, 1.f, ACT_HEAD, 0.f, 0.f},
    {1.15f, -1, 0.f, ACT_HOME, 0.f, 0.f},
    {1.50f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Yes or no? A think: looking up one way, then the other (the answer comes at kPonderFor)
constexpr float kPonderFor = 1.15f;
constexpr SeqKey kPonder[] = {
    {0.00f, PET_EXPR_CURIOUS, 1.4f, ACT_LOOK, -0.4f, 0.45f, 0.3f},
    {0.00f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {0.55f, PET_EXPR_SUSPICIOUS, 1.2f, ACT_LOOK, 0.35f, 0.42f, 0.35f},  // hmm...
    {0.55f, -1, 0.f, ACT_HEAD, 5.f, 0.f},
    {1.05f, -1, 0.f, ACT_HOME, 0.f, 0.f},
    {1.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kNope[] = {
    {0.00f, PET_EXPR_BORED, 1.5f, ACT_HEAD, 0.f, 0.1f},
    {0.16f, -1, 0.f, ACT_HEAD, 0.f, -0.1f},
    {0.32f, -1, 0.f, ACT_HEAD, 0.f, 0.07f},
    {0.48f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {0.70f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},
    {1.10f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// ---- celebrations
// Days 7, 30, 100 and 365 together, its birthday, and the party holidays (see partyOn): a little party.
// A crouch, a spring up into joy with sparkles and a chime, a dance on arcs landing on squashes, and a
// wink for you.
constexpr SeqKey kCelebrate[] = {
    {0.00f, XP_NOTICE, 2.5f, ACT_BOUNCE, -0.5f, 0.f},  // a crouch...
    {0.00f, -1, 0.f, ACT_LEAN, 0.97f, 0.f},
    {0.15f, PET_EXPR_JOY, 2.5f, ACT_BOUNCE, 1.4f, 0.f},  // ...and up! stretched tall
    {0.15f, -1, 0.f, ACT_SPARKLE, 9.f, 0.065f},
    {0.15f, -1, 0.f, ACT_SOUND, (float)SND_CHIME, 0.f},
    {0.15f, -1, 0.f, ACT_BUZZ, 0.6f, 0.05f},
    {0.15f, -1, 0.f, ACT_KICK, 0.f, 3.f},
    {0.15f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {0.55f, -1, 0.f, ACT_HEAD, 9.f, 0.f},   // a little dance: swinging on arcs, landing on squashes
    {0.55f, -1, 0.f, ACT_KICK, 0.f, -1.f},
    {0.55f, -1, 0.f, ACT_JELLY, -0.5f, 1.f},
    {0.90f, -1, 0.f, ACT_HEAD, -9.f, 0.f},
    {0.90f, -1, 0.f, ACT_BOUNCE, -1.f, 0.f},
    {0.90f, -1, 0.f, ACT_KICK, 0.f, -1.f},
    {0.90f, -1, 0.f, ACT_JELLY, -0.5f, -1.f},
    {0.90f, -1, 0.f, ACT_SPARKLE, 7.f, 0.055f},
    {1.25f, -1, 0.f, ACT_HEAD, 7.f, 0.f},
    {1.25f, -1, 0.f, ACT_KICK, 0.f, -0.8f},
    {1.25f, -1, 0.f, ACT_JELLY, -0.4f, 1.f},
    {1.60f, -1, 0.f, ACT_HEAD, -4.f, 0.f},
    {1.60f, -1, 0.f, ACT_BOUNCE, -0.7f, 0.f},
    {1.60f, -1, 0.f, ACT_SPARKLE, 7.f, 0.05f},
    {1.60f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {1.95f, PET_EXPR_WINK, 3.f, ACT_HEAD, 0.f, 0.f},  // and a wink for you
    {1.95f, -1, 0.f, ACT_JELLY, -1.4f, 1.f},
    {1.99f, -1, 0.f, ACT_GLINT, 1.f, 0.07f},
    {1.99f, -1, 0.f, ACT_SOUND, (float)SND_TING, 0.f},
    {2.75f, XP_BEAM, 1.f, ACT_BOUNCE, 0.6f, 0.f},  // beaming
    {3.55f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {4.25f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// New Year's fireworks: the show, from the stroke of midnight. Each shot is
//   at:   when it bursts, in seconds after midnight
//   x, y: where, in face units. x is flipped when the whole show is mirrored; y is measured up from the
//         eyes' centre line, since the fireworks are in the sky behind it, mostly above
//   size: how big the burst is
//   rise: how long its rocket takes to climb (it launches at `at - rise`)
//   kind: 0 a round peony, 1 a willow that droops further and lingers (and crackles)
// The shape of the show: a big one right at midnight, a few, a pause, then the finale. Add or move rows
// freely; kFwShots and the Firework array follow the table's length.
struct FwShot {
    float at, x, y, size, rise;
    int kind;
};
constexpr FwShot kFwShow[] = {
    {0.00f, 0.00f, 0.62f, 0.52f, 0.95f, 0},   // midnight!
    {1.15f, -0.50f, 0.54f, 0.38f, 0.75f, 0}, {1.70f, 0.46f, 0.62f, 0.40f, 0.80f, 1},
    {2.80f, -0.18f, 0.72f, 0.34f, 0.70f, 0}, {3.25f, 0.60f, 0.42f, 0.36f, 0.70f, 0},
    {3.70f, -0.62f, 0.38f, 0.36f, 0.70f, 1}, {4.80f, 0.16f, 0.66f, 0.44f, 0.85f, 0},
    {5.55f, -0.42f, 0.64f, 0.40f, 0.75f, 0}, {5.85f, 0.50f, 0.56f, 0.38f, 0.75f, 1},
    {7.20f, 0.00f, 0.64f, 0.44f, 0.80f, 0},   // the finale
    {7.45f, -0.52f, 0.50f, 0.38f, 0.75f, 0}, {7.65f, 0.52f, 0.52f, 0.38f, 0.75f, 0},
    {7.85f, -0.28f, 0.74f, 0.34f, 0.70f, 0}, {8.05f, 0.30f, 0.74f, 0.34f, 0.70f, 0},
    {8.60f, 0.00f, 0.58f, 0.58f, 0.95f, 1},   // and the last, the biggest: a willow
};
constexpr int kFwShots = (int)(sizeof(kFwShow) / sizeof(kFwShow[0]));
constexpr float kFwLead = 1.2f;  // kFireworks starts this long before the first bang, so he's already looking up
// Watching them: it sinks down low so there's sky to see, and looks up. Its pupils follow each rocket
// up (fireworksStep steers them, not these keys). A jump at the first bang, then big soft eyes, a head
// tilt one way and the other; thrilled at the finale, then delighted, beaming, and back up. The times
// line up with kFwShow plus kFwLead: move the show and these need moving too.
constexpr SeqKey kFireworks[] = {
    {0.00f, XP_NOTICE, 1.6f, ACT_LOOK, 0.f, -0.62f, 0.7f},    // hm? something's going up...
    {0.00f, -1, 0.f, ACT_EYES, 0.f, 0.6f, 0.5f},
    {0.55f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},                 // settling down low
    {1.20f, XP_WHEE, 6.f, ACT_BOUNCE, 1.3f, 0.f},             // BANG: midnight! stretched tall, thrilled
    {1.20f, -1, 0.f, ACT_LEAN, 0.95f, 0.f},                   // leaning back
    {1.75f, XP_PUPPY, 1.2f, ACT_LEAN, 1.f, 0.f},              // ooh...
    {1.75f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {5.10f, -1, 0.f, ACT_HEAD, -5.f, 0.f},
    {8.35f, XP_WHEE, 2.f, ACT_HEAD, 0.f, 0.f},                // the finale! thrilled
    {9.80f, -1, 0.f, ACT_LEAN, 0.96f, 0.f},                   // the big one: whoa
    {10.40f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {11.00f, PET_EXPR_JOY, 1.5f, ACT_BOUNCE, 1.f, 0.f},       // delighted
    {11.00f, -1, 0.f, ACT_LOOK, 0.f, 0.f, 0.6f},              // sitting back up
    {11.00f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.4f},
    {11.90f, XP_BEAM, 1.f, ACT_BOUNCE, 0.6f, 0.f},            // beaming
    {12.80f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {13.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// ---- friends: another Hex nearby. Their games are scripted beat by beat in friendStep and the
// functions around it, which know where the friend is and who's where on the stage. This "carrier"
// sequence does nothing itself: it just keeps a sequence running (so idle life stays out of the way)
// while that code sets the pose and gaze. carrier() keeps restarting it, so the 40 s never runs out.
constexpr SeqKey kFriendCarrier[] = {
    {0.00f, -1, 0.f, ACT_NONE, 0.f, 0.f},
    {40.0f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// ---- boot and new eyes
// Boot: a speck of light comes alive (the "activation", drawn in buildUi), swells into a ball, and the
// ball divides into the two eyes like a cell: it stretches, pinches in the middle, thins to a thread and
// snaps, and the halves fly apart into eyes, the colour flowing in and the pupils popping up (more
// sparkles the rarer the look). Then its first moments: blinking, looking about, then at you.
// New eyes (a roll or a preset): the eyes run together and melt into the ball, a neck reaching between
// them first; it swirls while the new look settles in, and splits again into the new eyes. The ball, its
// neck and the split aren't a separate drawing: they're the eyes themselves, reshaped (revealStep sets
// `blob`, buildEye and mergeEyes draw it). A RevealPlan says how long each phase lasts.
struct RevealPlan {
    float intro;  // boot: the activation, before the split
    float merge;  // new eyes: running together into the ball (0: boot)
    float swirl;  // ...and swirling, before the split
    float from;   // where on the split's own clock to start (boot: 0, from the swell; new eyes: the ball's already big)
};
// The split, on its own clock (seconds from when it starts): the ball swells to full size by
// kSplitGather, gathers itself with a squeeze, divides (the thread snapping at kSplitSnap), the halves fly
// to their places and the pupils pop up by kSplitPupils, and by kSplitFormed they're ordinary eyes.
// Stretch these to slow the whole split down; keep them in increasing order.
constexpr float kSplitGather = 0.32f, kSplitDivide = 0.45f, kSplitSnap = 1.05f, kSplitFly = 0.45f,
                kSplitPupils = 1.4f, kSplitFormed = 1.7f;
constexpr RevealPlan kBootPlan = {5.35f, 0.f, 0.f, 0.f};
constexpr RevealPlan kRollPlan = {0.f, 0.6f, 0.55f, kSplitGather};
constexpr float rollSplitAt() { return kRollPlan.merge + kRollPlan.swirl - kRollPlan.from; }  // (split clock 0, on its clock)
// The activation, in seconds from power-on: in the dark a speck of light tries to come on (a flicker,
// gone, a brighter one, gone) and catches; it beats like a heart, lub-dub, and again stronger, growing
// with each; it swells into a little ball, gathers motes of light spiralling in while it trembles,
// squeezes, and swells into the ball that divides. Slow and quiet: it only happens once.
constexpr float kOrbIn0 = 0.7f, kOrbIn1 = 1.9f, kOrbBeat1 = 2.3f, kOrbBeat2 = 2.52f, kOrbBeat3 = 3.15f,
                kOrbBeat4 = 3.37f, kOrbGrow0 = 3.45f, kOrbGrow1 = 3.95f;
constexpr float kOrbCharge0 = 4.3f, kOrbSqueeze = 4.95f;
// the speck trying to come on: how bright it is, ti seconds in (two false starts, then it catches)
inline float orbFlicker(float ti) {
    if (ti < kOrbIn0) return 0.f;
    if (ti < 0.8f) return 0.35f;
    if (ti < 1.05f) return 0.f;
    if (ti < 1.17f) return 0.55f;
    if (ti < 1.45f) return 0.f;
    const float u = clampf((ti - 1.45f) / (kOrbIn1 - 1.45f), 0.f, 1.f);
    return 0.4f + 0.6f * u * u * (3.f - 2.f * u);
}
// the pixel faces' own activation runs on the old, shorter clock, after a longer dark
constexpr float kPixOrbIntro = 3.f, kPixOrbIn0 = 0.35f, kPixOrbHop0 = 1.72f, kPixOrbHop1 = 2.1f, kPixOrbCharge0 = 2.25f,
                kPixOrbSqueeze = 2.85f;
constexpr float kOrbEndR = 0.09f * 1.12f * 0.65f;  // its radius at the end of the squeeze (face units)
// Its first moments, from when the eyes have formed (boot only, hence everything offset by kBootF):
// wide-eyed, a slow first blink and a quicker one, a look one way and the other at the world, then at
// you, with a happy hop.
constexpr float kBootF = kBootPlan.intro + kSplitFormed;
constexpr SeqKey kBoot[] = {
    {0.00f, XP_POP, 12.f, ACT_LOOK, 0.f, 0.f},  // straight ahead, so the ball sits in the middle
    {0.00f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {kBootF + 0.20f, -1, 0.f, ACT_BLINK, 0.45f, 1.25f},        // too bright! squeezed shut, held...
    {kBootF + 0.75f, PET_EXPR_SLEEPY, 4.f, ACT_LOOK, 0.f, -0.08f},  // ...they open heavy
    {kBootF + 1.45f, -1, 0.f, ACT_BLINK, 0.f, 1.f},             // a quick blink...
    {kBootF + 1.60f, XP_POP, 2.2f, ACT_LEAN, 1.02f, 0.f},       // ...and wide awake
    {kBootF + 2.15f, PET_EXPR_CURIOUS, 1.1f, ACT_LOOK, -0.55f, 0.35f, 0.55f},  // up and round the edge of it,
    {kBootF + 2.15f, -1, 0.f, ACT_HEAD, -5.f, 0.f},
    {kBootF + 2.85f, -1, 0.f, ACT_LOOK, 0.f, 0.55f, 0.6f},
    {kBootF + 2.85f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {kBootF + 3.55f, -1, 0.f, ACT_LOOK, 0.55f, 0.32f, 0.6f},   // slowly: its whole round world
    {kBootF + 3.55f, -1, 0.f, ACT_HEAD, 5.f, 0.f},
    {kBootF + 4.35f, -1, 0.f, ACT_LOOK, 0.08f, -0.6f, 0.45f},  // and down at itself
    {kBootF + 4.35f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {kBootF + 4.35f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {kBootF + 5.10f, XP_NOTICE, 2.5f, ACT_LOOK, 0.f, 0.f, 0.22f},  // huh? you
    {kBootF + 5.70f, XP_PEER, 1.6f, ACT_LEAN, 1.05f, 0.f},      // leans in: is that...?
    {kBootF + 6.50f, XP_PLEASED, 1.6f, ACT_LEAN, 1.02f, 0.f},   // ...there you are
    {kBootF + 6.50f, -1, 0.f, ACT_HEAD, 4.f, 0.f},
    {kBootF + 6.50f, -1, 0.f, ACT_SOUND, (float)SND_BOOP, 0.f},
    {kBootF + 7.30f, -1, 0.f, ACT_BLINK, 0.1f, 1.35f},          // a slow, happy blink
    {kBootF + 8.10f, PET_EXPR_HAPPY, 0.8f, ACT_HOME, 0.f, 0.f},
    {kBootF + 8.70f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// The classic boot (pet_set_boot_style 1): on a white screen a black ball bounces round the glass,
// faster and faster, settles in the middle and swells to fill it. In the dark that's left, a white speck
// grows into a wobbling blob of slime (a pale rim round a white heart) and is pulled apart in two, the
// strands through its neck snapping one by one; the halves go to the eyes' places and close. buildClassic
// draws the ball, and the slime as one field (Goo) that compositeGoo renders. The eyes appear shut; then
// classicStep takes over: they open on a look, flick through a few more with sparkles like a slot
// machine, the last closes still flicking and settles on its own look, and it wakes (kClassicWake).
// The times below are seconds from power-on.
// the ball: done bouncing round and heading for the middle, starting to swell, and filling the glass
constexpr float kClassicHome = 2.7f, kClassicBounce = 3.2f, kClassicFill = 3.75f;
constexpr float kClassicDawn = 0.4f;          // the white glass fades up out of the dark: no flash at power-on or reset
constexpr uint32_t kClassicGlass = 0xF4F4F2u;
// The slime: in at kSlimeIn, full grown at kSlimeBig, a squeeze of anticipation, then pulled apart from
// kSlimeSplit, the strand thinning until it snaps at kSlimeApart. The halves become the eyes
// (classicHalves), their tails whipping back in.
constexpr float kSlimeIn = 4.05f, kSlimeBig = 5.6f, kSlimeSplit = 5.95f, kSlimeApart = 6.9f;
constexpr float kClassicIntro = kSlimeApart;  // the snap: from here on the halves are the eyes (revealStep)
constexpr float kClassicFormed = 0.75f;       // ...and this long after, they've finished becoming the eyes
constexpr RevealPlan kClassicPlan = {kClassicIntro, 0.f, 0.f, kSplitFormed};  // no cell split here: starts already formed
constexpr SeqKey kClassic[] = {
    {0.00f, XP_POP, 12.f, ACT_LOOK, 0.f, 0.f},
    {0.00f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {kClassicIntro + kClassicFormed + 0.05f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// The classic boot's wake-up: a stir, a little crunch, and pop! open, jiggling; a blink, a look one way
// and the other at the world, then at you, with a happy hop.
constexpr SeqKey kClassicWake[] = {
    {0.00f, PET_EXPR_SLEEPY, 1.6f, ACT_NONE, 0.f, 0.f},
    {0.42f, -1, 0.f, ACT_BOUNCE, -0.6f, 0.f},
    {0.56f, XP_POP, 2.6f, ACT_BOUNCE, 1.5f, 0.f},
    {0.56f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {0.62f, -1, 0.f, ACT_JELLY, 0.6f, -1.f},
    {1.05f, PET_EXPR_NEUTRAL, 1.5f, ACT_BLINK, 0.f, 1.f},
    {1.35f, PET_EXPR_CURIOUS, 1.6f, ACT_LOOK, -0.48f, 0.06f, 0.28f},
    {1.35f, -1, 0.f, ACT_HEAD, -5.f, 0.f},
    {2.00f, -1, 0.f, ACT_LOOK, 0.48f, -0.03f, 0.3f},
    {2.00f, -1, 0.f, ACT_HEAD, 5.f, 0.f},
    {2.65f, XP_DELIGHT, 2.f, ACT_LOOK, 0.f, 0.f, 0.2f},
    {2.65f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.75f, -1, 0.f, ACT_BOUNCE, 1.2f, 0.f},
    {2.75f, -1, 0.f, ACT_KICK, 0.f, 1.4f},
    {3.45f, PET_EXPR_HAPPY, 0.8f, ACT_HOME, 0.f, 0.f},
    {3.95f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kReveal[] = {
    {0.00f, XP_POP, 4.f, ACT_LOOK, 0.f, 0.f, 0.25f},  // new eyes: look straight ahead, so the two meet in the middle
    {0.00f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {rollSplitAt() + kSplitFormed, XP_DELIGHT, 2.f, ACT_BOUNCE, 0.9f, 0.f},  // new eyes!
    {rollSplitAt() + kSplitFormed + 0.9f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},
    {rollSplitAt() + kSplitFormed + 1.1f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Every later power-on (pet_play_poweron): in the dark a speck of light breathes, quicker and quicker,
// sucks in and pops (a flash, flat rings rushing out). It swells into a little Saturn, a planet with a
// ring swinging round it (the back half behind, the front half in front, a thin dark gap where it
// crosses). The ring snaps: its two ends gather into blobs, and those land as the eyes. A blink, and on
// with its day. The speck, the pop and the Saturn are flat shapes in buildUi (buildPowerOn); from the
// moment the ends have gathered, the blobs are the eyes (powerOnHalves).
constexpr float kPwrSpeck = 0.2f, kPwrPop = 1.05f, kPwrSnap = 2.15f, kPwrGathered = 2.57f;
constexpr float kPwrLand = 0.45f;                              // ...and the blobs have become the eyes, this long after
constexpr float kPwrRingR = 0.3176f, kPwrRingW = 0.03f;        // the ring's radius and width (face units)
constexpr float kPwrSpeckR = 0.0386f, kPwrPlanetR = 0.129f;    // the speck's and the planet's radius
constexpr RevealPlan kPowerPlan = {kPwrGathered, 0.f, 0.f, 0.f};
constexpr float kPwrF = kPwrGathered + kPwrLand;  // when the eyes are fully formed
constexpr SeqKey kPowerOn[] = {
    {0.00f, XP_POP, 12.f, ACT_LOOK, 0.f, 0.f},  // straight ahead: the eyes land where the ring's ends were
    {0.00f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {kPwrF + 0.06f, -1, 0.f, ACT_BLINK, 0.03f, 1.15f},  // a blink: here we are
    {kPwrF + 0.20f, PET_EXPR_NEUTRAL, 1.2f, ACT_NONE, 0.f, 0.f},
    {kPwrF + 0.55f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// The first boot (once in its life): the little Saturn, as at every power-on, and then it picks its eyes.
// Each pair it tries arrives in a blink; it looks itself over and has an opinion: meh (a shake of the
// head), hmm (a squint, a tilt), nearly (a flicker of a smile... no). Then a blink, a longer one, back
// into its own, and it knows: lit up, a glad hum, sparkles (more if they're rare), and it looks at you
// with a smile from below.
constexpr SeqKey kBootPick[] = {
    {0.00f, PET_EXPR_CURIOUS, 1.2f, ACT_LOOK, 0.f, 0.05f, 0.3f},  // here I am (a moment, before it starts)
    {0.60f, -1, 0.f, ACT_BLINK, 0.08f, 1.f},                        // try one...
    {0.79f, -1, 0.f, ACT_TRYON, 0.f, 0.f},
    {1.15f, PET_EXPR_CURIOUS, 1.4f, ACT_LOOK, 0.12f, -0.55f, 0.25f},  // (looking itself over)
    {1.75f, PET_EXPR_BORED, 1.6f, ACT_HEAD, -7.f, 0.f},             // meh: a shake of the head
    {1.87f, -1, 0.f, ACT_HEAD, 7.f, 0.f},
    {1.99f, -1, 0.f, ACT_HEAD, -4.f, 0.f},
    {2.11f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {2.45f, -1, 0.f, ACT_BLINK, 0.08f, 1.f},                        // another
    {2.64f, PET_EXPR_NEUTRAL, 3.f, ACT_TRYON, 0.f, 0.f},
    {2.95f, PET_EXPR_CURIOUS, 1.4f, ACT_LOOK, -0.3f, -0.5f, 0.25f},
    {3.45f, PET_EXPR_SUSPICIOUS, 1.3f, ACT_HEAD, 6.f, 0.f},         // hmm (a squint, a tilt)...
    {3.45f, -1, 0.f, ACT_LOOK, 0.25f, -0.45f, 0.4f},
    {4.05f, -1, 0.f, ACT_HEAD, 0.f, 0.f},                           // ...no
    {4.30f, -1, 0.f, ACT_BLINK, 0.08f, 1.f},                        // another
    {4.49f, PET_EXPR_NEUTRAL, 3.f, ACT_TRYON, 0.f, 0.f},
    {4.80f, PET_EXPR_CURIOUS, 1.4f, ACT_LOOK, 0.f, -0.55f, 0.25f},
    {5.25f, XP_PLEASED, 1.8f, ACT_NONE, 0.f, 0.f},                  // nearly (a flicker of a smile)...
    {5.65f, PET_EXPR_NEUTRAL, 1.6f, ACT_HEAD, -6.f, 0.f},           // ...no
    {5.77f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {5.89f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {6.25f, -1, 0.f, ACT_BLINK, 0.22f, 1.15f},                      // a longer blink: back into its own
    {6.50f, -1, 0.f, ACT_TRYON, 1.f, 0.f},
    {6.90f, PET_EXPR_CURIOUS, 1.2f, ACT_LOOK, 0.f, -0.55f, 0.3f},
    {7.50f, XP_DELIGHT, 2.5f, ACT_TRYON, 2.f, 0.f},                 // that's me!
    {7.50f, -1, 0.f, ACT_LEAN, 1.04f, 0.f},
    {7.50f, -1, 0.f, ACT_SOUND, (float)SND_MMHM, 0.f},
    {8.30f, XP_PLEASED, 1.5f, ACT_LOOK, 0.f, 0.f, 0.3f},            // and at you: a smile from below
    {8.30f, -1, 0.f, ACT_HEAD, 4.f, 0.f},
    {8.30f, -1, 0.f, ACT_LEAN, 1.02f, 0.f},
    {9.10f, -1, 0.f, ACT_BLINK, 0.1f, 1.35f},                       // a slow, happy blink
    {9.90f, PET_EXPR_HAPPY, 0.8f, ACT_HOME, 0.f, 0.f},
    {10.50f, -1, 0.f, ACT_END, 0.f, 0.f},
};

// The settings that make up its look: what a roll or a preset changes and what's sent to a friend.
// Motion, personality and senses stay its own.
bool isLookParam(int i) {
    const char* g = kParams[i].group;
    return !std::strcmp(g, "Layout") || !std::strcmp(g, "Shape") || !std::strcmp(g, "Color") ||
           !std::strcmp(g, "Pupil");
}

// The neck between two round blobs as one polygon, the way two drops of water pull apart: a curve from
// a's edge to b's along one side, and another back along the other (like a metaball's bridge). Centres
// a, b and radii ra, rb are in pixels. spread 0..1 is how wide the neck meets them; 0 is a thread.
// at(which, angle) returns the point on blob a's (0) or b's (1) outline in that direction, so the blobs
// needn't be perfect circles. Each curve gets n points; returns how many points it wrote, 0 when the
// blobs are too far apart, share a centre, or one sits inside the other.
template <typename At>
int blobNeck(V2 a, float ra, V2 b, float rb, float spread, V2* out, int n, At at) {
    const V2 ab = b - a;
    const float d = len(ab);
    if (d < 1e-3f || d <= std::fabs(ra - rb) || d > 1.8f * (ra + rb)) return 0;
    float u1 = 0.f, u2 = 0.f;
    if (d < ra + rb) {  // overlapping: the neck starts where the outlines cross
        u1 = std::acos(clampf((ra * ra + d * d - rb * rb) / (2.f * ra * d), -1.f, 1.f));
        u2 = std::acos(clampf((rb * rb + d * d - ra * ra) / (2.f * rb * d), -1.f, 1.f));
    }
    const float ang = std::atan2(ab.y, ab.x), most = std::acos(clampf((ra - rb) / d, -1.f, 1.f));
    const float a1 = ang + u1 + (most - u1) * spread, a2 = ang - u1 - (most - u1) * spread;
    const float a3 = ang + kPi - u2 - (kPi - u2 - most) * spread, a4 = ang - kPi + u2 + (kPi - u2 - most) * spread;
    const V2 p1 = at(0, a1), p2 = at(0, a2), p3 = at(1, a3), p4 = at(1, a4);
    const float h = std::min(spread * 2.4f, len(p1 - p3) / (ra + rb)) * std::min(1.f, 2.f * d / (ra + rb));
    auto dir = [](float t) { return V2{std::cos(t), std::sin(t)}; };
    const V2 h1 = p1 + dir(a1 - 0.5f * kPi) * (ra * h), h2 = p2 + dir(a2 + 0.5f * kPi) * (ra * h);
    const V2 h3 = p3 + dir(a3 + 0.5f * kPi) * (rb * h), h4 = p4 + dir(a4 - 0.5f * kPi) * (rb * h);
    auto bez = [](V2 p, V2 c1, V2 c2, V2 q, float t) {
        const float s = 1.f - t;
        return p * (s * s * s) + c1 * (3.f * s * s * t) + c2 * (3.f * s * t * t) + q * (t * t * t);
    };
    int k = 0;  // no points across each blob: that part of the outline is inside the blob anyway
    for (int i = 0; i < n; i++) out[k++] = bez(p1, h1, h3, p3, (float)i / (float)(n - 1));
    for (int i = 0; i < n; i++) out[k++] = bez(p4, h4, h2, p2, (float)i / (float)(n - 1));
    return k;
}

float easeOutBack(float u) {
    u = clampf(u, 0.f, 1.f) - 1.f;
    return 1.f + 2.7f * u * u * u + 1.7f * u * u;
}
// The timer's up! A frantic hop, stretched up and squashed down with the eyes out of step, looking about.
// It loops until you stop it.
constexpr SeqKey kAlarm[] = {
    {0.00f, XP_POP, 4.f, ACT_BOUNCE, 1.4f, 0.f},  // up! stretched tall...
    {0.00f, -1, 0.f, ACT_KICK, 0.f, 3.5f},
    {0.00f, -1, 0.f, ACT_LOOK, 0.5f, 0.1f},
    {0.00f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {0.22f, -1, 0.f, ACT_BOUNCE, -1.4f, 0.f},     // ...and down, squashed
    {0.30f, -1, 0.f, ACT_LOOK, -0.5f, 0.1f},
    {0.30f, -1, 0.f, ACT_JELLY, 0.6f, -1.f},
    {0.52f, -1, 0.f, ACT_BOUNCE, 1.f, 0.f},       // hopping about, the eyes out of step
    {0.60f, -1, 0.f, ACT_LOOK, 0.4f, 0.2f},
    {0.60f, -1, 0.f, ACT_KICK, 0.f, 3.f},
    {0.60f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},
    {0.82f, -1, 0.f, ACT_BOUNCE, -1.f, 0.f},
    {0.90f, -1, 0.f, ACT_LOOK, -0.4f, 0.15f},
    {0.90f, -1, 0.f, ACT_JELLY, 0.5f, -1.f},
    {1.12f, -1, 0.f, ACT_BOUNCE, 1.2f, 0.f},
    {1.20f, -1, 0.f, ACT_KICK, 0.f, 3.5f},
    {1.42f, -1, 0.f, ACT_BOUNCE, -1.4f, 0.f},
    {1.50f, -1, 0.f, ACT_LOOK, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
#define SEQ_N(keys) ((int)(sizeof(keys) / sizeof(keys[0])))
// Keys fire in array order as the clock passes them, so a key timed earlier than the one before it
// would just wait for that one. These checks catch a mistyped time at compile time; give any new
// sequence a line here.
template <int N>
constexpr bool seqSorted(const SeqKey (&k)[N]) {
    for (int i = 1; i < N; i++)
        if (k[i].at < k[i - 1].at) return false;
    return true;
}
static_assert(seqSorted(kWake), "kWake: keys out of order");
static_assert(seqSorted(kFireworks), "kFireworks: keys out of order");
static_assert(seqSorted(kFriendCarrier), "kFriendCarrier: keys out of order");
static_assert(seqSorted(kPokeGasp) && seqSorted(kPokeBright) && seqSorted(kPokeTeehee) && seqSorted(kCharge),
              "a poke's keys are out of order");
static_assert(seqSorted(kFallAsleep), "kFallAsleep: keys out of order");
static_assert(seqSorted(kBattFull) && seqSorted(kBattOk) && seqSorted(kBattLow) && seqSorted(kBattEmpty) &&
                  seqSorted(kBattCharge) && seqSorted(kBattFull2) && seqSorted(kBattOk2) && seqSorted(kBattLow2) &&
                  seqSorted(kBattEmpty2) && seqSorted(kBattCharge2) && seqSorted(kChargeSip) && seqSorted(kChargeJolt) &&
                  seqSorted(kChargeHum),
              "a battery reaction's keys are out of order");
static_assert(seqSorted(kBitLookAround), "kBitLookAround: keys out of order");
static_assert(seqSorted(kBitDoubleTake), "kBitDoubleTake: keys out of order");
static_assert(seqSorted(kBitPeer), "kBitPeer: keys out of order");
static_assert(seqSorted(kBitNotice), "kBitNotice: keys out of order");
static_assert(seqSorted(kBitHum), "kBitHum: keys out of order");
static_assert(seqSorted(kBitEyeRoll), "kBitEyeRoll: keys out of order");
static_assert(seqSorted(kBitSigh), "kBitSigh: keys out of order");
static_assert(seqSorted(kBitDaydream), "kBitDaydream: keys out of order");
static_assert(seqSorted(kBitSneeze), "kBitSneeze: keys out of order");
static_assert(seqSorted(kBitHiccups), "kBitHiccups: keys out of order");
static_assert(seqSorted(kBitCrossEyed), "kBitCrossEyed: keys out of order");
static_assert(seqSorted(kBitWink), "kBitWink: keys out of order");
static_assert(seqSorted(kBitSlowBlink), "kBitSlowBlink: keys out of order");
static_assert(seqSorted(kBitFly), "kBitFly: keys out of order");
static_assert(seqSorted(kBitThink), "kBitThink: keys out of order");
static_assert(seqSorted(kBitShy), "kBitShy: keys out of order");
static_assert(seqSorted(kBitSlide), "kBitSlide: keys out of order");
static_assert(seqSorted(kBitPeekUp), "kBitPeekUp: keys out of order");
static_assert(seqSorted(kBitPeekDown), "kBitPeekDown: keys out of order");
static_assert(seqSorted(kTossFun), "kTossFun: keys out of order");
static_assert(seqSorted(kTossScared), "kTossScared: keys out of order");
static_assert(seqSorted(kLove), "kLove: keys out of order");
static_assert(seqSorted(kPoke), "kPoke: keys out of order");
static_assert(seqSorted(kPokeNose), "kPokeNose: keys out of order");
static_assert(seqSorted(kPokeEye), "kPokeEye: keys out of order");
static_assert(seqSorted(kPokeHey), "kPokeHey: keys out of order");
static_assert(seqSorted(kPokeMad), "kPokeMad: keys out of order");
static_assert(seqSorted(kGiggle), "kGiggle: keys out of order");
static_assert(seqSorted(kFlick), "kFlick: keys out of order");
static_assert(seqSorted(kPetAfter), "kPetAfter: keys out of order");
static_assert(seqSorted(kGreetWiggle), "kGreetWiggle: keys out of order");
static_assert(seqSorted(kGreetReunion), "kGreetReunion: keys out of order");
static_assert(seqSorted(kGreetShy), "kGreetShy: keys out of order");
static_assert(seqSorted(kGreetGlance), "kGreetGlance: keys out of order");
static_assert(seqSorted(kGreetSulk), "kGreetSulk: keys out of order");
static_assert(seqSorted(kGotIt), "kGotIt: keys out of order");
static_assert(seqSorted(kHuh), "kHuh: keys out of order");
static_assert(seqSorted(kNope), "kNope: keys out of order");
static_assert(seqSorted(kCelebrate), "kCelebrate: keys out of order");
static_assert(seqSorted(kBoot), "kBoot: keys out of order");
static_assert(seqSorted(kClassic), "kClassic: keys out of order");
static_assert(seqSorted(kClassicWake), "kClassicWake: keys out of order");
static_assert(seqSorted(kReveal), "kReveal: keys out of order");
static_assert(seqSorted(kPowerOn), "kPowerOn: keys out of order");
static_assert(seqSorted(kAlarm), "kAlarm: keys out of order");

// ---- idle bits: the little stories
// It notices something, reacts, then has a feeling about it. Which one it picks, and how often, is set
// in kBits further down (weights, the moods each suits, follow-ups); the earlier, shorter bits are in
// the first part of this file. All of them play mirrored at random.
//
// Bug on the glass: a speck, low down; it crawls closer, flies at it (a flinch), and it giggles at itself.
constexpr SeqKey kBitBug[] = {
    {0.00f, XP_NOTICE, 1.6f, ACT_LOOK, 0.45f, -0.35f, 0.35f},  // a speck...
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},
    {0.30f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},                     // one eye stretches, like a raised brow
    {0.70f, XP_PEER, 1.f, ACT_LEAN, 1.06f, 0.f},                // leans in to look
    {0.80f, -1, 0.f, ACT_LOOK, 0.3f, -0.3f, 0.8f},              // it crawls...
    {1.60f, -1, 0.f, ACT_LOOK, 0.12f, -0.38f, 0.7f},
    {1.75f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {2.30f, -1, 0.f, ACT_LOOK, -0.05f, -0.25f, 0.5f},           // ...closer...
    {2.80f, -1, 0.f, ACT_LOOK, 0.f, -0.05f, 0.18f},             // ...it flies at it!
    {2.95f, XP_FLINCH, 2.5f, ACT_KICK, 0.f, 1.6f},
    {2.95f, -1, 0.f, ACT_BOUNCE, -0.8f, 0.f},
    {2.95f, -1, 0.f, ACT_LEAN, 0.93f, 0.f},
    {3.00f, -1, 0.f, ACT_BUZZ, 0.5f, 0.04f},
    {3.35f, XP_GASP, 2.f, ACT_LOOK, -0.6f, 0.5f, 0.3f},         // where'd it go?
    {3.70f, -1, 0.f, ACT_LOOK, 0.55f, 0.45f, 0.35f},
    {4.20f, XP_GIDDY, 1.4f, ACT_HOME, 0.f, 0.f},                // phew: a giggle at itself
    {4.20f, -1, 0.f, ACT_SHIVER, 0.7f, 0.35f},
    {4.95f, PET_EXPR_NEUTRAL, 1.f, ACT_BLINK, 0.f, 1.f},
    {5.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A shooting star: gazing up, something bright streaks across, a gasp, a quick wish (eyes squeezed
// shut), and a happy little bounce.
constexpr SeqKey kBitStar[] = {
    {0.00f, XP_DREAMY, 0.8f, ACT_LOOK, -0.2f, 0.55f, 1.f},
    {1.20f, XP_NOTICE, 2.f, ACT_LOOK, -0.65f, 0.6f, 0.15f},     // oh!
    {1.20f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},
    {1.35f, -1, 0.f, ACT_LOOK, 0.7f, 0.35f, 0.9f},              // it streaks across...
    {2.25f, XP_GASP, 2.f, ACT_SPARKLE, 3.f, 0.07f},             // ...and it's gone
    {2.25f, -1, 0.f, ACT_JELLY, 0.6f, 0.f},
    {2.75f, XP_WISH, 1.2f, ACT_LOOK, 0.1f, 0.35f, 0.6f},        // quick, a wish
    {2.75f, -1, 0.f, ACT_BOUNCE, -0.4f, 0.f},
    {3.00f, -1, 0.f, ACT_SHIVER, 1.2f, 0.3f},
    {4.40f, XP_CONTENT, 0.9f, ACT_HOME, 0.f, 0.f},              // there
    {4.40f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {4.50f, -1, 0.f, ACT_BLINK, 0.2f, 1.4f},
    {5.30f, PET_EXPR_NEUTRAL, 0.8f, ACT_NONE, 0.f, 0.f},
    {6.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A moon going round: it follows something all the way round the screen (like Saturn's moons),
// gets a bit dizzy, and is rather pleased with itself.
constexpr SeqKey kBitOrbit[] = {
    {0.00f, XP_NOTICE, 1.4f, ACT_EYES, 0.9f, 0.f, 0.3f},        // something off to the side...
    {0.40f, PET_EXPR_CURIOUS, 1.f, ACT_ARC, 0.f, 360.f, 2.6f},  // ...goes all the way round
    {1.05f, -1, 0.f, ACT_HEAD, 8.f, 0.f},                       // the head leans with it
    {1.70f, -1, 0.f, ACT_HEAD, -8.f, 0.f},
    {2.35f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {3.05f, PET_EXPR_DIZZY, 1.2f, ACT_EYES, 0.f, 0.f, 0.3f},    // whoa
    {3.05f, -1, 0.f, ACT_HEAD, -5.f, 0.f},
    {3.40f, -1, 0.f, ACT_HEAD, 5.f, 0.f},
    {3.75f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {4.05f, PET_EXPR_PROUD, 1.2f, ACT_KICK, 0.f, 1.2f},         // ...did it
    {4.05f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {4.30f, -1, 0.f, ACT_GLINT, 1.f, 0.08f},
    {5.20f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {5.30f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {6.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Dozes off and catches itself: the lids sink, the head drops, it jolts awake, checks nobody saw, and
// gives a sheepish little smile.
constexpr SeqKey kBitDoze[] = {
    {0.00f, XP_DROOP, 0.5f, ACT_NONE, 0.f, 0.f},
    {0.80f, XP_DROWSY, 0.4f, ACT_KICK, 0.f, -0.5f},             // the lids sink...
    {1.80f, XP_NOD, 0.5f, ACT_KICK, 0.f, -1.f},                 // ...the head drops...
    {2.60f, XP_POP, 3.f, ACT_KICK, 0.f, 2.4f},                  // ...whoops, awake!
    {2.60f, -1, 0.f, ACT_BOUNCE, 1.2f, 0.f},
    {2.60f, -1, 0.f, ACT_BUZZ, 0.4f, 0.04f},
    {2.95f, XP_NOTICE, 1.6f, ACT_LOOK, 0.6f, 0.05f, 0.25f},     // did anyone see?
    {3.55f, -1, 0.f, ACT_LOOK, -0.6f, 0.05f, 0.35f},
    {4.20f, XP_CONTENT, 1.f, ACT_LOOK, 0.15f, -0.3f, 0.4f},     // a sheepish smile
    {4.20f, -1, 0.f, ACT_BLINK, 0.1f, 1.2f},
    {5.40f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {5.50f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {6.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Practising faces: smug, a gasp, a grr, a pout... and it can't keep it up: giggles.
constexpr SeqKey kBitFaces[] = {
    {0.00f, XP_SMUG, 1.8f, ACT_BOUNCE, 0.4f, 0.f},
    {0.00f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {0.75f, XP_GASP, 2.2f, ACT_BOUNCE, 0.9f, 0.f},
    {0.75f, -1, 0.f, ACT_HEAD, 4.f, 0.f},
    {1.50f, PET_EXPR_ANGRY, 1.8f, ACT_BOUNCE, -0.6f, 0.f},
    {1.50f, -1, 0.f, ACT_HEAD, -3.f, 0.04f},
    {1.50f, -1, 0.f, ACT_SHIVER, 0.4f, 0.3f},
    {2.25f, PET_EXPR_POUTY, 1.6f, ACT_HEAD, 6.f, 0.f},
    {2.25f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},
    {3.00f, XP_GIDDY, 1.6f, ACT_HEAD, 0.f, 0.f},                // pfff
    {3.00f, -1, 0.f, ACT_SHIVER, 0.9f, 0.4f},
    {3.00f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},
    {4.20f, PET_EXPR_HAPPY, 1.f, ACT_HOME, 0.f, 0.f},
    {4.30f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {5.20f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {5.80f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Hears something: freezes wide-eyed, a slow suspicious lean toward it, listening hard; nothing there.
// A shrug.
constexpr SeqKey kBitHear[] = {
    {0.00f, XP_NOTICE, 2.4f, ACT_LOOK, 0.75f, 0.1f, 0.18f},     // what was that?
    {0.00f, -1, 0.f, ACT_BOUNCE, 0.7f, 0.f},
    {0.05f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {0.70f, XP_PEER, 0.6f, ACT_LEAN, 1.06f, 0.f},               // ...a slow lean
    {0.70f, -1, 0.f, ACT_HEAD, -8.f, 0.06f},
    {1.90f, -1, 0.f, ACT_EYES, 0.08f, 0.f, 0.12f},              // listening hard
    {2.40f, -1, 0.f, ACT_EYES, -0.06f, 0.02f, 0.12f},
    {2.90f, XP_NOTICE, 1.6f, ACT_LOOK, 0.85f, 0.2f, 0.2f},      // there? ...nothing
    {3.60f, PET_EXPR_SUSPICIOUS, 0.9f, ACT_LOOK, 0.3f, 0.f, 0.6f},
    {3.60f, -1, 0.f, ACT_LEAN, 1.f, 0.f},
    {4.40f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},         // a shrug
    {4.40f, -1, 0.f, ACT_KICK, 0.f, 1.f},
    {4.55f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {4.60f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {5.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// An itch: one eye twitches, scrunches, wobbles it away; ahh.
constexpr SeqKey kBitItch[] = {
    {0.00f, -1, 0.f, ACT_JELLY, -0.4f, 1.f},
    {0.30f, -1, 0.f, ACT_JELLY, -0.5f, 1.f},
    {0.55f, XP_FLINCH, 1.6f, ACT_HEAD, 7.f, 0.f},               // itchy!
    {0.70f, -1, 0.f, ACT_SHIVER, 0.7f, 0.4f},
    {0.75f, -1, 0.f, ACT_JELLY, -0.7f, 1.f},
    {1.05f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {1.35f, -1, 0.f, ACT_JELLY, -0.7f, 1.f},
    {1.65f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {2.00f, XP_CONTENT, 0.9f, ACT_HEAD, 0.f, 0.f},              // ahh, better
    {2.00f, -1, 0.f, ACT_BOUNCE, 0.5f, 0.f},
    {2.15f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {3.20f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {3.90f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A giggle fit: a funny thought, and it's off, shaking with it.
constexpr SeqKey kBitGiggle[] = {
    {0.00f, XP_MISCHIEF, 1.4f, ACT_EYES, 0.3f, -0.1f, 0.3f},    // a thought...
    {0.70f, XP_GIDDY, 1.8f, ACT_BOUNCE, 0.6f, 0.f},             // ...pfff
    {0.70f, -1, 0.f, ACT_SHIVER, 1.6f, 0.45f},
    {0.70f, -1, 0.f, ACT_BUZZ, 0.3f, 0.03f},
    {0.95f, -1, 0.f, ACT_KICK, 0.f, 0.8f},
    {1.25f, -1, 0.f, ACT_KICK, 0.f, -0.8f},
    {1.55f, -1, 0.f, ACT_KICK, 0.f, 0.8f},
    {1.85f, -1, 0.f, ACT_KICK, 0.f, -0.8f},
    {2.30f, -1, 0.f, ACT_HEAD, 7.f, 0.f},
    {2.30f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},
    {2.70f, PET_EXPR_HAPPY, 1.f, ACT_HOME, 0.f, 0.f},
    {2.80f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.3f},
    {3.40f, -1, 0.f, ACT_BLINK, 0.1f, 1.f},
    {3.90f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {4.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A grumble: a glare one way, then the other, a hmph, and it flops down heavy-lidded.
constexpr SeqKey kBitGrumble[] = {
    {0.00f, XP_SULK, 1.2f, ACT_LOOK, 0.6f, -0.05f, 0.4f},
    {0.00f, -1, 0.f, ACT_BOUNCE, -0.3f, 0.f},
    {1.10f, PET_EXPR_ANNOYED, 1.2f, ACT_LOOK, -0.6f, -0.05f, 0.45f},
    {1.10f, -1, 0.f, ACT_BLINK, 0.f, 1.2f},
    {2.30f, -1, 0.f, ACT_KICK, 0.f, 1.2f},                      // hmph
    {2.45f, XP_SULK, 1.f, ACT_BOUNCE, -0.9f, 0.f},              // flops down
    {2.45f, -1, 0.f, ACT_KICK, 0.f, -2.f},
    {2.45f, -1, 0.f, ACT_LOOK, 0.15f, -0.35f, 0.5f},
    {3.80f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {3.90f, -1, 0.f, ACT_BLINK, 0.2f, 1.4f},
    {5.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A big stretch: a crouch, a long trembly stretch up, and a happy wiggle.
constexpr SeqKey kBitStretch[] = {
    {0.00f, XP_CONTENT, 1.f, ACT_BOUNCE, -0.7f, 0.f},
    {0.35f, XP_STRETCH, 0.6f, ACT_BOUNCE, 1.2f, 0.f},
    {0.35f, -1, 0.f, ACT_LOOK, 0.f, 0.35f, 0.8f},
    {1.10f, -1, 0.f, ACT_SHIVER, 0.9f, 0.45f},
    {2.10f, -1, 0.f, ACT_BOUNCE, -0.6f, 0.f},
    {2.20f, XP_BEAM, 1.2f, ACT_HOME, 0.f, 0.f},
    {2.30f, -1, 0.f, ACT_HEAD, 6.f, 0.f},
    {2.60f, -1, 0.f, ACT_HEAD, -6.f, 0.f},
    {2.90f, -1, 0.f, ACT_HEAD, 4.f, 0.f},
    {3.20f, -1, 0.f, ACT_HEAD, 0.f, 0.f},
    {3.30f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {4.30f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {5.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Ahem: left alone a good while, it tries to get your attention (looks right at you, boing boing, a
// hopeful tilt, hello?), and when nothing happens it pouts. Touch it now and it's overjoyed.
constexpr SeqKey kBitAhem[] = {
    {0.00f, XP_NOTICE, 1.6f, ACT_LOOK, 0.f, -0.02f, 0.35f},
    {0.40f, -1, 0.f, ACT_BOUNCE, 0.7f, 0.f},
    {0.45f, -1, 0.f, ACT_KICK, 0.f, 1.4f},
    {0.90f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},
    {0.95f, -1, 0.f, ACT_KICK, 0.f, 1.2f},
    {1.40f, XP_PUPPY, 1.4f, ACT_HEAD, 9.f, 0.f},                // hey?
    {1.40f, -1, 0.f, ACT_JELLY, 0.6f, 1.f},
    {2.60f, -1, 0.f, ACT_HEAD, -9.f, 0.f},                      // ...hello?
    {2.60f, -1, 0.f, ACT_BLINK, 0.f, 1.f},
    {3.80f, PET_EXPR_POUTY, 0.9f, ACT_HEAD, 0.f, 0.f},          // nothing: a pout
    {3.80f, -1, 0.f, ACT_BOUNCE, -0.5f, 0.f},
    {3.80f, -1, 0.f, ACT_KICK, 0.f, -1.2f},
    {4.20f, -1, 0.f, ACT_LOOK, 0.4f, -0.3f, 0.6f},
    {5.40f, PET_EXPR_NEUTRAL, 0.8f, ACT_HOME, 0.f, 0.f},
    {5.50f, -1, 0.f, ACT_BLINK, 0.2f, 1.3f},
    {6.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// A proud moment: chin up, a pleased half-lidded smile, a twinkle, a slow satisfied blink.
constexpr SeqKey kBitProud[] = {
    {0.00f, XP_NOTICE, 1.2f, ACT_EYES, 0.f, 0.1f, 0.3f},
    {0.35f, PET_EXPR_PROUD, 1.2f, ACT_KICK, 0.f, 1.4f},
    {0.35f, -1, 0.f, ACT_BOUNCE, 0.6f, 0.f},
    {0.50f, -1, 0.f, ACT_HEAD, -5.f, 0.04f},
    {0.80f, -1, 0.f, ACT_GLINT, 1.f, 0.09f},
    {2.30f, -1, 0.f, ACT_BLINK, 0.25f, 1.3f},
    {3.20f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {4.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Who he is (HEX_PERSONA.md) in four little stories:
// Did you see? After showing off (a proud moment, a trick), his pupils snap to you, then his signature:
// pleased with himself, one slow squint, chin up. (Only ever after something he's proud of.)
constexpr SeqKey kBitSeeThat[] = {
    {0.00f, XP_NOTICE, 2.2f, ACT_LOOK, 0.f, 0.04f, 0.12f},  // (pupils first: the look snaps over to you)
    {0.32f, XP_PLEASED, 1.8f, ACT_HEAD, -4.f, 0.f},          // chin up a little
    {0.70f, XP_PLEASED_SQ, 0.8f, ACT_NONE, 0.f, 0.f},        // one slow, pleased squint...
    {1.45f, XP_PLEASED, 0.8f, ACT_NONE, 0.f, 0.f},           // ...and easing back
    {1.90f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Saw that? After something a little silly (a sneeze, hiccups): a check on you, caught, a sheepish duck
// away, then on with things as if nothing happened.
constexpr SeqKey kBitSawThat[] = {
    {0.00f, XP_NOTICE, 2.f, ACT_LOOK, 0.f, 0.02f, 0.12f},   // did you see that?
    {0.70f, XP_CONTENT, 1.4f, ACT_EYES, -0.5f, -0.32f, 0.08f},  // ...oh. (a sheepish look away)
    {0.70f, -1, 0.f, ACT_KICK, -1.2f, -0.6f},
    {0.70f, -1, 0.f, ACT_LEAN, 0.97f, 0.f},
    {1.60f, PET_EXPR_NEUTRAL, 1.f, ACT_HOME, 0.f, 0.f},     // (nothing happened)
    {1.70f, -1, 0.f, ACT_GLANCE, 1.f, 0.f},
    {2.60f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Stargazing: in the evening, now and then, he looks up past the top of the screen and holds it, as if he's
// homesick for the sky; a slow blink, and back.
constexpr SeqKey kBitStargaze[] = {
    {0.00f, XP_NOTICE, 0.7f, ACT_LOOK, 0.12f, 0.72f, 1.3f},
    {1.10f, XP_DREAMY, 0.6f, ACT_EYES, 0.06f, 0.1f, 1.6f},
    {3.10f, -1, 0.f, ACT_BLINK, 0.35f, 1.7f},
    {3.90f, -1, 0.f, ACT_EYES, -0.08f, 0.06f, 1.2f},
    {4.80f, XP_SIGH, 0.7f, ACT_HOME, 0.f, 0.f},
    {5.80f, PET_EXPR_NEUTRAL, 0.8f, ACT_NONE, 0.f, 0.f},
    {6.30f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Pfft, anyway: a big feeling over (cross, scared, sad), he blinks it away mid-face, gives his head a quick
// little shake, and he's nosy again.
constexpr SeqKey kBitShakeOff[] = {
    {0.00f, -1, 0.f, ACT_BLINK, 0.04f, 0.8f},
    {0.10f, PET_EXPR_NEUTRAL, 3.f, ACT_NONE, 0.f, 0.f},     // (the swap, behind the blink)
    {0.34f, -1, 0.f, ACT_KICK, 1.8f, 0.f},                  // a quick shake...
    {0.46f, -1, 0.f, ACT_KICK, -2.4f, 0.f},
    {0.58f, -1, 0.f, ACT_KICK, 1.2f, 0.f},
    {0.95f, XP_NOTICE, 1.5f, ACT_LOOK, 0.5f, 0.12f, 0.15f},  // ...anyway: what's over there?
    {1.90f, PET_EXPR_NEUTRAL, 0.9f, ACT_HOME, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
// Mood turns: how it slips into a new mood (the others use an idle bit: a sigh, a daydream...).
constexpr SeqKey kTurnPerk[] = {  // brightening up
    {0.00f, XP_POP, 1.6f, ACT_BOUNCE, 0.9f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, 0.f, 1.4f},
    {0.10f, -1, 0.f, ACT_JELLY, 0.5f, 1.f},
    {0.16f, -1, 0.f, ACT_JELLY, 0.5f, -1.f},
    {0.60f, XP_CONTENT, 1.f, ACT_BLINK, 0.f, 1.f},
    {1.50f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {2.00f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kTurnMischief[] = {  // up to something
    {0.00f, XP_MISCHIEF, 1.4f, ACT_EYES, 0.4f, 0.f, 0.25f},
    {0.10f, -1, 0.f, ACT_BOUNCE, 0.4f, 0.f},
    {0.30f, -1, 0.f, ACT_GLINT, 1.f, 0.07f},
    {1.30f, -1, 0.f, ACT_EYES, 0.f, 0.f, 0.3f},
    {1.60f, PET_EXPR_NEUTRAL, 0.9f, ACT_NONE, 0.f, 0.f},
    {2.20f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kTurnYawn[] = {  // getting sleepy
    {0.00f, XP_INHALE, 0.8f, ACT_KICK, 0.f, 0.8f},
    {0.70f, XP_YAWN, 0.7f, ACT_SHIVER, 0.8f, 0.3f},
    {1.90f, XP_DROOP, 0.7f, ACT_KICK, 0.f, -0.8f},
    {2.00f, -1, 0.f, ACT_BLINK, 0.3f, 1.6f},
    {3.00f, PET_EXPR_NEUTRAL, 0.7f, ACT_NONE, 0.f, 0.f},
    {3.50f, -1, 0.f, ACT_END, 0.f, 0.f},
};
constexpr SeqKey kTurnHarrumph[] = {  // getting grumpy
    {0.00f, XP_SULK, 1.4f, ACT_BOUNCE, -0.8f, 0.f},
    {0.00f, -1, 0.f, ACT_KICK, 0.f, -1.6f},
    {0.10f, -1, 0.f, ACT_SHIVER, 0.3f, 0.25f},
    {0.90f, -1, 0.f, ACT_BLINK, 0.15f, 1.3f},
    {1.80f, PET_EXPR_NEUTRAL, 0.8f, ACT_NONE, 0.f, 0.f},
    {2.40f, -1, 0.f, ACT_END, 0.f, 0.f},
};
static_assert(seqSorted(kBitBug) && seqSorted(kBitStar) && seqSorted(kBitOrbit) && seqSorted(kBitDoze) &&
                  seqSorted(kBitFaces) && seqSorted(kBitHear) && seqSorted(kBitItch) && seqSorted(kBitGiggle) &&
                  seqSorted(kBitGrumble) && seqSorted(kBitStretch) && seqSorted(kBitAhem) && seqSorted(kBitProud) &&
                  seqSorted(kTurnPerk) && seqSorted(kTurnMischief) && seqSorted(kTurnYawn) && seqSorted(kTurnHarrumph),
              "a story's keys are out of order");

// ---- idle moods
// Its mood of the moment when left to itself (pet_idle_mood_name reports it). It drifts every minute
// or so, nudged by what's been going on (see moodStep). The tables after this are all indexed by
// IdleMood, so a new mood needs a row in each, and the M_ bits say which idle bits suit which moods.
enum IdleMood { IM_CHEERFUL, IM_PLAYFUL, IM_CURIOUS, IM_CONTENT, IM_DREAMY, IM_BORED, IM_SLEEPY, IM_GRUMPY, IM_LONELY, IM_COUNT };
const char* const kIdleMoodNames[IM_COUNT] = {"Cheerful", "Playful", "Curious", "Content", "Dreamy",
                                              "Bored",    "Sleepy",  "Grumpy",  "Lonely"};
constexpr uint16_t moodBit(int m) { return (uint16_t)(1u << m); }
constexpr uint16_t M_CHEERFUL = moodBit(IM_CHEERFUL), M_PLAYFUL = moodBit(IM_PLAYFUL), M_CURIOUS = moodBit(IM_CURIOUS),
                   M_CONTENT = moodBit(IM_CONTENT), M_DREAMY = moodBit(IM_DREAMY), M_BORED = moodBit(IM_BORED),
                   M_SLEEPY = moodBit(IM_SLEEPY), M_GRUMPY = moodBit(IM_GRUMPY), M_LONELY = moodBit(IM_LONELY);
// How a mood shows when it's just sitting there:
//   pose, amt / pose2, amt2: its resting face, two poses blended in at these amounts
//   glance: what it makes of whatever it looks at. Multipliers on the odds of each GL_* reaction, in
//           order plain, curious, scrutiny, delight, bored, think (1 = no change)
//   blink, blinkSlow: multipliers on the time between blinks and on how slow each blink is
//   beatEvery: roughly how often (s) it does a little something in between, a face that comes and goes
//   energy: how big it moves during those beats (1 = normal)
// These are the easiest numbers to play with if a mood feels too busy or too flat.
struct MoodLook {
    int pose;
    float amt;
    int pose2;
    float amt2;
    float glance[6];
    float blink, blinkSlow, beatEvery, energy;
};
const MoodLook kMoodLook[IM_COUNT] = {  // in IdleMood order
    {XP_M_CHEERFUL, 1.f, XP_BEAM, 0.1f, {1.f, 1.f, 0.8f, 2.5f, 0.4f, 1.f}, 1.f, 1.f, 3.5f, 1.15f},            // cheerful
    {XP_M_PLAYFUL, 1.f, XP_M_PLAYFUL, 0.f, {1.f, 1.5f, 0.8f, 1.8f, 0.3f, 0.7f}, 1.1f, 1.f, 3.f, 1.25f},       // playful
    {XP_M_CURIOUS, 1.f, XP_M_CURIOUS, 0.f, {0.8f, 2.5f, 1.8f, 1.f, 0.3f, 0.8f}, 0.9f, 1.f, 4.f, 1.1f},        // curious
    {XP_M_CONTENT, 1.f, XP_M_CONTENT, 0.f, {1.2f, 0.7f, 0.5f, 1.5f, 0.5f, 1.f}, 0.8f, 1.3f, 6.f, 0.8f},       // content
    {XP_M_DREAMY, 1.f, XP_M_DREAMY, 0.f, {1.f, 0.5f, 0.4f, 1.f, 0.5f, 3.f}, 0.8f, 1.4f, 6.5f, 0.75f},        // dreamy
    {XP_M_BORED, 1.f, XP_M_BORED, 0.f, {1.f, 0.4f, 0.4f, 0.4f, 3.f, 1.f}, 0.9f, 1.5f, 4.5f, 0.8f},           // bored
    {XP_M_SLEEPY, 1.f, XP_M_SLEEPY, 0.f, {1.f, 0.4f, 0.3f, 0.5f, 2.f, 1.5f}, 1.1f, 1.7f, 7.f, 0.65f},        // sleepy
    {XP_M_GRUMPY, 1.f, XP_M_GRUMPY, 0.f, {1.f, 0.5f, 1.8f, 0.3f, 2.f, 0.6f}, 0.6f, 1.3f, 4.5f, 1.f},         // grumpy
    {XP_M_LONELY, 1.f, XP_M_LONELY, 0.f, {1.f, 0.5f, 0.4f, 0.4f, 1.5f, 1.5f}, 0.8f, 1.4f, 5.f, 0.8f},        // lonely
};
// The mood's look over a quiet story: held for a minute or two, a mood shows on his resting face, and it
// stays on through the stories that are just looking about (looking around, a glance, humming, a
// daydream); the ones with a face of their own (a sneeze, hiccups, a reaction) play as they are. Each
// value is a floor the face is lifted to (lids, flat top, pointed corners), never added on top of a face
// that already has more; the pupils are scaled.
struct MoodTint {
    float lidB, lidT, lidAng, flatT, point, pupil;
};
const MoodTint kMoodTint[IM_COUNT] = {
    {0.34f, 0.f, 0.f, 0.f, 0.15f, 1.f},       // cheerful: jolly, the crisp lower lid up
    {0.22f, 0.f, 0.f, 0.f, 0.3f, 1.05f},      // playful: a sly lower lid, pointed corners
    {0.f, 0.f, 0.f, 0.f, 0.f, 1.12f},         // curious: big pupils
    {0.3f, 0.f, 0.f, 0.f, 0.f, 1.f},          // content: soft, the lower lid up
    {0.24f, 0.f, 0.f, 0.f, 0.f, 1.08f},      // dreamy: soft, smiling from below, never heavy (that read as sad)
    {0.f, 0.32f, 0.f, 0.35f, 0.f, 0.95f},     // bored: flat, heavy tops
    {0.f, 0.4f, 0.f, 0.2f, 0.f, 1.f},         // sleepy: lids low
    {0.f, 0.28f, 0.6f, 0.3f, 0.2f, 0.9f},     // grumpy: slanted, heavy, a glare
    {0.f, 0.16f, -0.55f, 0.f, 0.f, 1.12f},    // lonely: worried slant, big pupils
};
// (the stories that keep the mood's look on: just looking about)
const char* const kMoodKeepers[] = {"Look around", "Double take", "Huh?", "Hum", "Daydream", "Hears something",
                                    "Peek up", "Peek down", "Stargazing", "Shooting star", "Moon orbit"};
// The idle bit it slips into a new mood with (by name: see kBits)
// A music note's outline (rising while it dances): its round head, tipped, then up the stem, over the
// flag and back down (32 points, face units of its size)
struct NoteShape {
    V2 p[32];
    NoteShape() {
        int k = 0;
        const float cx = -0.24f, cy = -0.5f, rx = 0.34f, ry = 0.25f, rot = 0.42f, cr = std::cos(rot), sr = std::sin(rot);
        for (int i = 0; i < 22; i++) {  // the head, from where the stem's right side meets it, round under, to its left
            const float a = (0.35f - (float)i / 21.f * 5.4f);
            const V2 e{rx * std::cos(a), ry * std::sin(a)};
            p[k++] = {cx + e.x * cr - e.y * sr, cy + e.x * sr + e.y * cr};
        }
        const V2 rest[10] = {{0.0f, -0.36f}, {0.0f, 0.8f}, {0.12f, 0.8f}, {0.26f, 0.68f}, {0.4f, 0.54f},
                             {0.46f, 0.36f}, {0.39f, 0.33f}, {0.28f, 0.44f}, {0.12f, 0.52f}, {0.12f, -0.4f}};
        for (const V2& q : rest) p[k++] = q;
    }
} gNoteShape;
const V2* const kNote = gNoteShape.p;
// A lightning bolt's outline, for the bolts that rise while it charges: the zig-zag's 7 corners, with
// 32 points spread evenly round them so it can share drawing code with the other 32-point shapes
struct BoltShape {
    V2 p[32];
    BoltShape() {
        const V2 c[7] = {{0.04f, 1.f}, {-0.55f, -0.11f}, {-0.13f, -0.11f}, {-0.38f, -1.04f}, {0.51f, 0.19f}, {0.13f, 0.19f}, {0.55f, 1.f}};  // (as the bolt pupils)
        float len[7], total = 0.f;
        for (int i = 0; i < 7; i++) total += len[i] = std::hypot(c[(i + 1) % 7].x - c[i].x, c[(i + 1) % 7].y - c[i].y);
        for (int k = 0; k < 32; k++) {
            float d = total * (float)k / 32.f;
            int i = 0;
            while (d > len[i] && i < 6) d -= len[i++];
            const V2 a = c[i], b = c[(i + 1) % 7];
            const float u = len[i] > 0.f ? d / len[i] : 0.f;
            p[k] = {a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u};
        }
    }
} gBoltShape;
const V2* const kBolt = gBoltShape.p;

// Each mood's sprite in the ASCII style: the expression whose sprite it borrows while resting
const int kMoodPix[IM_COUNT] = {PET_EXPR_HAPPY, XP_MISCHIEF, PET_EXPR_CURIOUS, XP_CONTENT, XP_DREAMY,
                                PET_EXPR_BORED, PET_EXPR_SLEEPY, XP_SULK, PET_EXPR_POUTY};
// The idle bit it slips into each mood with, by name (see kBits)
const char* const kMoodTurn[IM_COUNT] = {"Perk up", "Up to something", "Huh?", "Slow blink", "Daydream",
                                         "Sigh",    "Yawn",            "Harrumph", "Sigh"};

// Which of its feelings makes a bit likelier: focus, joy, tiredness (low energy) or low joy (bitAffinity)
enum Affinity { AFF_NONE, AFF_FOCUS, AFF_JOY, AFF_TIRED, AFF_GRUMPY };
// One entry in the idle bit menu. bitWeight turns these into the odds of each being picked.
struct IdleBit {
    const char* name;
    const SeqKey* keys;
    int n;
    // how likely: a base weight, plus `curious` times its curiosity. Both 0: only played on purpose (a mood turn)
    float weight, curious;
    int affinity;
    bool calm;   // fine while it's relaxing (the others are mostly skipped then)
    bool silly;  // a playful pet does these more, a serious one less
    uint16_t moods;    // the moods it suits: x2.6 in those, x0.3 in any other; 0 = suits any mood
    bool audience;     // it may do this one for you while you're there
    const char* next;  // sometimes followed straight on by this one (by name), with chance nextChance
    float nextChance;
    float alone;       // only once it's been left alone this far toward getting drowsy (0..1)
};
#define BIT(name, keys, w, c, a, calm, silly, moods, aud, next, chance, alone) \
    {name, keys, (int)(sizeof(keys) / sizeof(keys[0])), w, c, a, calm, silly, moods, aud, next, chance, alone}
const IdleBit kBits[] = {
    BIT("Look around", kBitLookAround, 1.f, 1.f, AFF_FOCUS, false, false, M_CURIOUS | M_CHEERFUL | M_PLAYFUL | M_BORED, false, nullptr, 0.f, 0.f),
    BIT("Double take", kBitDoubleTake, 0.5f, 0.6f, AFF_FOCUS, false, false, M_CURIOUS | M_PLAYFUL, false, nullptr, 0.f, 0.f),
    BIT("Peer", kBitPeer, 0.6f, 0.8f, AFF_FOCUS, false, false, M_CURIOUS | M_GRUMPY, false, nullptr, 0.f, 0.f),
    BIT("Huh?", kBitNotice, 0.7f, 0.8f, AFF_FOCUS, false, false, M_CURIOUS, false, nullptr, 0.f, 0.f),
    BIT("Hum", kBitHum, 0.9f, 0.f, AFF_JOY, true, false, M_CHEERFUL | M_CONTENT, true, nullptr, 0.f, 0.f),
    BIT("Eye roll", kBitEyeRoll, 0.6f, 0.f, AFF_GRUMPY, false, false, M_BORED | M_GRUMPY, false, nullptr, 0.f, 0.f),
    BIT("Sigh", kBitSigh, 0.8f, 0.f, AFF_TIRED, true, false, M_BORED | M_LONELY | M_SLEEPY, false, nullptr, 0.f, 0.f),
    BIT("Daydream", kBitDaydream, 0.7f, 0.3f, AFF_TIRED, true, false, M_DREAMY | M_CONTENT | M_LONELY, false, nullptr, 0.f, 0.f),
    BIT("Sneeze", kBitSneeze, 0.4f, 0.f, AFF_NONE, false, true, 0, false, nullptr, 0.f, 0.f),
    BIT("Hiccups", kBitHiccups, 0.35f, 0.f, AFF_NONE, false, true, 0, false, nullptr, 0.f, 0.f),
    BIT("Cross-eyed", kBitCrossEyed, 0.4f, 0.f, AFF_JOY, false, true, M_PLAYFUL, false, nullptr, 0.f, 0.f),
    BIT("Wink", kBitWink, 0.5f, 0.f, AFF_JOY, false, true, M_PLAYFUL | M_CHEERFUL, true, nullptr, 0.f, 0.f),
    BIT("Slow blink", kBitSlowBlink, 0.8f, 0.f, AFF_JOY, true, false, M_CONTENT | M_DREAMY | M_CHEERFUL, true, nullptr, 0.f, 0.f),
    BIT("Fly", kBitFly, 0.4f, 0.5f, AFF_FOCUS, false, true, M_CURIOUS | M_PLAYFUL, false, "Proud moment", 0.3f, 0.f),
    BIT("Hmm... aha!", kBitThink, 0.5f, 0.5f, AFF_FOCUS, false, false, M_CURIOUS | M_DREAMY, false, nullptr, 0.f, 0.f),
    BIT("Shy peek", kBitShy, 0.45f, 0.f, AFF_JOY, true, false, M_CONTENT | M_LONELY | M_CHEERFUL, false, nullptr, 0.f, 0.f),
    BIT("Slide away", kBitSlide, 0.4f, 0.f, AFF_JOY, false, true, M_PLAYFUL | M_CHEERFUL, false, nullptr, 0.f, 0.f),
    BIT("Peek up", kBitPeekUp, 0.55f, 0.f, AFF_JOY, true, false, M_CONTENT | M_LONELY | M_CHEERFUL, true, nullptr, 0.f, 0.f),
    BIT("Peek down", kBitPeekDown, 0.45f, 0.f, AFF_JOY, true, false, M_CONTENT | M_CHEERFUL, true, nullptr, 0.f, 0.f),
    // New bits go after the ones above, never in between: some are looked up by index (kBit*Idx below)
    BIT("Bug on the glass", kBitBug, 0.6f, 0.5f, AFF_FOCUS, false, false, M_CURIOUS | M_PLAYFUL | M_CHEERFUL, false, "Proud moment", 0.4f, 0.f),
    BIT("Shooting star", kBitStar, 0.5f, 0.f, AFF_NONE, true, false, M_DREAMY | M_CONTENT | M_CHEERFUL | M_LONELY, false, "Daydream", 0.3f, 0.f),
    BIT("Moon orbit", kBitOrbit, 0.5f, 0.4f, AFF_FOCUS, false, false, M_CURIOUS | M_PLAYFUL, false, nullptr, 0.f, 0.f),
    BIT("Dozes off", kBitDoze, 0.6f, 0.f, AFF_TIRED, true, false, M_SLEEPY | M_BORED | M_DREAMY, false, "Big stretch", 0.35f, 0.f),
    BIT("Practises faces", kBitFaces, 0.5f, 0.f, AFF_JOY, false, true, M_PLAYFUL | M_CHEERFUL, true, "Wink", 0.3f, 0.f),
    BIT("Hears something", kBitHear, 0.55f, 0.4f, AFF_FOCUS, false, false, M_CURIOUS | M_LONELY | M_GRUMPY, false, nullptr, 0.f, 0.f),
    BIT("Itch", kBitItch, 0.4f, 0.f, AFF_NONE, false, true, 0, false, "Sneeze", 0.15f, 0.f),
    BIT("Giggle fit", kBitGiggle, 0.5f, 0.f, AFF_JOY, false, true, M_PLAYFUL | M_CHEERFUL, false, "Hum", 0.35f, 0.f),
    BIT("Grumble", kBitGrumble, 0.6f, 0.f, AFF_GRUMPY, false, false, M_GRUMPY | M_BORED, false, "Eye roll", 0.35f, 0.f),
    BIT("Big stretch", kBitStretch, 0.55f, 0.f, AFF_NONE, true, false, M_CHEERFUL | M_SLEEPY | M_CONTENT | M_BORED, false, nullptr, 0.f, 0.f),
    BIT("Ahem", kBitAhem, 1.2f, 0.f, AFF_NONE, false, false, M_BORED | M_LONELY, false, nullptr, 0.f, 0.4f),
    BIT("Proud moment", kBitProud, 0.5f, 0.f, AFF_JOY, false, false, M_CHEERFUL | M_PLAYFUL | M_CONTENT, false, nullptr, 0.f, 0.f),
    // mood turns: weight 0, so they're only played as it changes mood
    BIT("Perk up", kTurnPerk, 0.f, 0.f, AFF_NONE, true, false, 0, false, nullptr, 0.f, 0.f),
    BIT("Up to something", kTurnMischief, 0.f, 0.f, AFF_NONE, true, false, 0, false, nullptr, 0.f, 0.f),
    BIT("Yawn", kTurnYawn, 0.f, 0.f, AFF_NONE, true, false, 0, false, nullptr, 0.f, 0.f),
    BIT("Harrumph", kTurnHarrumph, 0.f, 0.f, AFF_NONE, true, false, 0, false, nullptr, 0.f, 0.f),
    // who he is (only played on purpose, except stargazing: see bitWeight)
    BIT("Did you see?", kBitSeeThat, 0.f, 0.f, AFF_NONE, false, false, 0, true, nullptr, 0.f, 0.f),
    BIT("Saw that?", kBitSawThat, 0.f, 0.f, AFF_NONE, false, false, 0, true, nullptr, 0.f, 0.f),
    BIT("Stargazing", kBitStargaze, 0.35f, 0.f, AFF_NONE, true, false, M_DREAMY | M_CONTENT | M_LONELY | M_SLEEPY, false, nullptr, 0.f, 0.f),
    BIT("Shake it off", kBitShakeOff, 0.f, 0.f, AFF_NONE, false, false, 0, false, nullptr, 0.f, 0.f),
};
constexpr int kBitSlowBlinkIdx = 12, kBitEyeRollIdx = 5, kBitSighIdx = 6, kBitAhemIdx = 29;  // must match kBits' order
#undef BIT
constexpr int kBitCount = (int)(sizeof(kBits) / sizeof(kBits[0]));

// His animations that a Hex pack can redo (pet_custom.h, section 6): ids 0-63 are the idle bits above (in their
// order), 64 on these. Only ever add to the end, so ids made by the app stay put.
struct Story {
    const char* group;
    const char* name;
    const SeqKey* keys;
    int n;
};
#define STORY(group, name, keys) {group, name, keys, (int)(sizeof(keys) / sizeof(keys[0]))}
const Story kStories[] = {
    STORY("Sleep", "Wake up", kWake), STORY("Sleep", "Fall asleep", kFallAsleep),
    STORY("Touch", "Poke", kPoke), STORY("Touch", "Poke: gasp", kPokeGasp), STORY("Touch", "Poke: bright", kPokeBright),
    STORY("Touch", "Poke: teehee", kPokeTeehee), STORY("Touch", "Poke on the nose", kPokeNose),
    STORY("Touch", "Poke in the eye", kPokeEye), STORY("Touch", "Poke: hey!", kPokeHey), STORY("Touch", "Poke: cross", kPokeMad),
    STORY("Touch", "Giggle (double tap)", kGiggle), STORY("Touch", "Flick", kFlick), STORY("Touch", "After a stroke", kPetAfter),
    STORY("Touch", "Love", kLove), STORY("Moving", "Tossed (fun)", kTossFun), STORY("Moving", "Tossed (scared)", kTossScared),
    STORY("Power", "Plugged in", kCharge), STORY("Power", "Plugged in: sip", kChargeSip),
    STORY("Power", "Plugged in: jolt", kChargeJolt), STORY("Power", "Plugged in: hum", kChargeHum),
    STORY("Power", "Battery full", kBattFull), STORY("Power", "Battery ok", kBattOk), STORY("Power", "Battery low", kBattLow),
    STORY("Power", "Battery empty", kBattEmpty), STORY("Power", "Battery charging", kBattCharge),
    STORY("Greetings", "Wiggle hello", kGreetWiggle), STORY("Greetings", "Reunion", kGreetReunion),
    STORY("Greetings", "Shy hello", kGreetShy), STORY("Greetings", "Glance hello", kGreetGlance),
    STORY("Greetings", "Sulky hello", kGreetSulk),
    STORY("Voice", "Got it", kGotIt), STORY("Voice", "Huh?", kHuh), STORY("Voice", "Ponder", kPonder),
    STORY("Voice", "Nope", kNope), STORY("Voice", "Celebrate", kCelebrate),
};
#undef STORY
constexpr int kStoryBase = 64, kStoryCount = (int)(sizeof(kStories) / sizeof(kStories[0]));
static_assert(kBitCount <= kStoryBase, "idle bits and stories share the redo ids");
constexpr int kBitSeeThatIdx = kBitCount - 4, kBitSawThatIdx = kBitCount - 3, kBitStargazeIdx = kBitCount - 2,
              kBitShakeOffIdx = kBitCount - 1;
// After these, sometimes a check on you: "did you see?" (proud of it) or "saw that?" (a bit embarrassed).
struct BitAfter {
    const char* from;
    int to;
    float chance;
};
const BitAfter kBitAfter[] = {
    {"Proud moment", kBitSeeThatIdx, 0.6f}, {"Practises faces", kBitSeeThatIdx, 0.45f}, {"Big stretch", kBitSeeThatIdx, 0.35f},
    {"Fly", kBitSeeThatIdx, 0.4f},          {"Slide away", kBitSeeThatIdx, 0.45f},     {"Hmm... aha!", kBitSeeThatIdx, 0.4f},
    {"Moon orbit", kBitSeeThatIdx, 0.25f},  {"Sneeze", kBitSawThatIdx, 0.55f},         {"Hiccups", kBitSawThatIdx, 0.5f},
    {"Itch", kBitSawThatIdx, 0.35f},        {"Cross-eyed", kBitSawThatIdx, 0.45f},     {"Giggle fit", kBitSawThatIdx, 0.3f},
};

// Hex's blink: the lids drop shut quickly (~0.16 s, speeding up as they fall),
// hold for a moment or not at all, then lift again smoothly (~0.36 s, easing in
// and out, no overshoot).
constexpr float kBlinkClose = 0.16f, kBlinkOpen = 0.36f;
float blinkValue(float tt, float hold) {
    if (tt <= 0.f) return 0.f;
    if (tt < kBlinkClose) {
        const float s = tt / kBlinkClose;
        return s * s;
    }
    tt -= kBlinkClose;
    if (tt < hold) return 1.f;
    tt -= hold;
    if (tt >= kBlinkOpen) return 0.f;
    const float s = tt / kBlinkOpen;
    return 1.f - s * s * (3.f - 2.f * s);
}
// how far through the opening (0..1) the lids are when they're `b` closed: blinkValue's opening, inverted
float blinkOpenAt(float b) {
    float lo = 0.f, hi = 1.f;
    for (int i = 0; i < 16; i++) {
        const float m = 0.5f * (lo + hi);
        (1.f - m * m * (3.f - 2.f * m) > b ? lo : hi) = m;
    }
    return 0.5f * (lo + hi);
}

}  // namespace

// ------------------------------------------------------------------------ pet

// A band being composited is RGB at 16 bits a channel (0..65535): half the memory of floats, and far
// more precision than the panel's 5-6 bits, so blending many layers doesn't band.
using Px = uint16_t;
constexpr float kPxOne = 65535.f, kPxInv = 1.f / 65535.f;
inline RGB loadPx(const Px* p) { return {p[0] * kPxInv, p[1] * kPxInv, p[2] * kPxInv}; }
// Fills n pixels with one colour. Two pixels are six halfwords, so once the pointer is word-aligned it
// writes them as three 32-bit words: on the ESP32 a word store costs the same as a halfword store.
inline void fillPx(Px* p, int n, const Px* c) {
    if (n <= 0) return;
    if (((uintptr_t)p & 3u) != 0) {
        p[0] = c[0], p[1] = c[1], p[2] = c[2];
        p += 3, n--;
    }
    const uint32_t w0 = (uint32_t)c[0] | ((uint32_t)c[1] << 16), w1 = (uint32_t)c[2] | ((uint32_t)c[0] << 16),
                   w2 = (uint32_t)c[1] | ((uint32_t)c[2] << 16);
    uint32_t* q = (uint32_t*)(void*)p;
    for (; n >= 2; n -= 2, q += 3) q[0] = w0, q[1] = w1, q[2] = w2;
    if (n) {
        Px* r = (Px*)(void*)q;
        r[0] = c[0], r[1] = c[1], r[2] = c[2];
    }
}
inline void storePx(Px* p, const RGB& c) {
    p[0] = (Px)(clampf(c.r, 0.f, 1.f) * kPxOne + 0.5f);
    p[1] = (Px)(clampf(c.g, 0.f, 1.f) * kPxOne + 0.5f);
    p[2] = (Px)(clampf(c.b, 0.f, 1.f) * kPxOne + 0.5f);
}

// Profiling, only in a PET_PROFILE build: clock ticks spent in each section of update (PR_*_N) and
// render, read with pet_profile_take(). The host supplies the clock (pet_profile_clock); without one
// everything reads 0.
enum { PR_MORPH, PR_SENSE, PR_BEHAVE, PR_PHYSICS, PR_SCENE, PR_MOTION, PR_UPDATE_N };
enum { PR_BG, PR_EYE_RASTER, PR_EYE_BLEND, PR_OTHER, PR_CONVERT, PR_GOO, PR_UI, PR_RENDER_N };
static uint32_t (*gProfClock)(void) = nullptr;
#ifdef PET_PROFILE
#define PROF_T() (gProfClock ? gProfClock() : 0u)
#define PROF(acc, t0) (acc += PROF_T() - (t0))
#else
#define PROF_T() 0u
#define PROF(acc, t0) ((void)(t0))
#endif

// One eye pixel that needs a full blend (an edge, the pupil's rim). Kept out of line on
// purpose, so the hot loop that writes the plain eye and pupil pixels stays small enough to live in the
// ESP32's registers instead of spilling to memory.
__attribute__((noinline)) static void blendEyePx(Px* px, const RGB& eyeCol, const RGB& pupCol, float m, float cp) {
    // the eye's layers are composited at full opacity first and the coverage applied once, so there are
    // no anti-aliasing fringes where the pupil meets the edge
    RGB col = eyeCol;
    if (cp > 0.f) mix(col, pupCol, cp);
    RGB out = loadPx(px);
    mix(out, col, m);
    storePx(px, out);
}

// A float's bits as an integer. For values >= 0 they sort in the same order as the floats, so coverage
// values can be compared as integers, which is cheaper than float compares on the ESP32.
typedef uint32_t __attribute__((may_alias)) FloatBits;
inline int32_t fbits(const float* f) { return (int32_t)*(const FloatBits*)f; }

// RGB565 from a 16-bit pixel, in whole numbers (a microcontroller's float conversions are slow): with
// the ordered dither d = (bayer + 0.5) / 16, a channel is floor(c / 65535 * levels + d), here as
// (c * levels * 32 + (2 * bayer + 1) * 65536) >> 21 (/ 65536 for / 65535). dq is that dither term.
// (no clamping needed: at most 65535 * 992 + 31.5 * 65536 < 32 << 21, and likewise for green)
inline uint16_t pack565(uint32_t r, uint32_t g, uint32_t b, uint32_t dq, bool swap) {
    const uint32_t r5 = (r * 992u + dq) >> 21;
    const uint32_t g6 = (g * 2016u + dq) >> 21;
    const uint32_t b5 = (b * 992u + dq) >> 21;
    const uint16_t v = (uint16_t)((r5 << 11) | (g6 << 5) | b5);
    return swap ? (uint16_t)((v >> 8) | (v << 8)) : v;
}
static const uint8_t kBayer[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
inline uint32_t ditherTerm(bool dither, int x, int y) {
    return dither ? (2u * kBayer[(y & 3) * 4 + (x & 3)] + 1u) << 16 : 8u << 17;
}

// o[i] = pat[(i + ph) & 3] for i0 <= i < i1: a run of one packed colour, dithered
static inline void run565(uint16_t* __restrict o, int i0, int i1, const uint16_t* pat, int ph) {
    const uint16_t v0 = pat[(i0 + ph) & 3], v1 = pat[(i0 + ph + 1) & 3], v2 = pat[(i0 + ph + 2) & 3],
                   v3 = pat[(i0 + ph + 3) & 3];
    int i = i0;
    for (; i + 4 <= i1; i += 4) o[i] = v0, o[i + 1] = v1, o[i + 2] = v2, o[i + 3] = v3;
    if (i < i1) o[i++] = v0;
    if (i < i1) o[i++] = v1;
    if (i < i1) o[i] = v2;
}
// Coverage runs, compared as whole numbers (fbits): solid is >= 1.0f's bits, nothing is <= 0
static constexpr int32_t kCovOne = 0x3f800000, kCovEps = 0x3a03126f;  // (1.0f, 0.0005f)
// the first i >= i0 (below i1) where m isn't solid
static inline int solidUntil(const float* __restrict m, int i0, int i1) {
    while (i0 < i1 && fbits(m + i0) >= kCovOne) i0++;
    return i0;
}
// ... where m isn't solid, or c isn't solid (want: true) or isn't nothing (want: false)
static inline int solidWithUntil(const float* __restrict m, const float* __restrict c, bool want, int i0, int i1) {
    if (want)
        while (i0 < i1 && fbits(m + i0) >= kCovOne && fbits(c + i0) >= kCovOne) i0++;
    else
        while (i0 < i1 && fbits(m + i0) >= kCovOne && fbits(c + i0) <= 0) i0++;
    return i0;
}

// A band with nothing in it but the eyes on the background (the usual): the eyes are written straight
// into the panel's RGB565, packed exactly as render's convert packs the 16-bit pixels (a blended edge
// worked out over the background in 16 bits first), so there's no 16-bit band to fill and convert
struct Direct565 {
    uint16_t* dst = nullptr;
    int stride = 0;  // (pixels a row)
    int rx = 0, ry = 0;
    bool swap = false;
    uint32_t dq[4][4];  // the dither term by screen row & 3, column & 3
    Px bg[3];
};

struct pet_scratch {
    std::vector<Px> work;  // the band being composited
    Arena arena;           // coverage buffers
    mutable uint32_t prof[PR_RENDER_N] = {};
};

// The pet itself: everything the engine knows and remembers about one Hex. pet_t in the C API is
// this struct. Its state is grouped roughly by what it does (gaze, blinks, moods, idle
// bits, dancing, holidays, friends...), and the step functions next to each group run it.
struct pet {
    int W = 0, H = 0;
    Rng rng;
    float val[P_COUNT];  // the settings it's been given (look, motion, personality, senses)
    float cur[P_COUNT];  // what's in use right now: eases toward val, so a new look morphs in
    bool morphing = false;
    float morphRate = 0.f;
    double morphBlinkAt = -10.0;

    // Its clock, in seconds since it started. A double: a float would stop
    // advancing after about a week of uptime (and runs unevenly well before).
    // Stored moments are doubles too; durations and differences stay floats.
    double t = 0.0;
    // tw: the same, wrapped every 4096 s so it stays precise as a float. Oscillators use it, since the
    // ESP32-S3's FPU only does single precision and double trig is slow.
    float tw = 0.f;
    bool autoMode = true;
    V2 look, lastLook;
    float lookStrength = 0.f;
    double lastActivity = 0.0;
    V2 wander;
    double nextWander = 0.8;
    // Idle looking around glides, slow in and slow out, so the head turns and the 3D shows; real events
    // (a finger, a noise) still snap straight there. A Glide is one such look from one spot
    // to another. It isn't a straight line: a sideways turn dips a little through the middle (an arc,
    // 0.09 of the distance), and once there it doesn't stop dead but drifts on a touch further the way
    // it was going, then rests (a "moving hold", 4.5% more over about 0.7 s).
    struct Glide {
        V2 from, to;
        float dur = 0.f;
        double t0 = 0.0;
        V2 at(double now) const {
            if (dur <= 0.f) return to;
            const float u = clampf((now - t0) / dur, 0.f, 1.f), e = u * u * u * (u * (u * 6.f - 15.f) + 10.f);
            V2 p = from + (to - from) * e;
            p.y -= 0.09f * std::fabs(to.x - from.x) * std::sin(kPi * e);
            if (u >= 1.f) p = p + (to - from) * (0.045f * (1.f - std::exp(-((float)(now - t0) - dur) / 0.7f)));
            return p;
        }
        void go(V2 now, V2 dest, double start, float seconds) {
            from = now;
            to = dest;
            t0 = start;
            dur = seconds;
        }
    } wanderG, glanceG, seqLookG, attG;  // (attG: a look at something real: you, a finger, a sound)
    double attHoldUntil = 0.0, lookMovedAt = -10.0;  // (following something: holding this look till then, then a hop)
    // A blink-cut: the eyes shut looking one way and open already looking the other (the glide waits,
    // then jumps while they're shut)
    bool canBlinkCut() const {
        return autoMode && !seq && !asleep && !classicOn && gExpr[shown].blinkRate > 0.f && t - shownSince > 0.45f &&
               t - blinkStart > blinkDur + 0.5f && peekK < 0.05f;
    }
    void blinkCut(Glide& g, V2 from, V2 to) {
        const float sc = 0.85f;
        startBlink(0.f, sc);
        scheduleBlink(gExpr[shown].blinkRate);
        g.go(from, to, t + kBlinkClose * sc * 0.85f, 0.05f);
    }
    V2 lastTarget;
    bool wanderLast = false;  // was it idly looking around last frame?
    // Each idle look has a reason: once it gets there it reacts to whatever it's
    // looking at (curious, "hmm", "oh nice", "meh", lost in thought), then
    // eases back to neutral on the way home.
    enum { GL_PLAIN, GL_CURIOUS, GL_SCRUTINY, GL_DELIGHT, GL_BORED, GL_THINK };
    int glanceMood = GL_PLAIN;
    bool glanceOn = false;
    float glanceW = 0.f, glanceSide = 1.f, glanceRollNow = 0.f;
    double glanceArrive = 0.0;
    // Resting spells: now and then it just relaxes for a bit (softer face, fewer
    // and slower looks, lazier blinks), but never goes still. Anything that
    // happens snaps it out of it.
    bool relaxed = false;
    float relaxW = 0.f, breathPh = 0.f;
    // Some resting spells are just chilling: looking straight ahead with a plain face,
    // barely moving (breathing, slow blinks, the pupils drifting a hair), nothing else.
    bool chill = false, chillWant = false;  // chillWant: it wants to, and will once whatever it's doing finishes
    float chillW = 0.f;
    double relaxUntil = 0.0, activeUntil = 20.0;
    V2 glance;
    double glanceUntil = -1.0;
    int glanceSteps = 0;
    float blinkDur = 0.2f;
    double blinkStart = -10.0, nextBlink = 1.2;
    float blinkLag[2] = {0.f, 0.f}, blink[2] = {0.f, 0.f};
    int mood = PET_EXPR_NEUTRAL, temp = -1, shown = PET_EXPR_NEUTRAL;
    double tempUntil = 0.0;
    bool asleep = false;
    float shiverAmt = 0.f;
    double crossUntil = -1.0, shiverUntil = -1.0;
    int pokes = 0;
    double lastPoke = -10.0;
    V2 pokeAt;                  // where the last poke landed (face units)
    double blinkAt = -1.0;       // a blink queued for later, e.g. at the end of a startle
    double delightAfter = -1.0;  // when petting stopped: it goes blissful then
    // Life in the eyes, from how animators do it: eye darts that lead the head,
    // micro-saccades while it holds a look, now and then a flick of the eyes as
    // if something caught its attention, pupils with a little inertia, and two
    // eyes that aren't quite in lockstep.
    V2 micro, fidget, gazePrev[2];
    double nextMicro = 1.5, nextFidget = 20.0, fidgetUntil = -1.0, nextSoundFidget = 0.0;
    Spring inert[2][2];             // each eye's centre, followed with a lag: the pupils' inertia
    V2 eyeC[2];                     // each eye's centre on screen last frame (face units)
    float exprLag[2] = {0.f, 0.f};  // the second eye changes expression a beat later
    bool inertInit = false;
    double anxNext = 0.0;        // anxious: its next nervous look about
    V2 anxLook;

    Spring gaze[2][2], head[2], pose[2][POSE_N], bounce;
    Spring jel[2];  // each eye's own squash & stretch on top of `bounce` (a wink, a brow pop)
    float poseGoal[2][POSE_N];  // eased pose targets: transitions start gently instead of with a kick
    double anticAt = -10.0;      // when the last mood change began (its little squash)
    float anticAmt = 0.025f;     // ...and how big a squash
    V2 gazeTarget[2], headTarget;

    // Idle life: a smooth gaze drift that the head follows (the pupils lead), small pupil saccades, a
    // pupil "pulse", and head moments (tilts to one side then the other, small turns, a double
    // lean-back).
    float driftPhase[5] = {0.f, 0.f, 0.f, 0.f, 0.f};
    V2 lookSmooth;
    float pulseTarget = 0.f;
    double nextPulse = 1.2;
    Spring pulse, roll, lean, goo[2], level;
    // Pupil wander: inside the eyes the pupils are rarely still for long. They glide between nearby spots
    // (each glide 0.55-1.3 s), now and then hop, and fairly often hold still for a beat. The range is
    // small: a little way across and up and down, in eye half-widths.
    V2 pwFrom, pwTo, pwBase, pwNow;
    float pwDur = 0.5f, pwScale = 1.f;
    double pwT0 = 0.0, pwNext = 0.6;
    bool wantBlink = false;  // a blink to go with a big glance
    const SeqKey* seq = nullptr;
    int seqN = 0, seqI = 0, seqExpr = PET_EXPR_NEUTRAL;
    float seqSpeed = 1.f, blinkScale = 1.f;
    double seqStart = 0.0, shownSince = 0.0;
    int lastShown = PET_EXPR_NEUTRAL;
    // Most expressions come in a few variants (kVariantData): which face of the expression it's showing,
    // and whether it's mirrored
    Expr shownEx = gExpr[PET_EXPR_NEUTRAL];
    int shownVar = 0;
    bool shownFlip = false;
    uint8_t lastVar[XP_TOTAL] = {};
    int hintVar = -1, hintFlip = -1;  // the next showing's face / side, when something wants a particular one
    double varSince = 0.0;
    float varRefresh = 12.f;
    bool seqMirrors = false;  // the sequence playing mirrors its poses with seqSide (idle bits, touch reactions)
    // Its mood of the moment (IdleMood: see moodStep), and how much each shows (they cross-fade)
    int imood = IM_CHEERFUL, imoodForced = -1;
    float moodW[IM_COUNT] = {};
    float moodSide = 1.f;    // which way round its mood's face sits (a sulk looks off to one side)
    float aloneNow = 0.f;    // how long it's been left alone: 0..1 of the way to getting drowsy
    double imoodNext = 25.0, nextBeat = 5.0, ahemAt = -100.0, moodTurnUntil = 0.0;
    int moodTurn = -1;                  // the bit it slips into its new mood with, once it's free
    int chainNext = -1, chainBit = -1;  // a follow-up: for the bit playing, and (once it ended) to play next
    int8_t recentBits[4] = {-1, -1, -1, -1};  // the last four it did: those are 4x less likely, so it doesn't repeat itself
    float tipPlay = 0.f, tipPet = 0.f, tipShake = 0.f, tipCurious = 0.f;  // recent goings-on, which tip the choice of its next mood
    double nextEmote = 7.0, nextCarryLook = 0.0;  // its next quick face; its next look about while carried
    float carryT = 0.f;  // how long it's been carried about
    int lastEmote = -1;
    // A spell in a mood: now and then, left to itself, it settles into a whole face for a while (a big smile,
    // a sulk, sleepy lids...) and goes on looking around in it; then it lets it go
    bool spellOn = false;
    double spellUntil = 0.0, nextSpell = 40.0;
    int spellExpr = PET_EXPR_NEUTRAL;
    // How it gets into a new face (TransLook: a pop, a snap, a sink, a jolt, through a blink), and the
    // motion that keeps a held face alive (holdStep)
    float transSpeed = 1.f, transZ = 0.72f;  // the change's quickness and springiness, easing back to normal
    double holdNext = 0.0, holdSince = 0.0, jelAt = -1.0;
    int holdFor = -1, holdBeat = 0, jelEye = 0;
    float jelAmt = 0.f;
    int beatPose = -1;                  // a little something in between: a face that comes and goes
    double beatT0 = -10.0;
    float beatDur = 1.f, beatAmt = 0.f;
    // Sliding off the screen and back in from the other side (kBitSlide, ACT_SLIDE)
    double slideT0 = -100.0;
    V2 slideDir{1.f, 0.f}, slideOff, slideVel;
    Spring slideX, slideY, slideSq;  // the way back in, and its squash along the direction it's moving
    bool slideIn = false;
    float slideReach = 0.85f;  // how far its eyes reach from the middle, along the way it's sliding
    float purrK = 0.f;  // how much it's purring (eases in and out)
    float floatK = 0.f;  // how much it's in the air (weightless)
    // Heart eyes: the pupils shrink away, pop back as hearts (beating), then back again
    double loveStart = -100.0, loveEnd = -100.0;
    // Little floating shapes, 10 at a time, the oldest reused for the next: hearts rising from the bottom
    // of the screen, snowflakes drifting down from the top, music notes, lightning bolts
    struct Heart {
        double born = -100.0;
        float x0 = 0.f, vy = 0.6f, amp = 0.05f, freq = 1.5f, ph = 0.f, size = 0.08f, life = 2.f;
        bool snow = false, note = false, bolt = false;  // none set: a heart
    } hearts[10];
    // Dancing (see dp::BeatTracker): it bobs, squashes and sways in time with music it can hear
    dp::BeatTracker beats;
    bool dancing = false;
    int beatN = 0;
    float danceRoll = 0.f;
    int danceMove = 0;
    double nextNote = 0.0;
    double boltsFrom = -1.0, boltsUntil = -1.0, nextBolt = 0.0, batteryAfter = -1.0;  // (plugged in: see kCharge)
    int chargeLast = -1;       // which way it took being plugged in last (kCharge, kChargeSip, ...)
    bool battAltLast = true;  // the battery: which of its two takes on the level it did last
    // Dreaming: now and then, asleep, its eyes flicker under the lids (REM); sometimes with a
    // smile, a twitch or a little frown in its sleep
    bool remOn = false;
    int remKind = 0;  // 0 just the eyes, 1 a smile, 2 twitchy, 3 a bad dream
    double remNext = 30.0, remEnd = 0.0, remSacc = 0.0;
    float remX = 0.f, dreamK = 0.f;
    Spring remS;
    // Holiday eyes: from its clock, or a preview the host asked for (holidayPreview)
    int holidayPreview = -1, holidayNow = 0, lastHoliday = 0;
    double holidaySwapAt = -100.0, holidayFxNext = 20.0, snowUntil = -1.0, heartsUntil = -1.0;
    int facePupil = -1, facePupilPrev = -1;  // the face's own pupils, and the ones before (while they swap)
    double faceSwapAt = -100.0;
    double nextHeart = 0.0;
    static constexpr float kSwap = 0.12f;  // how long (s) the pupils take to shrink away before they swap
    bool heartPupils() const { return t >= loveStart + kSwap && t < loveEnd + kSwap; }
    // The pupils' size, as a multiplier, through any of the swaps (heart eyes, a holiday, a new face, a
    // friend's zap): they shrink away, pop back overshooting, and heart pupils beat, lub-dub, every 0.9 s.
    float pupilSwap() const {
        auto swapAt = [&](double at) -> float {
            const float s = (float)(t - at);
            if (s < 0.f || s > 1.2f) return 1.f;
            if (s < kSwap) {
                const float u = 1.f - s / kSwap;
                return u * u;
            }
            const float q = s - kSwap;
            return 1.f - std::exp(-9.f * q) * std::cos(14.f * q);
        };
        float k = std::min(std::min(swapAt(loveStart), swapAt(loveEnd)), std::min(swapAt(holidaySwapAt), swapAt(faceSwapAt)));
        k = std::min(k, swapAt(zapAt));
        if (heartPupils()) {
            const float b = std::fmod((float)(t - loveStart), 0.9f);
            auto bump = [](float x, float w) { return x > 0.f && x < w ? std::sin(kPi * x / w) : 0.f; };
            k *= 1.f + 0.12f * bump(b, 0.12f) + 0.08f * bump(b - 0.2f, 0.12f);
        }
        return k;
    }
    // Hearts are red, unless its eyes are reddish themselves: then pale pink, or deep red on pale eyes.
    RGB heartColor() const {
        const RGB e = unpack(P()[P_EYE_COLOR]);
        const float mx = std::max(e.r, std::max(e.g, e.b)), mn = std::min(e.r, std::min(e.g, e.b));
        const float sat = mx > 1e-4f ? (mx - mn) / mx : 0.f;
        float hue = 0.f;  // degrees
        if (mx - mn > 1e-4f) {
            if (mx == e.r) hue = 60.f * std::fmod((e.g - e.b) / (mx - mn), 6.f);
            else if (mx == e.g) hue = 60.f * ((e.b - e.r) / (mx - mn) + 2.f);
            else hue = 60.f * ((e.r - e.g) / (mx - mn) + 4.f);
            if (hue < 0.f) hue += 360.f;
        }
        const bool reddish = sat > 0.3f && (hue < 25.f || hue > 315.f);
        if (!reddish) return {0.93f, 0.13f, 0.3f};
        const float lum = 0.3f * e.r + 0.59f * e.g + 0.11f * e.b;
        return lum > 0.55f ? RGB{0.5f, 0.02f, 0.14f} : RGB{1.f, 0.86f, 0.91f};
    }
    void loveStep() {
        if (t >= boltsFrom && t < boltsUntil && t >= nextBolt) {  // charging: little bolts rising, 5-8 a second
            nextBolt = t + rng.range(0.12f, 0.22f);
            Heart* h = &hearts[0];
            for (Heart& c : hearts)
                if (c.born + c.life < h->born + h->life) h = &c;
            h->born = t;
            h->snow = h->note = false;
            h->bolt = true;
            h->x0 = rng.range(-0.7f, 0.7f);
            h->vy = rng.range(0.9f, 1.3f);
            h->amp = rng.range(0.01f, 0.03f);
            h->freq = rng.range(2.f, 3.f);
            h->ph = rng.range(0.f, kTau);
            h->size = rng.range(0.07f, 0.11f);
            h->life = rng.range(1.1f, 1.5f);
        }
        if (batteryAfter > 0.0 && t >= batteryAfter) {
            batteryAfter = -1.0;
            if (!asleep) showBatteryFor();
        }
        const bool hearting = (t < loveEnd - 0.6f && t >= loveStart) || t < heartsUntil;
        const bool snowing = t < snowUntil;
        if ((hearting || snowing) && t >= nextHeart) {  // a heart floats up from the bottom, or a snowflake drifts down
            nextHeart = t + (snowing ? rng.range(0.25f, 0.45f) : rng.range(0.15f, 0.3f));
            Heart* h = &hearts[0];
            for (Heart& c : hearts)
                if (c.born + c.life < h->born + h->life) h = &c;
            h->born = t;
            h->snow = snowing && !hearting;
            h->note = h->bolt = false;
            h->x0 = rng.range(-0.75f, 0.75f);
            h->vy = h->snow ? rng.range(0.22f, 0.36f) : rng.range(0.45f, 0.75f);
            h->amp = h->snow ? rng.range(0.05f, 0.1f) : rng.range(0.03f, 0.07f);
            h->freq = h->snow ? rng.range(0.5f, 0.9f) : rng.range(1.2f, 2.f);
            h->ph = rng.range(0.f, kTau);
            h->size = h->snow ? rng.range(0.035f, 0.065f) : rng.range(0.07f, 0.13f);
            h->life = h->snow ? rng.range(5.f, 7.f) : rng.range(2.f, 3.f);
        }
    }

    // ---- dancing to music
    bool canDance() const {
        return P()[P_SENSE_DANCE] > 0.5f && autoMode && !asleep && peek == PEEK_NONE && !ringing && !sn.down &&
               !listening && !sn.airborne && dizzy < 0.05f && (seq == nullptr || (bit >= 0 && bitAuto)) && !revealing() &&
               custClip < 0;  // (not over a made animation: it plays as made, music or not)
    }
    // A proper dance, in time: it notices (oh! music), then it's off. A new move every 8 beats (a big bob
    // and sway, side steps, hops, head-banging), a flourish every 16, music notes rising, for as long as
    // the music lasts; when it ends, a happy "that was fun". Each move is set off a moment before the
    // beat, so its peak (the squash, the nod) lands on it; the buzz you feel is on the beat itself.
    // To add a move, add a case to the switch and raise the 4 in the two places a move is picked.
    //
    // kDanceLead: how far ahead of the beat a move starts. It covers the springs' time to reach their
    // peak plus the mic's lag. If the dancing looks late against the music, raise it; early, lower it.
    static constexpr float kDanceLead = 0.12f;
    void danceStep() {
        const bool hear = beats.music && canDance();
        if (!dancing && hear) {  // oh! music
            customTrigger(dp::TRIG_MUSIC, -1, false);
            dancing = true;
            beatN = 0;
            danceMove = (int)(rng.f01() * 6.f);
            if (seq) endSeq();
            temp = -1;
            setTemp(XP_NOTICE, 0.5f);
            bounce.v += 0.8f;
            jel[0].v += 0.4f;
            jel[1].v += 0.4f;
        } else if (dancing && !hear) {  // the music's over (or something else is up)
            dancing = false;
            danceRoll = 0.f;
            if (temp == XP_GROOVE || temp == XP_GROOVE_SHUT) temp = -1;
            if (beatN >= 8 && canDanceFace()) {  // that was fun
                setTemp(XP_BEAM, 1.3f);
                bounce.v += 0.7f;
            }
        }
        if (!dancing) return;
        if (t >= nextNote) {  // music notes rising (more of them on the big moves)
            nextNote = t + rng.range(0.5f, 1.f) * std::max(0.35f, beats.period);
            Heart* h = &hearts[0];
            for (Heart& c : hearts)
                if (c.born + c.life < h->born + h->life) h = &c;
            h->born = t;
            h->snow = h->bolt = false;
            h->note = true;
            h->x0 = (rng.f01() < 0.5f ? -1.f : 1.f) * rng.range(0.35f, 0.8f);
            h->vy = rng.range(0.4f, 0.6f);
            h->amp = rng.range(0.04f, 0.08f);
            h->freq = rng.range(1.f, 1.6f);
            h->ph = rng.range(0.f, kTau);
            h->size = rng.range(0.14f, 0.19f);
            h->life = rng.range(2.f, 2.8f);
        }
        if (!beats.beat(t + kDanceLead)) return;
        beatN++;
        lastActivity = t;  // music keeps it from getting drowsy
        buzz(0.18f, 0.02f, kDanceLead);  // delayed by the lead, so it's felt right on the beat
        if (beatN < 2) return;  // the first beat is just to find its feet
        if (beatN % 8 == 1) danceMove = (danceMove + 1 + (int)(rng.f01() * 5.f)) % 6;  // a new move
        const float side = beatN % 2 ? 1.f : -1.f, per = beats.period;
        int face = XP_GROOVE;
        switch (danceMove) {
            case 0:  // a big bob and sway
                bounce.v -= 0.9f;
                head[1].v -= 2.f;
                danceRoll = 13.f * side;
                jel[beatN % 2].v -= 0.35f;
                break;
            case 1:  // side steps: the head swings out on the beat, the eyes leading
                head[0].v += 2.4f * side;
                bounce.v -= 0.5f;
                danceRoll = 9.f * side;
                glanceSteps = 0;
                glance = {0.45f * side, 0.05f};
                glanceUntil = t + 0.6f * per;
                break;
            case 2:  // hops: up on the beat, a squash on landing
                bounce.v += 1.3f;
                head[1].v += 1.6f;
                jolt(0.5f * per, 0.f, -1.6f, -0.8f);
                danceRoll = 5.f * side;
                break;
            case 4:  // swinging, eyes up: looking up one way, then the other
                head[0].v += 1.8f * side;
                head[1].v += 1.2f;
                danceRoll = 11.f * side;
                glanceSteps = 0;
                glance = {0.38f * side, 0.32f};
                glanceUntil = t + 0.8f * per;
                if (beatN % 4 == 0) face = XP_BEAM;
                break;
            case 5:  // the smile pops on the beat: happy, beaming, happy...
                bounce.v -= 0.6f;
                head[1].v -= 1.4f;
                danceRoll = 7.f * side;
                jel[0].v -= 0.25f;
                jel[1].v -= 0.25f;
                if (beatN % 2 == 0) face = XP_BEAM;
                break;
            default:  // head-banging, eyes shut, really feeling it
                head[1].v -= 3.f;
                bounce.v -= 0.7f;
                danceRoll = 4.f * side;
                face = beatN % 4 == 3 ? XP_GROOVE : XP_GROOVE_SHUT;  // (a peek out now and then)
                break;
        }
        if (danceMove <= 2 && beatN % 4 == 0) face = XP_BEAM;  // (the bar's big beat: a bigger smile)
        if (beatN % 16 == 0) {  // a flourish: a big stretch, a twinkle
            bounce.v += 1.5f;
            head[1].v += 2.5f;
            sparkleBurst(0.55f, 0.9f, 4, 0.05f);
            face = XP_BEAM;
        }
        setTemp(face, 1.5f);
    }
    bool canDanceFace() const { return !asleep && autoMode && peek == PEEK_NONE && !sn.down && !listening; }

    // ---- dreaming
    // Asleep, every 25-70 s it dreams for 3.5-7 s: the eyes flick about under the lids (REM). Nearly half
    // the dreams are just that; the rest add a smile, twitches, or a little frown (a bad dream).
    void dreamStep(float dt) {
        if (asleep && shown == PET_EXPR_ASLEEP && !seq) {
            if (!remOn && t >= remNext) {
                remOn = true;
                remEnd = t + rng.range(3.5f, 7.f);
                const float r = rng.f01();
                remKind = r < 0.45f ? 0 : r < 0.7f ? 1 : r < 0.85f ? 2 : 3;
                remSacc = t;
            }
            if (remOn) {
                if (t >= remSacc) {  // a flick of the eyes under the lids, with a tiny squish so the lids flutter
                    remX = rng.range(-1.f, 1.f) * 0.045f;
                    remSacc = t + rng.range(0.15f, 0.45f);
                    for (Spring& j : jel) j.v -= rng.range(0.1f, 0.25f);
                    if (remKind == 2 && rng.f01() < 0.5f) jolt(0.f, 0.f, -0.5f, -0.35f);  // a twitch
                }
                if (t >= remEnd) {
                    remOn = false;
                    remX = 0.f;
                    remNext = t + rng.range(25.f, 70.f);
                }
            }
        } else {
            remOn = false;
            remX = 0.f;
            remNext = std::max(remNext, t + 30.0);  // the first dream comes at least 30 s after it drops off
        }
        const bool face = remOn && (remKind == 1 || remKind == 3);
        dreamK += ((face ? 1.f : 0.f) - dreamK) * (1.f - std::exp(-dt / 0.4f));
    }

    // ---- holiday eyes
    // Which holiday a local day is (HOL_*), and in *began the day its holiday eyes came on. Ramadan and
    // the Eids go by the Islamic calendar in its arithmetic form (see pet_memory.h). Where the month waits
    // for the new moon to be sighted, Eid can come a day sooner than the arithmetic says, so its eyes
    // come on the day before too, the night the moon is looked for. The one-day holidays win over a day
    // of Ramadan; Eid wins over everything. To add a holiday, add a HOL_ value, a test here, and a
    // shape and colour in holidayShape and holidayColor.
    static int holidayOn(int32_t day, int32_t* began = nullptr) {
        int y, m, d, hy, hm, hd;
        int h = HOL_NONE;
        int32_t from = day;
        hijriFromDays(day + 1, hy, hm, hd);  // tomorrow's date, so the eve counts too
        if (hm == 10 && hd <= 4) {           // Eid al-Fitr: 1-3 Shawwal, the month after Ramadan, and its eve
            h = HOL_EID_FITR;
            from = daysFromHijri(hy, 10, 1) - 1;
        } else if (hm == 12 && hd >= 10 && hd <= 14) {  // Eid al-Adha: 10-13 Dhu al-Hijjah, and its eve
            h = HOL_EID_ADHA;
            from = daysFromHijri(hy, 12, 10) - 1;
        } else {
            civilFromDays(day, y, m, d);
            hijriFromDays(day, hy, hm, hd);
            if (m == 1 && d == 1) h = HOL_NEW_YEAR;                     // New Year's Day
            else if (m == 2 && d == 14) h = HOL_VALENTINE;              // Valentine's Day
            else if (m == 10 && d == 31) h = HOL_HALLOWEEN;             // Halloween
            else if (m == 12 && (d == 24 || d == 25)) h = HOL_CHRISTMAS, from = day - (d - 24);  // Christmas
            else if (hm == 9) h = HOL_RAMADAN, from = daysFromHijri(hy, 9, 1);  // the whole month
        }
        if (began) *began = from;
        return h;
    }
    int holidayToday() const {
        if (holidayPreview >= 0) return holidayPreview;
        if (!hasTime() || P()[P_PERS_HOLIDAYS] < 0.5f) return HOL_NONE;
        return holidayOn(localDay(memNow()));
    }
    // A day it throws a little party for, once each: New Year's Day, Christmas Day, and Eid (from 6pm the
    // evening before, once the new moon could have been seen). Returns the day the holiday's eyes came
    // on, which identifies the holiday so the party isn't repeated, or -1.
    int32_t partyOn(int32_t day, int hour) const {
        int32_t from;
        const int h = holidayOn(day, &from);
        if (h == HOL_NEW_YEAR) return from;
        if (h == HOL_CHRISTMAS) return day > from ? from : -1;
        if (h == HOL_EID_FITR || h == HOL_EID_ADHA) return day > from || hour >= 18 ? from : -1;
        return -1;
    }
    // Each holiday's pupil shape, in HOL_ order: none, star, heart, pumpkin, snowflake, crescent moon,
    // and an eight-point star for both Eids
    int holidayShape() const {
        static const int kShape[HOL_N] = {-1, 4, 3, kPupilPumpkin, kPupilSnowflake, kPupilMoon, kPupilEidStar, kPupilEidStar};
        return kShape[std::clamp(holidayNow, 0, HOL_N - 1)];
    }
    // The holiday pupils' colour. If it's too close to the eyes' own colour to show, a deeper shade, and
    // failing that a paler one.
    RGB holidayColor() const {
        if (holidayNow == HOL_VALENTINE) return heartColor();
        // gold stars, orange pumpkins, icy snowflakes, a pale gold moon, gold Eid stars (Valentine's
        // slot is unused: hearts use heartColor), and each one's deeper shade for eyes too close to it
        static const RGB kCol[HOL_N] = {{0, 0, 0},       {1.f, 0.82f, 0.3f},  {1.f, 0.5f, 0.1f},    {1.f, 0.5f, 0.1f},
                                        {0.93f, 0.97f, 1.f}, {1.f, 0.8f, 0.34f},  {1.f, 0.78f, 0.22f}, {1.f, 0.78f, 0.22f}};
        static const RGB kDeep[HOL_N] = {{0, 0, 0},          {0.62f, 0.4f, 0.02f}, {0.6f, 0.24f, 0.02f},
                                         {0.6f, 0.24f, 0.02f}, {0.13f, 0.32f, 0.78f}, {0.6f, 0.42f, 0.06f},
                                         {0.6f, 0.38f, 0.02f}, {0.6f, 0.38f, 0.02f}};
        const int h = std::clamp(holidayNow, 0, HOL_N - 1);
        const RGB c = kCol[h], e = unpack(P()[P_EYE_COLOR]);
        auto dist = [&](const RGB& a) {
            return std::sqrt((a.r - e.r) * (a.r - e.r) + (a.g - e.g) * (a.g - e.g) + (a.b - e.b) * (a.b - e.b));
        };
        if (dist(c) > 0.45f) return c;
        if (dist(kDeep[h]) > 0.45f) return kDeep[h];
        return {c.r + (1.f - c.r) * 0.6f, c.g + (1.f - c.g) * 0.6f, c.b + (1.f - c.b) * 0.6f};
    }
    // ---- the weather (pet_set_weather), shown on him Vector style
    int wxKind = PET_WEATHER_NONE, wxShow = PET_WEATHER_NONE;
    bool wxDay = true, wxShowDay = true;
    float wxTemp = 0.f;
    double wxT0 = -100.0, wxEnd = -100.0;
    int wxBolts = 0;
    float wxDropK = -1.f;  // (the last raindrop already checked for landing)
    Projector wxPr;        // the last frame's projection: where his eyes are, in face units
    static constexpr float kWxIn = 0.8f, kWxOut = 0.8f, kDropV = 2.4f;
    bool weatherShowing() const { return t < wxEnd; }
    static float wxDuration(int k) { return k == PET_WEATHER_THUNDER ? 8.f : k == PET_WEATHER_SNOW ? 8.f : 7.f; }
    void showWeather(int kind, bool day) {
        if (kind <= PET_WEATHER_NONE || kind >= PET_WEATHER_COUNT) return;
        wxShow = kind;
        wxShowDay = day;
        wxT0 = t;
        wxEnd = t + wxDuration(kind);
        wxBolts = 0;
        wxDropK = -1.f;
        wake("the weather");
        const float hold = wxDuration(kind) - 0.6f;
        auto lookUp = [&](float x, float y, float secs) {
            glanceSteps = 0;
            glance = {x, y};
            glanceUntil = t + secs;
        };
        switch (kind) {
            case PET_WEATHER_CLEAR:
                if (day) {
                    setTemp(PET_EXPR_HAPPY, hold);  // a happy squint up at the sun
                    lookUp(0.45f, 0.6f, 1.6f);
                } else {
                    lookUp(0.4f, 0.6f, 2.2f);  // a calm look up at the moon, a few stars
                    for (int i = 0; i < 4; i++) {
                        const float a = rng.range(0.35f, kPi - 0.35f), r = rng.range(0.65f, 0.95f);
                        spawnSparkle(V2{std::cos(a) * r, P()[P_LAYOUT_Y] + std::sin(a) * r}, rng.range(0.045f, 0.065f),
                                     rng.range(1.2f, 1.8f), 0.8f + 0.9f * (float)i);
                    }
                }
                break;
            case PET_WEATHER_CLOUDY:
                setTemp(PET_EXPR_ANNOYED, hold);
                lookUp(0.f, 0.65f, 1.4f);
                break;
            case PET_WEATHER_RAIN:
                setTemp(PET_EXPR_SAD, hold);
                lookUp(-0.1f, 0.6f, 1.2f);
                break;
            case PET_WEATHER_THUNDER:
                setTemp(PET_EXPR_SCARED, hold);
                break;
            case PET_WEATHER_SNOW:
                setTemp(PET_EXPR_JOY, hold);
                lookUp(0.1f, 0.6f, 1.8f);
                snowUntil = wxEnd - 1.2;
                break;
            case PET_WEATHER_FOG:
                setTemp(PET_EXPR_SLEEPY, hold);
                break;
            default:
                break;
        }
    }
    // His eyes as ellipses in face units (from their boxes last frame): where rain lands
    struct WxEye {
        float cx, cy, rx, ry;
    };
    void wxEyes(WxEye out[2]) const {
        for (int e = 0; e < 2; e++) {
            const Box& b = eye[e].box;
            const V2 a = wxPr.upright({(float)b.x0, (float)b.y0}), c = wxPr.upright({(float)b.x1, (float)b.y1});
            const float s = wxPr.scale > 0.f ? wxPr.scale : 1.f;
            const float x0 = (std::min(a.x, c.x) - wxPr.cx) / s, x1 = (std::max(a.x, c.x) - wxPr.cx) / s;
            const float y0 = (wxPr.cy - std::max(a.y, c.y)) / s, y1 = (wxPr.cy - std::min(a.y, c.y)) / s;
            out[e] = {0.5f * (x0 + x1), 0.5f * (y0 + y1), std::max(0.5f * (x1 - x0), 0.01f), std::max(0.5f * (y1 - y0), 0.01f)};
        }
    }
    float wxEyesTop(const WxEye* ey) const { return std::max(ey[0].cy + ey[0].ry, ey[1].cy + ey[1].ry); }
    // the top of whichever eye is under x (or far below)
    static float wxSurface(const WxEye* ey, float x) {
        float y = -1.4f;
        for (int e = 0; e < 2; e++) {
            const float u = (x - ey[e].cx) / ey[e].rx;
            if (std::fabs(u) < 0.95f) y = std::max(y, ey[e].cy + ey[e].ry * std::sqrt(1.f - u * u) - 0.01f);
        }
        return y;
    }
    // where the cloud is: slides in from the left, bobs, slides out to the right
    float wxCloudX() const {
        const float age = (float)(t - wxT0), left = (float)(wxEnd - t);
        if (age < kWxIn) return -1.6f * (1.f - easeOutCubic(age / kWxIn));
        if (left < kWxOut) return 1.6f * easeInCubic(1.f - left / kWxOut);
        return 0.04f * std::sin(0.9f * age);
    }
    static float easeOutCubic(float u) { u = clampf(u, 0.f, 1.f); return 1.f - (1.f - u) * (1.f - u) * (1.f - u); }
    static float easeInCubic(float u) { u = clampf(u, 0.f, 1.f); return u * u * u; }
    float wxCloudY(const WxEye* ey) const {  // (just above his eyes, kept inside the round glass)
        return std::min(wxEyesTop(ey) + 0.17f, 0.58f) + 0.015f * std::sin(1.7f * (float)(t - wxT0));
    }
    bool wxRains() const { return wxShow == PET_WEATHER_RAIN || wxShow == PET_WEATHER_THUNDER; }
    float wxDropEvery() const { return wxShow == PET_WEATHER_THUNDER ? 0.055f : 0.075f; }
    // raindrop k: when it leaves the cloud, and where (deterministic: a hash of k)
    static float wxHash(int k, int salt) {
        uint32_t h = (uint32_t)k * 2654435761u ^ (uint32_t)salt * 40503u;
        h ^= h >> 13;
        h *= 0x5bd1e995u;
        h ^= h >> 15;
        return (float)(h & 0xFFFF) / 65535.f;
    }
    void wxDrop(int k, const WxEye* ey, float& ts, float& x, float& y0, float& tHit, float& yHit) const {
        ts = kWxIn * 0.7f + (float)k * wxDropEvery() + 0.03f * wxHash(k, 7);
        const double at = wxT0 + ts;
        const float age = (float)(at - wxT0), left = (float)(wxEnd - at);
        float cx = 0.04f * std::sin(0.9f * age);  // (the cloud's x when it let go of it)
        if (age < kWxIn) cx = -1.6f * (1.f - easeOutCubic(age / kWxIn));
        if (left < kWxOut) cx = 1.6f * easeInCubic(1.f - left / kWxOut);
        x = cx + 0.78f * (wxHash(k, 1) - 0.5f);
        y0 = wxCloudY(ey) - 0.1f;
        yHit = wxSurface(ey, x);
        tHit = ts + (y0 - yHit) / kDropV;
    }

    void weatherStep() {  // (it only shows the weather when it's asked: triple-press BOOT)
        if (weatherShowing()) {
            if (asleep || revealing()) wxEnd = t;  // (dropped off: it stops)
            WxEye ey[2];
            wxEyes(ey);
            if (wxRains()) {  // drops landing on its eyes: a little squish
                const float age = (float)(t - wxT0);
                const int last = (int)((age - kWxIn * 0.7f) / wxDropEvery());
                for (int k = std::max(0, last - 40); k <= last; k++) {
                    if ((float)k <= wxDropK) continue;
                    float ts, x, y0, th, yh;
                    wxDrop(k, ey, ts, x, y0, th, yh);
                    if (th > age) continue;
                    wxDropK = (float)k;
                    if (yh > -1.3f && ts < (float)(wxEnd - wxT0) - kWxOut) {
                        const int e = std::fabs(x - ey[0].cx) < std::fabs(x - ey[1].cx) ? 0 : 1;
                        jel[e].v -= 0.35f;
                        if (wxHash(k, 3) < 0.12f && std::max(blink[0], blink[1]) < 0.02f) blinkStart = t;  // (one in the eye: a blink; never mid-blink, which would pop it open)
                    }
                }
            }
            if (wxShow == PET_WEATHER_THUNDER) {  // each bolt: a jolt
                const int n = (int)(((float)(t - wxT0) - 1.2f) / 2.4f) + 1;
                if (n > wxBolts && t - wxT0 > 1.2 && t < wxEnd - kWxOut) {
                    wxBolts = n;
                    shiverUntil = t + 0.5;
                    shiverAmt = 0.6f;
                    splat(1.2f);
                }
            }
        }
    }

    // Its shapes for this frame (face units in, pixels out), in buildUi. Drawn like the rest of
    // him: soft, round, two-tone, with squash and stretch.
    static float easeOutBack(float u) {
        u = clampf(u, 0.f, 1.f);
        const float c = 1.7f, v = u - 1.f;
        return 1.f + (c + 1.f) * v * v * v + c * v * v;
    }
    template <typename ToPx>
    void buildWeather(const ToPx& toPx, Box& box) {
        ui.nWxPts = ui.nWx = 0;
        if (!weatherShowing()) return;
        WxEye ey[2];
        wxEyes(ey);
        const float age = (float)(t - wxT0), left = (float)(wxEnd - t);
        const float fade = std::min(clampf(age / 0.25f, 0.f, 1.f), clampf(left / 0.3f, 0.f, 1.f));
        auto shape = [&](int nc, int n, uint32_t col, float a) -> V2* {
            if (ui.nWx >= UiScene::kWxShapes || ui.nWxPts + nc * n > UiScene::kWxPts || a <= 0.01f) return nullptr;
            ui.wx[ui.nWx++] = {ui.nWxPts, n, nc, a, col};
            V2* out = ui.wxPts + ui.nWxPts;
            ui.nWxPts += nc * n;
            return out;
        };
        auto finish = [&](const V2* pts, int nc, int n) {
            for (int c = 0; c < nc; c++) {
                const Contour cs{pts + c * n, n};
                box = unite(box, contourBounds(&cs, 1));
            }
        };
        // an ellipse, turned by rot (n points)
        auto blob = [&](V2* out, int n, V2 c, float rx, float ry, float rot = 0.f, bool rev = false) {
            const float cr = std::cos(rot), sr = std::sin(rot);
            for (int i = 0; i < n; i++) {
                const float a = kTau * (float)(rev ? n - 1 - i : i) / (float)n;
                const V2 q{std::cos(a) * rx, std::sin(a) * ry};
                out[i] = toPx(c + V2{q.x * cr - q.y * sr, q.x * sr + q.y * cr});
            }
        };
        // A cloud: round puffs filled as one, a shadowed base with a lit top over it. (sx, sy):
        // its squash and stretch.
        auto cloud = [&](V2 c, float s, float sx, float sy, uint32_t base, uint32_t lit, float a) {
            static const float kPuff[6][3] = {{-0.31f, -0.04f, 0.15f}, {-0.13f, 0.07f, 0.2f}, {0.09f, 0.1f, 0.22f},
                                              {0.3f, -0.02f, 0.16f},   {0.0f, -0.07f, 0.18f}, {-0.18f, -0.08f, 0.14f}};
            for (int layer = 0; layer < 2; layer++) {
                V2* out = shape(6, 18, layer ? lit : base, a);
                if (!out) return;
                for (int i = 0; i < 6; i++) {
                    // the lit layer: the same puffs, smaller and raised (so the base shows underneath)
                    const float k = layer ? 0.8f : 1.f, lift = layer ? 0.035f + 0.02f * kPuff[i][2] : 0.f;
                    const V2 o{kPuff[i][0] * s * sx, (kPuff[i][1] * s + lift) * sy};
                    blob(out + i * 18, 18, c + o, kPuff[i][2] * s * k * sx, kPuff[i][2] * s * k * sy);
                }
                finish(out, 6, 18);
            }
        };
        // where the cloud is and its squash: in with a little overshoot (stretched as it goes), a
        // gentle breathing bob, then off
        float cx = wxCloudX(), sx = 1.f, sy = 1.f;
        if (age < kWxIn + 0.35f) {
            const float u = age / (kWxIn + 0.35f);
            cx = -1.6f * (1.f - easeOutBack(u));
            const float v = std::fabs(1.6f * (easeOutBack(std::min(u + 0.03f, 1.f)) - easeOutBack(u)));
            sx = 1.f + std::min(v * 6.f, 0.18f), sy = 1.f / sx;
        } else if (left < kWxOut) {
            const float u = 1.f - left / kWxOut;
            sx = 1.f + 0.15f * u, sy = 1.f / sx;
        } else {
            const float b = std::sin(1.7f * age);
            sx = 1.f + 0.03f * b, sy = 1.f - 0.035f * b;
        }
        const float cy = wxCloudY(ey);
        switch (wxShow) {
            case PET_WEATHER_CLOUDY: {
                cloud({cx, cy}, 1.f, sx, sy, 0xC6CDD8u, 0xF1F4F8u, fade);
                break;
            }
            case PET_WEATHER_RAIN:
            case PET_WEATHER_THUNDER: {
                const bool storm = wxShow == PET_WEATHER_THUNDER;
                const int last = (int)((age - kWxIn * 0.7f) / wxDropEvery());
                for (int k = std::max(0, last - 40); k <= last; k++) {
                    float ts, x, y0, th, yh;
                    wxDrop(k, ey, ts, x, y0, th, yh);
                    if (ts > age || ts > (float)(wxEnd - wxT0) - kWxOut) continue;
                    if (age < th) {  // falling: a teardrop, point up, stretched a little by its speed
                        const float hy = y0 - kDropV * (age - ts);
                        if (hy < -1.3f) continue;
                        V2* out = shape(1, 16, 0x7EBEFFu, 0.95f * fade);
                        if (!out) break;
                        const float r = 0.022f, st = 1.7f, slx = x + sl_(hy, y0);
                        for (int i = 0; i < 16; i++) {
                            const float a = kTau * (float)i / 16.f;  // (a = 0 at the point, on top)
                            const float sh = std::pow(std::fabs(std::sin(0.5f * a)), 1.2f);
                            out[i] = toPx({slx + r * std::sin(a) * sh - 0.18f * r * st * std::cos(a), hy + r * st * std::cos(a)});
                        }
                        finish(out, 1, 16);
                    } else if (age < th + 0.35f && yh > -1.3f) {  // landed: a flattening splat, droplets out and back down
                        const float u = (age - th) / 0.35f, xs = x + sl_(yh, y0);
                        V2* splat = shape(1, 14, 0x9CCEFFu, (1.f - u) * 0.8f * fade);
                        if (splat) {
                            blob(splat, 14, {xs, yh + 0.006f}, 0.02f + 0.05f * u, 0.012f * (1.f - u) + 0.004f);
                            finish(splat, 1, 14);
                        }
                        V2* out = shape(3, 12, 0xB4DCFFu, (1.f - u * u) * fade);
                        if (!out) break;
                        for (int j = 0; j < 3; j++) {
                            const float dir = (float)(j - 1), sp = j == 1 ? 0.02f : 0.11f;
                            const float dx = dir * sp * u, dy = (j == 1 ? 0.13f : 0.09f) * u - 0.32f * u * u;
                            blob(out + j * 12, 12, {xs + dx, yh + 0.012f + dy}, 0.011f, 0.013f);
                        }
                        finish(out, 3, 12);
                    }
                }
                if (storm) {  // a bolt from the cloud (a glow round it), and the sky lighting up
                    const float since = age - 1.2f;
                    const float f = since >= 0.f ? std::fmod(since, 2.4f) : -1.f;
                    if (f >= 0.f && f < 0.18f && left > kWxOut) {
                        static const float kBolt[7][2] = {{-0.02f, 0.f},  {0.13f, 0.f},   {0.04f, -0.21f}, {0.14f, -0.21f},
                                                          {-0.09f, -0.56f}, {-0.01f, -0.3f}, {-0.11f, -0.3f}};
                        const float bx = cx + 0.14f * (wxHash((int)(since / 2.4f), 5) - 0.5f), by = cy - 0.12f;
                        const float flick = f < 0.05f ? 1.f : f < 0.09f ? 0.45f : 1.f;  // (it flickers)
                        for (int layer = 0; layer < 2; layer++) {
                            const float k = layer ? 1.f : 1.35f;
                            V2* out = shape(1, 7, layer ? 0xFFF1A6u : 0xFFD24Du, (layer ? 1.f : 0.3f) * flick * fade);
                            if (!out) continue;
                            for (int i = 0; i < 7; i++) out[i] = toPx({bx + (kBolt[i][0] - 0.02f) * k, by + kBolt[i][1] * k});
                            finish(out, 1, 7);
                        }
                    }
                    if (f >= 0.f && f < 0.14f && left > kWxOut) {
                        V2* out = shape(1, 4, 0xE8EEFFu, 0.24f * (1.f - f / 0.14f) * fade);
                        if (out) {
                            const float r = 1.6f;
                            out[0] = toPx({-r, -r}), out[1] = toPx({r, -r}), out[2] = toPx({r, r}), out[3] = toPx({-r, r});
                            finish(out, 1, 4);
                        }
                    }
                }
                if (storm) cloud({cx, cy}, 1.05f, sx, sy, 0x3E4453u, 0x666E80u, fade);
                else cloud({cx, cy}, 1.05f, sx, sy, 0x8C96A6u, 0xB6BECBu, fade);
                break;
            }
            case PET_WEATHER_CLEAR: {
                const float out_ = easeInCubic(1.f - left / kWxOut);
                const V2 c{0.42f, std::min(wxEyesTop(ey) + 0.28f, 0.56f) + 0.9f * out_};
                const float pop = easeOutBack(age / 0.55f);  // (it pops in, a little too big, and settles)
                if (wxShowDay) {
                    for (int g = 0; g < 2; g++) {  // a soft glow: two faint, widening rings of warm light
                        V2* glow = shape(1, 24, 0xFFB43Cu, (g ? 0.07f : 0.1f) * fade);
                        if (!glow) break;
                        const float r = (g ? 0.31f : 0.25f) * pop;
                        blob(glow, 24, c, r, r);
                        finish(glow, 1, 24);
                    }
                    V2* rays = shape(10, 10, 0xFFE07Au, fade);  // rounded rays, breathing as they turn
                    if (rays) {
                        const float spin = 0.3f * age;
                        for (int i = 0; i < 10; i++) {
                            const float a = spin + kTau * (float)i / 10.f;
                            const float len = (0.05f + 0.012f * std::sin(2.6f * age + 1.7f * (float)i)) * pop;
                            const V2 at = c + V2{std::cos(a), std::sin(a)} * ((0.205f + 0.5f * len) * pop);
                            blob(rays + i * 10, 10, at, len, 0.022f * pop, a);
                        }
                        finish(rays, 10, 10);
                    }
                    V2* disc = shape(2, 24, 0xFFC93Au, fade);
                    if (disc) {
                        const float sq = 1.f + 0.04f * std::sin(2.2f * age);
                        blob(disc, 24, c, 0.15f * pop * sq, 0.15f * pop / sq);
                        blob(disc + 24, 24, c + V2{-0.035f, 0.04f} * pop, 0.075f * pop, 0.06f * pop, 0.5f);  // (a highlight)
                        finish(disc, 1, 24);
                        ui.wx[ui.nWx - 1].nc = 1;
                        V2* hi = shape(1, 24, 0xFFE99Au, 0.8f * fade);
                        if (hi) {
                            std::memcpy(hi, disc + 24, sizeof(V2) * 24);
                            finish(hi, 1, 24);
                        }
                    }
                } else {  // a crescent moon, a faint glow round it
                    V2* glow = shape(1, 24, 0xF4EFD2u, 0.06f * fade);
                    if (glow) {
                        blob(glow, 24, c, 0.22f * pop, 0.22f * pop);
                        finish(glow, 1, 24);
                    }
                    V2* moon = shape(2, 24, 0xF6F1D6u, fade);
                    if (moon) {
                        blob(moon, 24, c, 0.13f * pop, 0.13f * pop);
                        blob(moon + 24, 24, c + V2{0.06f, 0.045f} * pop, 0.11f * pop, 0.11f * pop, 0.f, true);
                        finish(moon, 2, 24);
                    }
                }
                break;
            }
            case PET_WEATHER_FOG: {
                // wisps: soft overlapping layers, each drifting its own way, thicker in the middle
                for (int i = 0; i < 4; i++) {
                    const float y = 0.5f * (ey[0].cy + ey[1].cy) + 0.13f * ((float)i - 1.5f) + 0.025f * std::sin(0.7f * age + 2.f * (float)i);
                    const float x = (i & 1 ? -1.f : 1.f) * 0.3f * std::sin(0.3f * age + 1.1f * (float)i);
                    for (int layer = 0; layer < 3; layer++) {
                        V2* w = shape(1, 20, 0xD5DAE2u, 0.15f * fade);
                        if (!w) break;
                        const float k = 1.f - 0.25f * (float)layer;
                        blob(w, 20, {x + 0.06f * (float)layer * (i & 1 ? 1.f : -1.f), y}, 0.95f * k, 0.09f * k, 0.03f * std::sin(0.5f * age + (float)i));
                        finish(w, 1, 20);
                    }
                }
                break;
            }
            default:
                break;
        }
    }
    static float sl_(float yh, float y0) { return 0.18f * (yh - y0); }

    void holidayStep() {
        holidayNow = holidayToday();
        if (holidayNow != lastHoliday) {  // a holiday begins (or ends): its pupils pop into the new shape
            holidaySwapAt = t;
            if (holidayNow && !asleep && !revealing() && !fireworksOn()) sparkleBurst(0.5f, 0.9f, 7, 0.07f);
            lastHoliday = holidayNow;
            holidayFxNext = t + rng.range(8.f, 16.f);
        }
        if (!holidayNow || t < holidayFxNext || revealing() || peek != PEEK_NONE) return;
        holidayFxNext = t + rng.range(25.f, 50.f);
        // every 25-50 s on the day, something festive. Christmas: a little snowfall, even while it sleeps
        if (holidayNow == HOL_CHRISTMAS) snowUntil = t + rng.range(7.f, 11.f);
        if (asleep) return;
        if (holidayNow == HOL_NEW_YEAR) {  // fireworks
            sparkleBurst(0.3f, 0.9f, 9, 0.08f);
            sparkleBurst(0.4f, 0.95f, 7, 0.07f);
        }
        if (holidayNow == HOL_VALENTINE) heartsUntil = t + 2.5f;
        if (holidayNow == HOL_RAMADAN) {  // at night, a few stars twinkle softly in the sky above it, one by one
            const int hr = hasTime() ? localHour(memNow()) : 12;
            if (hr >= 18 || hr < 5)
                for (int i = 0; i < 3; i++) {
                    const float a = rng.range(0.2f, kPi - 0.2f), r = rng.range(0.62f, 0.95f);
                    spawnSparkle(V2{std::cos(a) * r, P()[P_LAYOUT_Y] + std::sin(a) * r}, rng.range(0.05f, 0.07f),
                                 rng.range(1.1f, 1.6f), 0.9f * (float)i + rng.range(0.f, 0.4f));
                }
        }
        if (holidayNow == HOL_EID_FITR || holidayNow == HOL_EID_ADHA) {  // a shower of sparkles, all around
            sparkleBurst(0.35f, 0.9f, 8, 0.075f);
            sparkleBurst(0.5f, 0.95f, 6, 0.06f, 0.5f);
        }
    }

    // ---- New Year's fireworks: at the stroke of midnight by its own clock, a little show in the sky
    // behind it (kFwShow). It wakes up for it and watches (kFireworks). pet_play_fireworks puts on a show
    // at any time (fwPending), which is handy for seeing it without waiting a year.
    struct Firework {
        double born = -100.0;  // when its rocket goes up
        V2 from, at;
        float rise = 0.8f, size = 0.3f, spin = 0.f;
        int kind = 0, col = 0;
        uint32_t seed = 0;
        bool launched = true, popped = true;
    } fireworks[kFwShots];
    int32_t fwDay = -1, fwWokeDay = -1;  // the New Year's Day it did the show for, and the one it woke up for
    double fwPending = -1.0;             // a show asked for: when its first bang is
    static constexpr int kFwColors = 6;
    int fireworksOn() const {
        int n = 0;
        for (const Firework& f : fireworks) n += t >= f.born && t < f.born + f.rise + (f.kind ? 2.1f : 1.5f);
        return n;
    }
    void startFireworks(double first) {
        const float side = rng.f01() < 0.5f ? -1.f : 1.f, y0 = P()[P_LAYOUT_Y];
        const int c0 = (int)(rng.f01() * (float)kFwColors);
        for (int i = 0; i < kFwShots; i++) {
            const FwShot& sh = kFwShow[i];
            Firework& f = fireworks[i];
            f.born = first + sh.at - sh.rise;
            f.at = {side * sh.x, y0 + sh.y};
            f.from = {0.7f * f.at.x + rng.range(-0.12f, 0.12f), -1.2f};  // launched from below the screen
            f.rise = sh.rise;
            f.size = sh.size;
            f.kind = sh.kind;
            f.col = sh.kind ? (i & 1) * 5 : (c0 + i) % kFwColors;  // willows are gold or orange; the rest cycle through
            f.spin = rng.range(0.f, kTau);
            f.seed = rng.next();
            f.launched = f.popped = false;
        }
        lastActivity = t;
        holidayFxNext = std::max(holidayFxNext, first + 40.0);  // the day's own sparkles can wait till after
        if (peek != PEEK_NONE || ringing || dizzy > 0.05f) return;  // busy: the show goes on without him watching
        if (asleep) wake("fireworks");
        playSequence(kFireworks, SEQ_N(kFireworks));
        seqStart = first - kFwLead;
        seqSide = side;
        seqMirrors = true;
    }
    void fireworksStep() {
        if (hasTime() && P()[P_PERS_HOLIDAYS] > 0.5f) {  // the stroke of midnight, New Year's Eve
            const double now = memNow(), into = std::fmod(now + tzMin * 60.0, 86400.0);
            const double toMidnight = 86400.0 - (into < 0.0 ? into + 86400.0 : into);
            const int32_t next = localDay(now) + 1;
            int y, m, d;
            civilFromDays(next, y, m, d);
            if (toMidnight < 15.0 && m == 1 && d == 1) {
                if (fwWokeDay != next) {  // it wakes up for it
                    fwWokeDay = next;
                    if (asleep) wake("New Year's midnight");
                    else lastActivity = t;
                }
                if (fwDay != next && toMidnight <= kFwLead) {  // start early enough that the first bangs right on midnight
                    fwDay = next;
                    startFireworks(t + toMidnight);
                }
            }
        }
        if (fwPending > 0.0 && t >= fwPending - kFwLead) {
            startFireworks(fwPending);
            fwPending = -1.0;
        }
        const bool watching = seq == kFireworks;
        for (Firework& f : fireworks) {
            if (!f.launched && t >= f.born) {
                f.launched = true;
                if (f.seed % 3u != 0u) sound(SND_WHISTLE, 0.f, 0.55f + 0.25f * f.size, f.rise);  // two in three whistle on the way up
                if (watching) {  // its pupils follow the rocket up; its head turns a little after it
                    eyesFrom = bitEyes();
                    eyesTo = {clampf(1.3f * f.at.x, -1.f, 1.f), 1.1f};
                    eyesT0 = t;
                    eyesDur = 0.85f * f.rise;
                    arcOn = false;
                    seqLook = {0.3f * f.at.x, -0.62f};
                    seqLookG.go(seqLookOn ? seqLookG.at(t) : lastTarget, seqLook, t, f.rise);
                    seqLookOn = true;
                }
            }
            if (!f.popped && t >= f.born + f.rise) {  // bang
                f.popped = true;
                lastActivity = t;
                buzz(std::min(1.f, 0.25f + f.size), 0.05f);
                sound(SND_BANG, 0.f, clampf(0.3f + 1.2f * f.size, 0.5f, 1.f));  // the bigger, the louder
                if (f.kind) sound(SND_CRACKLE, 0.35f, 0.8f, 1.5f);                // a willow crackles as it falls
                // a jump at the big ones, a flinch at the small (not the first: kFireworks has its own)
                if (watching && t - seqStart > kFwLead + 0.3f) bounce.v += f.size > 0.4f ? 1.f : -0.45f;
            }
        }
    }

    // ---- friends: another Hex nearby (see pet_friend_near)
    // How the two find each other is up to the host; the engine only sends and receives short text
    // messages (say() queues them, the host carries them across). What they get up to:
    //  - they work out which side of each other they are: one calls out with a "ting" and the other
    //    hears which way it came from, using its two mics
    //  - a hello, and glances across at each other now and then
    //  - every minute or so, a game. The one with the lower id proposes and the other says yes or no:
    //    its eyes fly over to visit and play on the friend's screen (out of one screen's edge and in at
    //    the facing edge of the other, leaving a trail of sparkles), or it invites the friend over;
    //    they swap eye colours for a bit; or one does a trick and the other copies it.
    // Everything's scripted beat by beat below. fr.beat counts the beats done, a is the seconds since
    // the play started, and s is the side the friend is on (+1: our right).
    enum { FR_IDLE, FR_VISITING, FR_RETURNING, FR_HOSTING, FR_SWAP, FR_COPY, FR_HELLO };
    enum { PLAY_VISIT = 1, PLAY_INVITE, PLAY_SWAP, PLAY_COPY };
    enum { GAME_BOOP, GAME_STARE, GAME_ORBIT, GAME_N };
    enum { EZ_INOUT, EZ_IN, EZ_OUT };  // a move's easing: a scoot (in and out), a launch (gathering speed), an arrival (slowing)
    // The stage: the whole pair of eyes moved and shrunk, to share the screen with a guest or to fly off
    // visiting. stageP is where they are (face units, 0,0 the usual place) and stageKk their scale. A
    // Move takes them from one place and size to another, eased, maybe on a little arc, stretched along
    // the way they're going and landing with a squash of size `land`.
    struct Move {
        V2 from, to;
        float k0 = 1.f, k1 = 1.f, dur = 0.01f, arc = 0.f, land = 0.f;
        int ease = EZ_INOUT;
        double t0 = -100.0;
        bool landed = true;
    } mv;
    V2 stageP, stageVel;
    float stageKk = 1.f;
    Spring pressSq;           // squished from the side, pressed up against a friend's eyes
    float pressTo = 0.f;
    double zapAt = -100.0;   // when the pupils last popped for a colour swap's zap
    pet* guest = nullptr;    // a friend's eyes, visiting this screen
    bool guestBehind = false;  // dancing round each other, the guest is at the back, so it's drawn first
    struct Friend {
        uint32_t id = 0;
        bool near = false, hasLook = false, hello = false, swapSent = false, sideKnown = false, sideTold = false;
        double seenAt = -100.0, nextPlay = 0.0, askedAt = -100.0, playT0 = -100.0, copyAt = -1.0, nextPeek = 0.0;
        double listenFrom = -1.0, listenUntil = -1.0, chirpAt = -1.0, lastChirp = -1000.0;
        double roomAt = -100.0;  // when it made room for a visit that's on its way
        float side = 1.f;  // which side of us it is (+1: our right)
        float heardX = 0.f, heardS = 0.f;
        float look[P_COUNT];
        int play = FR_IDLE, asked = 0, beat = 0, copyBit = -1, rounds = 0;
        bool guestBlinks = false;  // who loses the staring contest: the guest, or us
        int games[3] = {0, GAME_ORBIT, 1}, game = 0;  // a visit's three games, in order, and which one's on
        double gameT0 = 0.0;
        uint32_t swapEye = 0, swapPupil = 0;
    } fr;
    char outbox[8][160];  // messages for the friend, waiting for the host to collect them
    int outHead = 0, outTail = 0;

    uint32_t myId() const { return mem.seed ? mem.seed : 1u; }
    void say(const char* fmt, ...) {
        if (outHead - outTail >= 8) return;  // full: the host isn't collecting them, so drop this one
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(outbox[outHead % 8], sizeof(outbox[0]), fmt, ap);
        va_end(ap);
        outHead++;
    }
    bool friendFree() const {  // free to play: awake, not busy with something of its own
        return autoMode && !asleep && (seq == nullptr || (bit >= 0 && bitAuto)) && peek == PEEK_NONE && !ringing &&
               !dancing && dizzy < 0.05f && !listening && !sn.down && t >= battUntil && !fireworksOn() && !sliding();
    }

    // -- which side the friend is on. A manual setting (P_PERS_FRIENDSIDE: 1 left, 2 right) wins;
    // otherwise it's what it heard, what the friend told it, or a guess
    void setSide(float s, bool heard) {
        const int manual = (int)(P()[P_PERS_FRIENDSIDE] + 0.5f);
        fr.side = manual == 1 ? -1.f : manual == 2 ? 1.f : (s < 0.f ? -1.f : 1.f);
        if (heard) fr.sideKnown = true;
    }
    void chirp(bool answer) {  // a call to the friend, who listens for which way it came from
        say("chirp %d", answer ? 1 : 0);
        sound(SND_TING, 0.15f);
        fr.lastChirp = t;
    }
    void glanceAcross(float hold) {  // eye contact, screen to screen
        glance = {fr.side * 0.88f, 0.04f};
        glanceSteps = 0;
        glanceUntil = t + hold;
    }

    // -- moving about the stage (this pet, or the guest when called on it)
    void moveTo(float x, float y, float k, float dur, float arc, float land = 0.f, int ease = EZ_INOUT) {
        mv.ease = ease;
        mv.from = stageP;
        mv.k0 = stageKk;
        mv.to = {x, y};
        mv.k1 = k;
        mv.t0 = t;
        mv.dur = std::max(dur, 0.01f);
        mv.arc = arc;
        mv.land = land;
        mv.landed = false;
    }
    void place(float x, float y, float k) {  // straight there this frame, no easing: for a dance that moves it every frame
        mv.from = mv.to = {x, y};
        mv.k0 = mv.k1 = k;
        mv.t0 = t;
        mv.dur = 0.01f;
        mv.arc = 0.f;
        mv.landed = true;
    }
    static float easeOf(int kind, float u) {
        switch (kind) {
            case EZ_IN: return u * u * u;  // gathering speed: off it goes
            case EZ_OUT: {                 // slowing to a stop as it comes in
                const float v = 1.f - u;
                return 1.f - v * v * v * v;
            }
            default: return u < 0.5f ? 4.f * u * u * u : 1.f - 4.f * (1.f - u) * (1.f - u) * (1.f - u);  // in and out
        }
    }
    void stageStep(float dt) {
        const V2 prev = stageP;
        const float u = clampf((float)((t - mv.t0) / mv.dur), 0.f, 1.f), e = easeOf(mv.ease, u);
        stageP = mv.from + (mv.to - mv.from) * e + V2{0.f, mv.arc * 4.f * e * (1.f - e)};  // the arc peaks at `arc` halfway
        stageKk = lerpf(mv.k0, mv.k1, e);
        if (dt > 0.f) stageVel = (stageP - prev) * (1.f / dt);
        pressSq.step(dt, pressTo, 3.f, 0.32f);
        if (u >= 1.f && !mv.landed) {  // touchdown
            mv.landed = true;
            if (mv.land != 0.f) {
                bounce.v -= mv.land;
                for (Spring& j : jel) j.v -= 0.4f * mv.land;
            }
        }
    }
    V2 stageEyes() const { return stageP + V2{0.f, P()[P_LAYOUT_Y] * stageKk}; }  // where its eyes are on the screen
    void trail() {  // a sparkle left behind where its eyes are, flying
        spawnSparkle(stageEyes() + V2{rng.range(-0.06f, 0.06f), rng.range(-0.08f, 0.08f)}, rng.range(0.05f, 0.08f),
                     rng.range(0.3f, 0.45f));
    }
    // -- the pose and gaze while it plays. It's on the carrier sequence, and these set the sequence's
    // pose and look directly, the way keys would
    void carrier() {
        if (seq != kFriendCarrier) {
            if (seq) endSeq();
            playSequence(kFriendCarrier, SEQ_N(kFriendCarrier));
        }
        seqStart = t;  // restarted every call, so it never runs out mid-game
    }
    void act(int expr, float speed = 2.f) {
        seqExpr = expr;
        seqSpeed = speed;
    }
    void lookTo(float x, float y, float dur = 0.2f) {
        seqLook = {x, y};
        seqLookG.go(seqLookOn ? seqLookG.at(t) : lastTarget, seqLook, t, dur);
        seqLookOn = true;
    }
    void lookAtPet(const pet* other) {  // eye contact on a shared screen: right at the other's eyes
        const V2 d = other->stageP - stageP;
        V2 l = d * (0.7f / std::max(stageKk, 0.2f));
        const float n = len(l);
        if (n > 1.f) l = l * (1.f / n);
        lookTo(l.x, 0.85f * l.y + 0.02f, 0.1f);
    }
    void tilt(float deg) { momRoll = deg; }
    void hopUp(float v) { bounce.v += v; }
    void splat(float v) {  // squashed, both eyes their own way a little
        bounce.v -= v;
        jel[0].v -= 0.5f * v;
        jel[1].v -= 0.4f * v;
    }
    void sparkAt(V2 at, int n, float size = 0.055f) {
        for (int i = 0; i < n; i++) {
            const float an = kTau * (float)i / (float)n + rng.range(-0.3f, 0.3f), r = rng.range(0.06f, 0.2f);
            spawnSparkle(at + V2{std::cos(an) * r, std::sin(an) * r}, size * rng.range(0.8f, 1.2f), rng.range(0.35f, 0.55f),
                         rng.range(0.f, 0.08f));
        }
    }
    void finishPlay(double nextIn = -1.0) {
        if (fr.play == FR_HOSTING && guest && std::fabs(guest->stageP.x) < 1.5f) {  // never leave the guest stranded on our screen
            guest->moveTo(fr.side * 1.6f, 0.3f, 0.5f, 0.3f, 0.12f);
            say("visit back");
            moveTo(0.f, 0.f, 1.f, 0.4f, 0.05f, 0.5f);
        }
        fr.play = FR_IDLE;
        fr.nextPlay = t + (nextIn > 0.0 ? nextIn : rng.range(40.f, 80.f));
        if (seq == kFriendCarrier) endSeq();
        momRoll = 0.f;
        momLean = 1.f;
        pressTo = 0.f;
        seqLookOn = false;
        guestBehind = false;
    }

    // Sends its look to the friend as "look key=value ..." lines that fit a message (about 150
    // characters each), then "look end"
    void sendLook() {
        char line[160];
        int n = std::snprintf(line, sizeof line, "look");
        for (int i = 0; i < P_COUNT; i++) {
            if (!isLookParam(i)) continue;
            char kv[48];
            const int k = std::snprintf(kv, sizeof kv, " %s=%.9g", kParams[i].key, cur[i]);
            if (n + k >= 150) {
                say("%s", line);
                n = std::snprintf(line, sizeof line, "look");
            }
            std::memcpy(line + n, kv, (size_t)k + 1);
            n += k;
        }
        say("%s", line);
        say("look end");
    }
    void friendNear(uint32_t id, bool near) {
        if (P()[P_PERS_FRIENDS] < 0.5f) near = false;  // friends switched off in Personality
        if (!near) {
            if (fr.near && fr.id == id) friendGone();
            return;
        }
        if (!fr.near || fr.id != id) {  // someone new: who it is, its look, and hello
            if (fr.near) friendGone();
            fr = Friend{};
            fr.id = id;
            fr.near = true;
            setSide(myId() < id ? 1.f : -1.f, false);  // a guess, till it hears where it is
            fr.hello = true;
            fr.nextPlay = t + rng.range(15.f, 30.f);
            fr.nextPeek = t + rng.range(10.f, 20.f);
            for (int i = 0; i < P_COUNT; i++) fr.look[i] = cur[i];
            sendLook();
        }
        fr.seenAt = t;
    }
    void friendGone() {  // out of reach: whatever they were up to ends nicely
        if (fr.play == FR_VISITING) comeHome();
        else if (fr.play == FR_HOSTING) {
            fr.beat = 100;  // straight to goodbye
            fr.gameT0 = t;
            fr.game = 3;
        } else if (fr.play != FR_RETURNING) finishPlay();
        fr.near = false;
    }

    // -- a visit, from the visitor's side: a look at where it's going, a wind-up, and it leaps off the
    // edge facing the friend, gathering speed, leaving a trail of sparkles. It says "visit go" just as it
    // leaves the screen, so the friend can bring it in at its facing edge right then, at the same height,
    // slowing to a stop. Later it comes home the same way, the other way round.
    void startVisit() {
        carrier();
        fr.play = FR_VISITING;
        fr.playT0 = t;
        fr.beat = 0;
        act(XP_WHEE, 3.f);
        lookTo(fr.side * 0.9f, 0.12f, 0.15f);
        head[1].v += 1.5f;  // perks up
    }
    void visitStep(float a) {
        const float s = fr.side;
        if (fr.beat == 0 && a > 0.3f) {  // the wind-up: down and back, away from where it's off to
            fr.beat = 1;
            moveTo(-s * 0.13f, -0.1f, 0.95f, 0.32f, 0.f, 0.f, EZ_OUT);
            splat(1.1f);
            tilt(s * 7.f);  // leaning back
        }
        if (fr.beat == 1 && a > 0.66f) {  // ...and away, gathering speed, leaning into it
            fr.beat = 2;
            say("visit soon %d", (int)-s);  // so the friend makes room: it's on its way
            moveTo(s * 2.f, 0.26f, 0.85f, 0.42f, 0.05f, 0.f, EZ_IN);
            hopUp(1.2f);
            tilt(-s * 11.f);
            buzz(0.4f, 0.04f);
        }
        if (fr.beat >= 2 && fr.beat <= 4 && a > 0.86f + 0.05f * (float)(fr.beat - 2)) {
            fr.beat++;
            trail();
        }
        if (fr.beat == 5 && a > 1.06f) {  // off the edge: now it's on the friend's screen
            fr.beat = 6;
            say("visit go %d", (int)-s);
        }
        if (a > 25.f) comeHome();  // no word back from the friend in 25 s: home anyway
        lastActivity = t;
    }
    void comeHome() {  // in at the edge facing the friend, slowing, and down with a splat
        carrier();
        fr.play = FR_RETURNING;
        fr.playT0 = t;
        fr.beat = 0;
        const float s = fr.side;
        stageP = {s * 1.95f, 0.26f};
        stageKk = 0.85f;
        place(stageP.x, stageP.y, stageKk);
        moveTo(-s * 0.06f, -0.02f, 1.f, 0.6f, 0.04f, 1.2f, EZ_OUT);  // slowing, and overshooting the middle a touch
        act(XP_WHEE, 3.f);
        lookTo(-s * 0.4f, 0.f, 0.2f);
        tilt(s * 10.f);  // leaning the way it's going
    }
    void returnStep(float a) {
        const float s = fr.side;
        if (fr.beat <= 2 && a > 0.04f + 0.06f * (float)fr.beat) {  // the trail, in
            fr.beat++;
            trail();
        }
        if (fr.beat == 2 && a > 0.3f) tilt(0.f);  // straightening up as it slows
        if (fr.beat == 3 && a > 0.6f) {  // touchdown
            fr.beat = 4;
            buzz(0.45f, 0.04f);
            sparkAt(V2{-s * 0.06f, -0.36f}, 5);
            act(XP_DELIGHT, 2.5f);
            moveTo(0.f, 0.f, 1.f, 0.4f, 0.f);  // settling back into place
        }
        if (fr.beat == 4 && a > 0.85f) {  // that was fun! a look back across at the friend
            fr.beat = 5;
            lookTo(s * 0.88f, 0.04f, 0.25f);
            hopUp(0.8f);
        }
        if (fr.beat == 5 && a > 1.45f) { fr.beat = 6; tilt(s * 7.f); hopUp(0.5f); }  // a happy wiggle
        if (fr.beat == 6 && a > 1.75f) { fr.beat = 7; tilt(-s * 7.f); hopUp(0.5f); }
        if (fr.beat == 7 && a > 2.05f) { fr.beat = 8; tilt(0.f); act(XP_BEAM, 1.2f); lookTo(0.f, 0.f, 0.4f); }
        if (a > 3.f) finishPlay();
    }

    // -- a visit, from the host's side. Its eyes scoot aside to make room as the friend's fly in at the
    // edge facing it, slowing, and splat down beside them; a "yay"; three games (the dance round each
    // other is always the middle one); a wink, a leap out the way it came, and back to the middle. All
    // the while they look right at each other. The guest is drawn by a second pet made here from the
    // friend's look, muted, and steered from here.
    void startHosting(float from) {  // the friend's eyes come to visit, from its side (from: -1 left, +1 right)
        if (!fr.hasLook) return;
        const float s = from;
        if (!guest) guest = new pet(W, H, fr.id);
        guest->turn = turn;
        for (int i = 0; i < P_COUNT; i++) guest->val[i] = guest->cur[i] = isLookParam(i) ? fr.look[i] : cur[i];
        guest->val[P_PERS_IDLE] = guest->cur[P_PERS_IDLE] = 0.f;
        guest->muted = true;
        guest->mutedA.store(true);
        guest->place(s * 1.6f, 0.26f, 0.5f);
        guest->stageP = {s * 1.6f, 0.26f};
        guest->stageKk = 0.5f;
        guest->moveTo(s * 0.52f, -0.03f, 0.5f, 0.6f, 0.04f, 1.4f, EZ_OUT);  // slowing as it comes in
        guest->carrier();
        guest->act(XP_WHEE, 3.f);
        guest->tilt(s * 10.f);  // leaning the way it's going
        carrier();
        if (t - fr.roomAt > 2.0) {  // no "visit soon" came first: startled, and making room now
            act(XP_NOTICE, 3.f);
            splat(0.6f);
            head[1].v += 1.5f;
            moveTo(-s * 0.5f, -0.03f, 0.5f, 0.45f, 0.f, 0.6f);
        }
        fr.roomAt = -100.0;
        fr.play = FR_HOSTING;
        fr.playT0 = t;
        fr.beat = 0;
        fr.side = s;
        guestBehind = false;
        const bool boopFirst = rng.f01() < 0.5f;  // the boop and the staring contest, either way round
        fr.games[0] = boopFirst ? GAME_BOOP : GAME_STARE;
        fr.games[1] = GAME_ORBIT;
        fr.games[2] = boopFirst ? GAME_STARE : GAME_BOOP;
        fr.game = 0;
        fr.guestBlinks = rng.f01() < 0.5f;  // and either of them might blink first
        activity();
    }
    // The games, each a few seconds long (gameLength), beat by beat. g is the seconds since the game
    // began and b its beat counter; we're the host and q the guest. The x positions are where each sits
    // on the shared screen, with both at half size.
    void gameStep(int game, float g, int& b) {
        pet* q = guest;
        const float s = fr.side, hx = -s * 0.5f, qx = s * 0.52f;
        if (!q) return;
        switch (game) {
            case GAME_BOOP: {  // sneaking up on each other (two sly tiptoes, swaying), a crouch back, aiming...
                               // a dash in and boop! squished nose to nose; bouncing apart, and giggling
                const float hc = -s * 0.41f, qc = s * 0.42f;  // nose to nose: just touching, turned to each other
                if (b == 0) {  // tiptoe...
                    b = 1;
                    act(XP_SLY, 2.f);
                    q->act(XP_SLY, 2.f);
                    moveTo(-s * 0.47f, -0.03f, 0.5f, 0.3f, 0.045f, 0.4f);
                    tilt(-s * 5.f);
                }
                if (b == 1 && g > 0.14f) { b = 2; q->moveTo(s * 0.49f, -0.03f, 0.5f, 0.3f, 0.045f, 0.4f); q->tilt(s * 5.f); }
                if (b == 2 && g > 0.5f) { b = 3; moveTo(-s * 0.44f, -0.03f, 0.5f, 0.3f, 0.045f, 0.4f); tilt(s * 3.f); }  // ...tiptoe
                if (b == 3 && g > 0.64f) { b = 4; q->moveTo(s * 0.46f, -0.03f, 0.5f, 0.3f, 0.045f, 0.4f); q->tilt(-s * 3.f); }
                if (b == 4 && g > 1.0f) {  // the crouch back, gathering itself, eyes narrowing: aiming
                    b = 5;
                    moveTo(-s * 0.56f, -0.06f, 0.5f, 0.4f, 0.f, 0.f, EZ_OUT);
                    q->moveTo(s * 0.58f, -0.06f, 0.5f, 0.4f, 0.f, 0.f, EZ_OUT);
                    for (pet* k : {this, q}) {
                        k->splat(0.6f);
                        k->act(XP_PEER, 3.f);
                    }
                    tilt(s * 8.f);
                    q->tilt(-s * 8.f);
                }
                if (b == 5 && g > 1.48f) {  // the dash, gathering speed, stretching out of the crouch
                    b = 6;
                    moveTo(hc, -0.03f, 0.5f, 0.16f, 0.f, 0.f, EZ_IN);
                    q->moveTo(qc, -0.03f, 0.5f, 0.16f, 0.f, 0.f, EZ_IN);
                    for (pet* k : {this, q}) {
                        k->hopUp(0.5f);
                        k->act(XP_WHEE, 4.f);
                    }
                    tilt(-s * 10.f);
                    q->tilt(s * 10.f);
                }
                if (b == 6 && g > 1.64f) {  // boop! squished up against each other, wide-eyed; a sparkle between
                    b = 7;
                    moveTo(hc + s * 0.015f, -0.03f, 0.5f, 0.12f, 0.f, 0.f, EZ_OUT);  // pressing in
                    q->moveTo(qc - s * 0.015f, -0.03f, 0.5f, 0.12f, 0.f, 0.f, EZ_OUT);
                    for (pet* k : {this, q}) {
                        k->pressSq.v += 2.6f;
                        k->pressTo = 0.1f;
                        k->act(PET_EXPR_SURPRISED, 6.f);
                    }
                    jel[s > 0.f ? 1 : 0].v += 2.5f;  // the eye nearest the other takes the most of it
                    q->jel[s > 0.f ? 0 : 1].v += 2.5f;
                    tilt(s * 3.f);  // knocked back a touch
                    q->tilt(-s * 3.f);
                    sparkAt((stageEyes() + q->stageEyes()) * 0.5f, 8, 0.06f);
                    sound(SND_BOOP);
                    buzz(0.6f, 0.05f);
                }
                if (b == 7 && g > 1.92f) {  // and bouncing apart, delighted, springing back into shape
                    b = 8;
                    moveTo(hx, -0.03f, 0.5f, 0.5f, 0.07f, 0.5f, EZ_OUT);
                    q->moveTo(qx, -0.03f, 0.5f, 0.5f, 0.07f, 0.5f, EZ_OUT);
                    for (pet* k : {this, q}) {
                        k->pressTo = 0.f;
                        k->pressSq.v -= 1.2f;
                        k->act(XP_DELIGHT, 3.f);
                    }
                    tilt(s * 9.f);  // thrown back by it
                    q->tilt(-s * 9.f);
                }
                if (b == 8 && g > 2.36f) {
                    b = 9;
                    act(PET_EXPR_JOY, 3.f);
                    q->act(PET_EXPR_JOY, 3.f);
                }
                if (b >= 9 && b < 15 && g > 2.46f + 0.13f * (float)(b - 9)) {  // giggles: little bobs, one then the other, dying away
                    pet* k = b % 2 ? this : q;
                    const float d = k == this ? s : -s;
                    k->hopUp(0.75f - 0.08f * (float)(b - 9));
                    k->head[1].v += 0.8f;
                    k->tilt(d * ((b / 2) % 2 ? 5.f : -5.f));
                    b++;
                }
                if (b == 15 && g > 3.3f) {
                    b = 16;
                    for (pet* k : {this, q}) {
                        k->act(PET_EXPR_HAPPY, 1.5f);
                        k->tilt(0.f);
                    }
                }
                break;
            }
            case GAME_ORBIT: {  // dancing round each other: a waltz on a circle, bopping on the beat (every
                                // 0.5 s) and leaning into the turn. The one at the back is drawn higher,
                                // smaller and behind, so the circle reads as going round in depth
                const float dur = 4.f, u = clampf(g / dur, 0.f, 1.f), e = u * u * (3.f - 2.f * u);
                if (b == 0) { b = 1; act(XP_DELIGHT, 2.f); q->act(XP_DELIGHT, 2.f); }
                if (b < 50) {
                    const float th = (s > 0.f ? kPi : 0.f) + e * kTau, tq = th + kPi;
                    place(0.5f * std::cos(th), -0.03f + 0.11f * std::sin(th), 0.5f * (1.f - 0.16f * std::sin(th)));
                    q->place(0.52f * std::cos(tq), -0.03f + 0.11f * std::sin(tq), 0.5f * (1.f - 0.16f * std::sin(tq)));
                    guestBehind = std::sin(tq) > std::sin(th);
                    tilt(-std::sin(th) * 11.f);
                    q->tilt(-std::sin(tq) * 11.f);
                    const int beat = (int)(g / 0.5f);
                    if (beat + 1 >= b && u < 1.f) {  // a bop on every beat
                        b = beat + 2;
                        hopUp(0.9f);
                        q->hopUp(0.9f);
                        if (beat % 4 == 3) sparkAt(V2{0.f, 0.32f}, 3);
                    }
                    if (u >= 1.f) {  // back where they started: a happy hop
                        b = 50;
                        guestBehind = false;
                        tilt(0.f);
                        q->tilt(0.f);
                        act(PET_EXPR_JOY, 2.f);
                        q->act(PET_EXPR_JOY, 2.f);
                        hopUp(1.f);
                        q->hopUp(1.f);
                    }
                }
                if (b == 50 && g > dur + 0.5f) { b = 51; act(PET_EXPR_HAPPY, 1.5f); q->act(PET_EXPR_HAPPY, 1.5f); }
                break;
            }
            case GAME_STARE: {  // a staring contest: face to face (a squint: you're on), go! eyes pop wide, and
                                // hold... creeping closer, trembling more and more; one's eye starts to twitch, it
                                // strains... and blinks! The other jumps for joy; it sighs, then laughs it off
                pet* const lo = fr.guestBlinks ? q : this;
                pet* const wi = fr.guestBlinks ? this : q;
                const float dl = lo == this ? s : -s, dw = -dl;  // which way each of them faces the other
                const int far = dl > 0.f ? 0 : 1;                // the loser's eye away from the other: the one that twitches
                if (b == 0) {  // face to face: you're on
                    b = 1;
                    moveTo(-s * 0.4f, -0.03f, 0.5f, 0.55f, 0.f, 0.35f);
                    q->moveTo(s * 0.42f, -0.03f, 0.5f, 0.55f, 0.f, 0.35f);
                    act(XP_PEER, 2.f);
                    q->act(XP_PEER, 2.f);
                    tilt(-s * 4.f);
                    q->tilt(s * 4.f);
                }
                if (b == 1 && g > 0.8f) {  // go! eyes pop wide
                    b = 2;
                    for (pet* k : {this, q}) {
                        k->act(XP_STARE, 4.f);
                        k->hopUp(0.7f);
                        k->head[1].v += 1.2f;
                        k->tilt(0.f);
                    }
                }
                if (b == 2 && g > 1.0f) {  // and hold... creeping closer, trembling a little
                    b = 3;
                    moveTo(-s * 0.37f, -0.03f, 0.5f, 2.2f, 0.f);
                    q->moveTo(s * 0.39f, -0.03f, 0.5f, 2.2f, 0.f);
                    for (pet* k : {this, q}) {
                        k->shiverUntil = k->t + 2.2;
                        k->shiverAmt = 0.12f;
                    }
                }
                if (b == 3 && g > 1.75f) { b = 4; lo->jel[far].v -= 3.2f; lo->head[1].v -= 0.3f; }  // a twitch...
                if (b == 4 && g > 2.2f) {  // straining now
                    b = 5;
                    lo->act(XP_STRAIN, 2.f);
                    lo->shiverAmt = 0.35f;
                    wi->shiverAmt = 0.2f;
                }
                if (b == 5 && g > 2.6f) { b = 6; lo->jel[far].v -= 3.8f; lo->jel[1 - far].v -= 1.f; lo->head[1].v -= 0.4f; }
                if (b == 6 && g > 2.85f) { b = 7; lo->jel[far].v -= 4.4f; lo->jel[1 - far].v -= 1.4f; lo->head[1].v -= 0.6f; }
                if (b == 7 && g > 3.15f) {  // ...blinked! lost
                    b = 8;
                    lo->startBlink(0.18f, 1.25f);
                    lo->splat(0.8f);
                    lo->shiverUntil = lo->t;
                    wi->shiverUntil = wi->t;
                }
                if (b == 8 && g > 3.35f) {  // the winner: yes! (and the loser: aww)
                    b = 9;
                    wi->act(PET_EXPR_JOY, 3.f);
                    wi->hopUp(1.4f);
                    wi->head[1].v += 2.f;
                    wi->tilt(dw * 8.f);
                    sparkAt(wi->stageEyes() + V2{0.f, 0.2f}, 6);
                    buzz(0.4f, 0.04f);
                    lo->act(XP_SIGH, 1.5f);
                }
                if (b == 9 && g > 3.7f) { b = 10; wi->tilt(-dw * 6.f); wi->hopUp(0.8f); }  // a little victory wiggle
                if (b == 10 && g > 4.0f) {  // and the loser laughs it off
                    b = 11;
                    wi->tilt(0.f);
                    wi->act(XP_BEAM, 2.f);
                    lo->act(PET_EXPR_JOY, 3.f);
                    lo->hopUp(0.6f);
                    lo->tilt(-dl * 4.f);
                }
                if (b == 11 && g > 4.16f) { b = 12; lo->hopUp(0.5f); lo->head[1].v += 0.8f; lo->tilt(dl * 4.f); }
                if (b == 12 && g > 4.45f) {  // back to their spots
                    b = 13;
                    moveTo(hx, -0.03f, 0.5f, 0.5f, 0.03f, 0.4f);
                    q->moveTo(qx, -0.03f, 0.5f, 0.5f, 0.03f, 0.4f);
                    for (pet* k : {this, q}) {
                        k->act(PET_EXPR_HAPPY, 1.5f);
                        k->tilt(0.f);
                    }
                }
                break;
            }
        }
    }
    static float gameLength(int game) {
        static const float kLen[GAME_N] = {3.6f, 5.f, 5.f};
        return kLen[std::clamp(game, 0, GAME_N - 1)];
    }
    void hostStep(float a) {
        pet* q = guest;
        const float s = fr.side;
        if (q) q->seqStart = q->t;  // keep the guest's carrier going for the whole visit
        if (fr.beat < 100) carrier();
        // arriving: in it comes, slowing (a trail), and down with a splat; a "yay" hop together
        if (fr.beat <= 2 && a > 0.04f + 0.06f * (float)fr.beat && q) {
            fr.beat++;
            q->trail();
        }
        if (fr.beat == 3 && a > 0.3f && q) q->tilt(0.f);  // straightening up as it slows
        if (fr.beat == 3 && a > 0.6f && q) {
            fr.beat = 4;
            buzz(0.5f, 0.05f);
            sparkAt(V2{s * 0.52f, -0.32f}, 6);
            act(XP_DELIGHT, 2.5f);
        }
        if (fr.beat == 4 && a > 0.78f && q) { fr.beat = 5; q->hopUp(0.9f); q->act(XP_DELIGHT, 2.5f); }  // the guest's rebound
        if (fr.beat == 5 && a > 1.05f && q) {  // yay!
            fr.beat = 6;
            hopUp(1.f);
            q->hopUp(1.f);
            head[1].v += 1.5f;
            q->head[1].v += 1.5f;
            act(PET_EXPR_JOY, 3.f);
            q->act(PET_EXPR_JOY, 3.f);
            sparkAt(V2{0.f, 0.32f}, 6);
        }
        if (fr.beat == 6 && a > 1.6f) {
            fr.beat = 10;
            fr.game = 0;
            fr.gameT0 = t;
            act(PET_EXPR_HAPPY, 1.5f);
            if (q) q->act(PET_EXPR_HAPPY, 1.5f);
        }
        // three games, one after another (beats 10 to 90)
        if (fr.beat >= 10 && fr.beat < 100) {
            const float g = (float)(t - fr.gameT0);
            int b = fr.beat - 10;
            gameStep(fr.games[fr.game], g, b);
            fr.beat = 10 + std::min(b, 80);  // capped so a game's beats never reach goodbye's, which start at 100
            if (g > gameLength(fr.games[fr.game]) + 0.25f) {
                fr.game++;
                fr.gameT0 = t;
                fr.beat = fr.game < 3 ? 10 : 100;
                guestBehind = false;
            }
        }
        // goodbye (beats 100 on): an "aww", a wink, a wind-up, and the guest leaves the way it came,
        // gathering speed; we watch it go, and move back to the middle
        if (fr.beat >= 100) {
            const float g = (float)(t - fr.gameT0);
            if (fr.beat == 100 && q) {
                fr.beat = 101;
                act(XP_PUPPY, 1.5f);
                q->act(XP_PUPPY, 1.5f);
            }
            if (fr.beat == 101 && g > 0.6f && q) {
                fr.beat = 102;
                q->act(PET_EXPR_WINK, 3.f);
                q->spawnSparkle(V2{s * 0.52f + s * 0.18f, 0.25f}, 0.08f, 0.45f);
                sound(SND_TING);
                act(PET_EXPR_HAPPY, 1.5f);
            }
            if (fr.beat == 102 && g > 1.1f && q) {  // the wind-up
                fr.beat = 103;
                q->act(XP_WHEE, 3.f);
                q->moveTo(s * 0.42f, -0.1f, 0.48f, 0.32f, 0.f, 0.f, EZ_OUT);
                q->splat(1.f);
                q->tilt(-s * 6.f);  // leaning back
            }
            if (fr.beat == 103 && g > 1.45f && q) {  // and off, the way it came: gathering speed
                fr.beat = 104;
                q->moveTo(s * 1.6f, 0.26f, 0.5f, 0.42f, 0.05f, 0.f, EZ_IN);
                q->hopUp(1.2f);
                q->tilt(s * 11.f);  // leaning into it
                act(XP_NOTICE, 2.f);
            }
            if (fr.beat >= 104 && fr.beat <= 106 && g > 1.65f + 0.05f * (float)(fr.beat - 104) && q) {
                fr.beat++;
                q->trail();
            }
            if (fr.beat == 107 && g > 1.87f) {  // gone off the edge: tell the friend its eyes are home now
                fr.beat = 108;
                say("visit back");
            }
            if (fr.beat == 108 && g > 2.1f) {  // back to the middle
                fr.beat = 109;
                moveTo(0.f, 0.f, 1.f, 0.65f, 0.f, 0.6f);
                act(XP_WHEE, 2.f);
                lookTo(s * 0.88f, 0.04f, 0.3f);  // across at the friend's screen, where it's gone
            }
            if (fr.beat == 109 && g > 2.85f) { fr.beat = 110; act(XP_SIGH, 1.f); }  // a content sigh
            if (fr.beat == 110 && g > 3.85f) {
                fr.beat = 111;
                finishPlay();
            }
        }
        // all the while: eye contact
        if (q && fr.beat < 109) {
            lookAtPet(q);
            q->lookAtPet(this);
        }
        lastActivity = t;
    }
    void guestGone() {
        delete guest;
        guest = nullptr;
        guestBehind = false;
    }

    // -- hello, when a friend first turns up. A glance across, "nah", then a double take: wide eyes
    // and a hop toward it, a ting (so the friend can hear which side we're on), a little wave of the
    // head, and back to the middle. The `a > ...` numbers are seconds since it started; stretch them
    // to slow the whole greeting down.
    void startHello() {
        carrier();
        fr.play = FR_HELLO;
        fr.playT0 = t;
        fr.beat = 0;
        act(XP_NOTICE, 2.5f);
        lookTo(fr.side * 0.7f, 0.05f, 0.25f);
        splat(0.4f);
    }
    void helloStep(float a) {
        const float s = fr.side;
        carrier();
        if (fr.beat == 0 && a > 0.35f) { fr.beat = 1; lookTo(0.f, 0.f, 0.12f); act(PET_EXPR_NEUTRAL, 3.f); }  // looks away: nah
        if (fr.beat == 1 && a > 0.6f) {  // the double take
            fr.beat = 2;
            lookTo(s * 0.9f, 0.12f, 0.08f);
            act(PET_EXPR_SURPRISED, 6.f);
            head[1].v += 2.f;
            hopUp(1.f);
        }
        if (fr.beat == 2 && a > 0.95f) {  // oh, hi! a hop toward it
            fr.beat = 3;
            act(XP_DELIGHT, 2.5f);
            moveTo(s * 0.12f, 0.04f, 1.f, 0.4f, 0.04f, 0.6f);
            tilt(-s * 5.f);
            if (myId() < fr.id && !fr.sideKnown) chirp(false);  // still don't know its side: call out so it can tell us
        }
        if (fr.beat == 3 && a > 1.25f) {
            fr.beat = 4;
            spawnSparkle(V2{s * 0.62f, 0.42f}, 0.08f, 0.5f);
            buzz(0.4f, 0.04f);
        }
        if (fr.beat >= 4 && fr.beat <= 7 && a > 1.45f + 0.24f * (float)(fr.beat - 4)) {  // the wave: four head tilts, 0.24 s apart
            tilt(((fr.beat & 1) ? 1.f : -1.f) * 9.f);
            hopUp(0.35f);
            fr.beat++;
        }
        if (fr.beat == 8 && a > 2.5f) {
            fr.beat = 9;
            tilt(0.f);
            moveTo(0.f, 0.f, 1.f, 0.45f, 0.f, 0.4f);
            act(PET_EXPR_HAPPY, 1.5f);
            lookTo(fr.side * 0.88f, 0.04f, 0.4f);  // home again, but still looking across at it
        }
        if (a > 3.4f) finishPlay(rng.range(15.f, 30.f));
    }

    // -- swapped colours. Both look across with narrowed eyes, trembling as they charge up, then ZAP:
    // the colours swap with a pop. Startled, each looks down at its new eyes, is delighted and shows
    // off a bit, then just carries on in the friend's colours. About 10 s later a shiver and a shake
    // turn it back. swapK() is what actually blends the colours; change its times to hold longer.
    void startSwap() {
        carrier();
        fr.play = FR_SWAP;
        fr.playT0 = t;
        fr.beat = 0;
        act(XP_SLY, 2.f);
        lookTo(fr.side * 0.88f, 0.04f, 0.2f);
        shiverUntil = t + 0.9f;
        shiverAmt = 0.5f;
        buzz(0.25f, 0.8f);
    }
    float swapK() const {  // 0..1, how far into the friend's colours: snaps in at the zap (0.9 s), holds, fades out at ~11.5 s
        if (fr.play != FR_SWAP || fr.playT0 > t) return 0.f;
        const float a = (float)(t - fr.playT0);
        return smooth01(0.9f, 0.98f, a) * (1.f - smooth01(11.3f, 11.7f, a));
    }
    void swapStep(float a) {
        const float s = fr.side;
        if (fr.playT0 > t) {  // still waiting for the friend's colours (give up after 5 s)
            if (t - (fr.playT0 - 100.0) > 5.0) finishPlay();
            return;
        }
        if (fr.beat < 5) carrier();
        if (fr.beat == 0 && a > 0.9f) {  // ZAP
            fr.beat = 1;
            zapAt = t;
            act(PET_EXPR_SURPRISED, 8.f);
            hopUp(1.5f);
            sparkleBurst(0.4f, 0.8f, 8, 0.07f);
            buzz(0.8f, 0.06f);
            tilt(0.f);
        }
        if (fr.beat == 1 && a > 1.5f) { fr.beat = 2; act(XP_NOTICE, 2.f); lookTo(0.f, -0.65f, 0.3f); }  // looks down at its new eyes
        if (fr.beat == 2 && a > 2.3f) { fr.beat = 3; lookTo(s * 0.5f, -0.55f, 0.4f); }
        if (fr.beat == 3 && a > 2.9f) {  // delighted: back across at the friend
            fr.beat = 4;
            act(XP_DELIGHT, 2.5f);
            lookTo(s * 0.88f, 0.04f, 0.2f);
            hopUp(1.f);
            tilt(-s * 7.f);
        }
        if (fr.beat == 4 && a > 3.6f) { fr.beat = 5; act(XP_BEAM, 1.5f); tilt(s * 5.f); hopUp(0.6f); }  // showing off
        if (fr.beat == 5 && a > 4.2f) {  // done performing: free to idle in its new colours
            fr.beat = 6;
            tilt(0.f);
            if (seq == kFriendCarrier) endSeq();
            seqLookOn = false;
        }
        if (fr.beat == 6 && a > 10.6f && friendFree()) {  // a shiver, then a shake, and it's back to itself
            fr.beat = 7;
            carrier();
            act(XP_FLINCH, 2.f);
            lookTo(s * 0.88f, 0.04f, 0.3f);
            shiverUntil = t + 0.6f;
            shiverAmt = 0.7f;
        }
        if (fr.beat == 6 && a > 11.f) fr.beat = 7;  // busy with something else: the colours go back without the shiver
        if (fr.beat == 7 && a > 11.25f) {
            fr.beat = 8;
            jolt(0.f, 0.9f, 0.f, 0.3f);
            jolt(0.14f, -0.9f, 0.f, 0.f);
            jolt(0.28f, 0.6f, 0.f, 0.f);
            for (Spring& j : jel) j.v += 0.8f;
        }
        if (fr.beat == 8 && a > 11.9f) { fr.beat = 9; act(PET_EXPR_HAPPY, 1.5f); hopUp(0.6f); }
        if (a > 12.6f) finishPlay();
    }

    // -- copycat. One does a trick toward the other, which watches across, leaning in, gets set with
    // a determined squint, does the same trick, and they both crack up. Half the time there's a second
    // round with the roles swapped (fr.rounds caps it at two). fr.beat 50/51/60 are the waiting states:
    // 50 we did a trick and wait to be copied, 51 we were copied and are laughing, 60 waiting to start
    // round two.
    void startCopy(int b) {
        if (seq) endSeq();
        playBit(b, false);
        seqSide = fr.side;
        fr.play = FR_COPY;
        fr.playT0 = t;
        fr.beat = 50;  // we did the trick: now wait for the copy
        say("copy %s", kBits[b].name);
    }
    int pickTrick() {  // the idle bits that read well when copied (names must match kBits)
        static const char* kTricks[] = {"Wink",     "Cross-eyed", "Sneeze",     "Eye roll",   "Peek up",       "Hiccups",
                                        "Double take", "Peek down", "Giggle fit", "Itch", "Practises faces", "Big stretch"};
        constexpr int nTricks = (int)(sizeof(kTricks) / sizeof(kTricks[0]));
        for (int k = 0; k < 4; k++) {  // a few tries for one we have and didn't just copy. A friend without it just won't copy
            const int b = findBit(kTricks[std::min(nTricks - 1, (int)(rng.f01() * (float)nTricks))]);
            if (b >= 0 && b != fr.copyBit) return b;
        }
        return findBit("Wink");
    }
    void copyStep(float a) {
        const float s = fr.side;
        if (fr.beat == 0) {  // watching it closely, leaning in
            fr.beat = 1;
            carrier();
            act(XP_NOTICE, 2.f);
            lookTo(s * 0.88f, 0.04f, 0.2f);
            momLean = 1.05f;
            tilt(-s * 5.f);
        }
        if (fr.beat >= 1 && fr.beat < 4) carrier();
        if (fr.beat == 1 && fr.copyAt > 0.0 && t >= fr.copyAt - 0.55f) {  // got it: a determined squint, just before our go
            fr.beat = 2;
            act(XP_SLY, 2.5f);
            lookTo(0.f, 0.f, 0.2f);
            momLean = 1.f;
            tilt(0.f);
            head[1].v -= 1.f;
        }
        if (fr.beat == 2 && t >= fr.copyAt) {  // our go
            fr.beat = 4;
            if (seq) endSeq();
            playBit(fr.copyBit, false);
            seqSide = fr.side;
            fr.playT0 = t;
            return;  // fr.playT0 just reset, so `a` is stale this frame
        }
        if (fr.beat == 4 && a > kBits[fr.copyBit].keys[kBits[fr.copyBit].n - 1].at - 0.1f) {  // our copy's last key: ha!
            const bool again = fr.rounds < 1 && rng.f01() < 0.5f;  // a second round, with us picking the trick this time
            say("laugh %d", again ? 1 : 0);
            laugh(true);
            if (again) {
                fr.rounds++;
                fr.beat = 60;
                fr.copyAt = t + 1.5f;
            }
            return;  // laugh() reset fr.playT0
        }
        if (fr.beat == 6 && a > 1.4f) finishPlay();
        if (fr.beat == 60 && t >= fr.copyAt) {  // round two: our turn to lead
            fr.copyAt = -1.0;
            const int b = pickTrick();
            if (b >= 0) startCopy(b);
            else finishPlay();
        }
        if (fr.beat == 50 && a > 14.f) finishPlay();  // it never copied us: give up after 14 s
        if (fr.beat == 51 && a > 1.6f) finishPlay();  // done laughing (if it sends a trick of its own meanwhile, we copy that instead)
    }
    void laugh(bool copier) {  // both crack up, looking across; they tilt opposite ways
        carrier();
        act(PET_EXPR_JOY, 3.f);
        lookTo(fr.side * 0.88f, 0.04f, 0.15f);
        hopUp(1.1f);
        tilt((copier ? -1.f : 1.f) * fr.side * 6.f);
        sparkAt(V2{fr.side * 0.4f, 0.35f}, 4);
        fr.beat = copier ? 6 : 51;
        fr.playT0 = t;
    }

    int findBit(const char* name) const {
        for (int i = 0; i < kBitCount; i++)
            if (!std::strcmp(kBits[i].name, name)) return i;
        return -1;
    }
    // Messages from the friend, passed along by the host (pet_friend_inbox). Each is a word and its
    // arguments in plain text; the same words go out through say(). To add a game, add a word here,
    // a play state, and a step function.
    void friendInbox(const char* msg) {
        if (!fr.near) return;
        fr.seenAt = t;
        char w[16] = {};
        std::sscanf(msg, "%15s", w);
        const char* rest = msg + std::strlen(w);
        while (*rest == ' ') rest++;
        if (!std::strcmp(w, "look")) {
            if (!std::strcmp(rest, "end")) {
                fr.hasLook = true;
                return;
            }
            char key[40];
            float v;
            int used = 0;
            while (std::sscanf(rest, " %39[^=]=%f%n", key, &v, &used) == 2) {
                const int i = pet_param_find(key);
                if (i >= 0) fr.look[i] = v;
                rest += used;
            }
        } else if (!std::strcmp(w, "chirp")) {  // it's calling: listen for which side the ting comes from, and answer
            fr.listenFrom = t + 0.05;
            fr.listenUntil = t + 0.95;
            fr.heardS = 0.f;
            if (std::atoi(rest) == 0 && t - fr.lastChirp > 10.0) fr.chirpAt = t + 1.3;
        } else if (!std::strcmp(w, "side")) {  // it heard us, and tells us which side it's on
            if (!fr.sideKnown) {
                setSide((float)std::atoi(rest), false);
                fr.sideTold = true;
            }
        } else if (!std::strcmp(w, "peek")) {  // a glance across: eye contact
            if (friendFree() && fr.play == FR_IDLE) {
                glanceAcross(1.6f);
                if (temp < 0 && rng.f01() < 0.6f) setTemp(PET_EXPR_HAPPY, 1.6f);
            }
        } else if (!std::strcmp(w, "play")) {  // the friend wants to play: yes if we're free and know its look
            const int what = std::atoi(rest);
            if (!friendFree() || fr.play != FR_IDLE || !fr.hasLook) {
                say("no");
                return;
            }
            say("yes %d", what);
            if (what == PLAY_INVITE) startVisit();  // invited over: off it goes to the friend's screen
        } else if (!std::strcmp(w, "yes")) {
            const int what = std::atoi(rest);
            if (what != fr.asked) return;
            fr.asked = 0;
            if (what == PLAY_VISIT) startVisit();
            else if (what == PLAY_SWAP) {
                say("swap %u %u", (unsigned)P()[P_EYE_COLOR], (unsigned)P()[P_PUPIL_COLOR]);
                fr.swapSent = true;
                fr.play = FR_SWAP;
                fr.playT0 = t + 100.0;  // parked in the future until its colours arrive (swapStep waits)
            } else if (what == PLAY_COPY) {
                fr.copyBit = -1;
                fr.rounds = 0;
                const int b = pickTrick();
                if (b >= 0) startCopy(b);
            }
        } else if (!std::strcmp(w, "no")) {
            fr.asked = 0;
            fr.nextPlay = t + rng.range(20.f, 40.f);
        } else if (!std::strcmp(w, "visit")) {
            if (!std::strncmp(rest, "soon", 4) && fr.play == FR_IDLE && fr.hasLook) {  // its eyes are coming over: shuffle aside to make room
                const float from = std::atoi(rest + 4) < 0 ? -1.f : 1.f;
                carrier();
                act(XP_NOTICE, 3.f);
                lookTo(from * 0.88f, 0.1f, 0.15f);
                splat(0.5f);  // a startled squash
                moveTo(-from * 0.5f, -0.03f, 0.5f, 0.5f, 0.f, 0.6f);
                fr.roomAt = t;
            } else if (!std::strncmp(rest, "go", 2)) startHosting(std::atoi(rest + 2) < 0 ? -1.f : 1.f);
            else if (!std::strcmp(rest, "back") && fr.play == FR_VISITING) comeHome();
        } else if (!std::strcmp(w, "swap")) {  // its colours: answer with ours (unless we sent first) and start
            unsigned e = 0, pc = 0;
            if (std::sscanf(rest, "%u %u", &e, &pc) != 2) return;
            fr.swapEye = e;
            fr.swapPupil = pc;
            if (!fr.swapSent) say("swap %u %u", (unsigned)P()[P_EYE_COLOR], (unsigned)P()[P_PUPIL_COLOR]);
            fr.swapSent = false;
            startSwap();
        } else if (!std::strcmp(w, "copy")) {  // it's doing a trick: watch, then do it 0.7 s after it ends
            fr.copyBit = findBit(rest);
            if (fr.copyBit >= 0) {
                fr.copyAt = t + kBits[fr.copyBit].keys[kBits[fr.copyBit].n - 1].at + 0.7f;
                fr.play = FR_COPY;
                fr.playT0 = t;
                fr.beat = 0;
            }
        } else if (!std::strcmp(w, "laugh")) {  // it copied us, so we laugh too (if it then sends a trick, we copy that)
            laugh(false);
            fr.copyAt = -1.0;
            fr.rounds++;
        }
    }
    void askToPlay(int what) {
        say("play %d", what);
        fr.asked = what;
        fr.askedAt = t;
    }
    void friendStep(float dt) {
        stageStep(dt);
        if (guest) {
            guest->update(dt);
            if (fr.play != FR_HOSTING && std::fabs(guest->stageP.x) > 1.5f) guestGone();  // its eyes have left our screen
        }
        if (fr.near && t - fr.seenAt > 8.0) friendGone();  // nothing from it for 8 s: it's gone
        if (fr.asked && t - fr.askedAt > 4.0) {  // no answer to our invitation: try again in 30 s
            fr.asked = 0;
            fr.nextPlay = t + 30.0;
        }
        if (fr.near) {
            if (P()[P_PERS_FRIENDSIDE] > 0.5f) setSide(fr.side, false);  // the side is set by hand in Personality: that wins
            // Listening for its call: the clearest sound direction heard in that window says which side
            // it's on. 0.3 / 0.2 are how sure and how far off-centre it must be to count.
            if (fr.listenUntil > 0.0) {
                if (sn.dirAt >= fr.listenFrom && sn.dirS > fr.heardS) {
                    fr.heardS = sn.dirS;
                    fr.heardX = sn.dirX;
                }
                if (t > fr.listenUntil) {
                    fr.listenUntil = -1.0;
                    if (fr.heardS > 0.3f && std::fabs(fr.heardX) > 0.2f) {
                        const float side = fr.heardX > 0.f ? 1.f : -1.f;
                        setSide(side, true);
                        say("side %d", (int)-side);  // tell it: from its point of view we're the other way
                        if (fr.play == FR_IDLE && friendFree()) glanceAcross(1.2f);  // there you are
                    }
                }
            }
            if (fr.chirpAt > 0.0 && t >= fr.chirpAt) {  // answering its call, 1.3 s later
                fr.chirpAt = -1.0;
                chirp(true);
            }
        }
        const float a = (float)(t - fr.playT0);
        switch (fr.play) {
            case FR_IDLE:
                if (fr.roomAt > 0.0 && t - fr.roomAt > 2.5) {  // made room but it never came: back to the middle
                    fr.roomAt = -100.0;
                    moveTo(0.f, 0.f, 1.f, 0.5f, 0.f);
                    if (seq == kFriendCarrier) endSeq();
                    seqLookOn = false;
                }
                if (fr.roomAt > 0.0) break;
                if (!fr.near) break;
                // A hello first. After that only the one with the lower id starts games and glances, so
                // they don't both ask at once: 35% visit, 25% invite, 20% swap, 20% copycat, every 40-80 s.
                if (fr.hello && friendFree()) {
                    fr.hello = false;
                    startHello();
                } else if (myId() < fr.id && fr.hasLook && !fr.asked && t > fr.nextPlay && friendFree()) {
                    const float r = rng.f01();
                    askToPlay(r < 0.35f ? PLAY_VISIT : r < 0.6f ? PLAY_INVITE : r < 0.8f ? PLAY_SWAP : PLAY_COPY);
                    fr.nextPlay = t + rng.range(40.f, 80.f);
                } else if (myId() < fr.id && t > fr.nextPeek && friendFree()) {  // a glance across for eye contact, every 12-30 s
                    fr.nextPeek = t + rng.range(12.f, 30.f);
                    say("peek");
                    glanceAcross(1.6f);
                    if (temp < 0 && rng.f01() < 0.6f) setTemp(PET_EXPR_HAPPY, 1.6f);
                    if (!fr.sideKnown && !fr.sideTold && t - fr.lastChirp > 180.0) chirp(false);  // still not sure where: call again
                }
                break;
            case FR_HELLO: helloStep(a); break;
            case FR_VISITING: visitStep(a); break;
            case FR_RETURNING: returnStep(a); break;
            case FR_HOSTING: hostStep(a); break;
            case FR_SWAP: swapStep(a); break;
            case FR_COPY: copyStep(a); break;
        }
    }
    double annoyAfter = -1.0, happyAfter = -1.0;
    // The idle bit playing (an index into kBits, -1 for none) and what it drives: where the eyes look
    // (seqLook, or a glide from eyesFrom to eyesTo, or an arc), and the head "moments", small timed
    // roll / yaw / lean keys played on top. nextBit and nextMoment are when the next ones are due.
    int bit = -1, lastBit = -1;
    bool bitAuto = false, seqLookOn = false, arcOn = false;
    float seqSide = 1.f;
    double nextBit = 8.0;
    V2 seqLook, eyesFrom, eyesTo;
    float eyesDur = 0.f, arcA0 = 0.f, arcA1 = 0.f, arcDur = 1.f;
    double eyesT0 = 0.0, arcT0 = 0.0;
    struct Key {
        float at, roll, yaw, lean;
    };
    Key moment[8];
    int nMoment = 0, iMoment = 0;
    double momentStart = 0.0, nextMoment = 4.0;
    float momRoll = 0.f, momYaw = 0.f, momLean = 1.f, extraRoll = 0.f;
    float dizzy = 0.f, spinPh = 0.f, wobblePh = 0.f, swayPh = 0.f;  // dizzy is 0..1, eased in and out; the rest are phases
    // Jiggle: the eyes behave like jelly in a jar. Shaking or carrying it pushes them the other way
    // (inertia), then they overshoot, wobble back, bump off the edge if it's violent, squash along
    // their motion, and swing round on a twist. Each axis is its own spring.
    Spring slosh[2][2], sloshZ, sloshRoll;
    V2 sloshDrive;
    float sloshZDrive = 0.f, sloshRollDrive = 0.f;
    // How it feels, 0..1 on each axis. It drifts slowly, gets nudged by what happens (nudge()), and
    // relaxes toward the aims worked out each frame from its mood, the hour and how it's been treated
    // (joyAim / energyAim / focusTo, further down). It's blended into the resting face and sets how
    // quick it is, so the neutral face is never quite the same twice. The values here are only where
    // it starts.
    struct Feel {
        float joy = 0.55f, energy = 0.65f, focus = 0.5f;
    } feel;
    float feelPh[6] = {0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
    float poseTgt[2][POSE_N];        // what each pose channel is heading for this frame
    float vInt = 1.f, vAsym[2] = {0.f, 0.f}, vAsymY[2] = {0.f, 0.f}, vAsymT[2] = {0.f, 0.f};  // per showing
    // Feeling arcs (feelArc): a face isn't a pose that's put on and held. It bursts in a little past
    // itself, settles to a living level, and goes on breathing (stronger, softer, the two eyes not quite
    // together), with surges of the feeling now and then (holdStep kicks `surge`) and its own drift
    // (sadness sinks, surprise relaxes, curiosity grows, a glare simmers).
    // an acted face (kPerfs) playing: its offsets on top of the pose, the face it came from, its side
    const Perf* perf = nullptr;
    int perfExpr = -1;        // (the face it's for: the short arrivals are shared)
    double chevHoldUntil = -1.0;  // leaving a > < face: the chevrons hold until a blink hides the swap
    float perfScale = 1.f;    // (a short arrival stretched to the speed the story asked for)
    const Perf* perfNext = nullptr;
    double perfT0 = 0.0;
    int perfKi = 0, perfSecond = 1, perfPending = -1;
    float perfSide = 1.f, perfFrom[2][POSE_N] = {}, perfOff[2][POSE_N] = {};
    // ---- a Hex pack (pet_custom.h): the owner's own poses, animations, idles and reactions
    dp::CustomPack* cust = nullptr;
    std::vector<SeqKey> custKeys;     // the playing clip's actions, as a story (so it's interrupted like one)
    int custClip = -1;                // what's playing (-1: nothing)
    bool custSleepAfter = false;      // (it stood in for dozing off: asleep at the end)
    float custOut[2][POSE_N] = {}, custW = 0.f;
    // The lower lid's cut (a lid rising from below) is only an in-between of LID_B: on the way from his ∩ squint
    // to open eyes it would flash up for a frame or two. A clip never shows more of it than its two ends have.
    float custCut[2] = {9.f, 9.f};
    static float cheekOf(float lb) { lb = clampf(lb, 0.f, 1.f); return std::min(lb * 1.8f, 0.85f) * (1.f - smooth01(0.45f, 0.9f, lb)); }
    float custAdd[2][POSE_N] = {};    // a clip played over his own face: how far it is from its first pose, added on
    bool custHoldOn = false;          // the studio holding a pose still to work on it
    bool custFrozen = false;          // the studio's timeline paused part-way in (pet_custom_seek): time stands still
    bool custSeeking = false;         // (getting there: quietly, no sounds or buzzes)
    bool custSnapIn = false;          // started from a held pose (the studio): at full strength at once, no blend from his own
    float quietS = 0.f;               // his own touches easing back after a made pose lets go (never popping in)
    float custHold[2][POSE_N] = {};
    int custPending = -1;             // "as well": once its own reaction is done
    double custPendingUntil = 0.0;
    std::vector<double> custRuleAt;   // each rule's last go (cooldowns)
    int custMinute = -1;              // (time-of-day rules: once a minute)
    int arcExpr = -1, arcVar = -1;
    double arcSince = 0.0;
    Spring surge;
    bool dizzyBlinked = true, wasSpinning = false;
    // Little kicks queued for a moment later, so a shake of the head or a jerk awake can be several
    // kicks in a row: yaw and nod go into the head springs, squash into the bounce. Eight at most.
    struct Jolt {
        double at = -1.0;
        float yaw = 0.f, nod = 0.f, squash = 0.f;
    } jolts[8];
    void jolt(float delay, float yaw, float nod, float squash) {
        for (Jolt& j : jolts)
            if (j.at < 0.0) {
                j = {t + delay, yaw, nod, squash};
                return;
            }
    }
    void joltStep() {
        for (Jolt& j : jolts)
            if (j.at >= 0.0 && t >= j.at) {
                head[0].v += j.yaw;
                head[1].v += j.nod;
                bounce.v += j.squash;
                j.at = -1.0;
            }
    }
    float blinkHold = 0.f;

    // Raw senses, fed by the host every frame (see pet_feed_*).
    struct Senses {
        bool down = false, wasDown = false;  // touch
        V2 pos, start, last, vel;  // vel is the finger's speed, smoothed, in face units / s
        float stroke = 0.f;
        double downT = 0.0, lastStroke = -10.0;

        double motionAt = -10.0;  // IMU: accelerometer in g, gyro in deg/s, both in screen axes
        float acc[3] = {0.f, 0.f, 1.f}, gyr[3] = {0.f, 0.f, 0.f}, grav[3] = {0.f, 0.f, 1.f};
        bool gravInit = false, faceDownSleep = false, tiltOn = false;
        float dyn = 0.f, energy = 0.f, shakeT = 0.f;
        double lastShake = -10.0, lastBump = -10.0, lastFlick = -10.0;
        bool flipSilenced = false;
        // rocked, cradled, knocked twice
        float rg[3] = {0.f, 0.f, 1.f}, rockBase[2] = {}, rockAmp[2] = {}, gyroM = 0.f, cradleT = 0.f;
        int rockN = 0, rockSide = 0;
        double rockLastX = -10.0, lastCradle = -10.0, lastKnock2 = -10.0;
        bool rockDrowsy = false;
        double bumpAt = -1.0;  // a knock waits a moment before it startles, in case it's the start of a throw
        // Thrown or dropped: in free fall the accelerometer reads about 0 g. A throw has a push before
        // it (over 1 g) and a catch after it (a spike); the gyro summed while in the air is its spin.
        bool airborne = false, flown = false, flyToss = false, flyScared = false, landing = false;  // flown: in the air long enough to count
        float ffT = 0.f, landT = 0.f, pushPeak = 0.f, flySpin = 0.f, flightT = 0.f, impact = 0.f;
        double pushAt = -10.0, flyStart = 0.0, landAt = -10.0, impactUntil = 0.0;
        int funTosses = 0;
        double lastFunToss = -10.0;
        // a simulated throw, for tests and hosts without an IMU: overrides the sensor while it lasts
        double simAt = -10.0;
        float simPush = 0.f, simFly = 0.f, simSpin = 0.f, simImpact = 0.f;
        float faceDownT = 0.f, upsideT = 0.f;
        double lastSulk = -10.0;
        V2 tilt, lastTilt;
        V2 tiltBase;  // which way up it's been held lately, in the face's frame. Tipping is measured from this
        bool tiltBaseInit = false;

        float gravSlow[3] = {0.f, 0.f, 1.f};  // slow-follow gravity: the googly pupils react to changes in tilt, not tilt itself
        V2 googly;
        float levelRoll = 0.f;  // degrees, counter-rotating the face so it stays the right way up

        float db = -90.f;
        double soundAt = -10.0;  // microphone level in dBFS, and when it last came
        float dirX = 0.f, dirS = 0.f;  // which side the last clear sound came from (-1 left .. 1 right), and how sure
        double dirAt = -10.0;
        bool soundInit = false;
        float fast = -90.f, recent = -90.f, room = -60.f, excess = 0.f, slow = 0.f;  // smoothed levels; room is the background it's used to
        float loudT = 0.f, habit = 0.f;  // habit: how many dB louder it takes to startle it after a few bangs
        double lastLoud = -10.0, lastStartle = -10.0, lastFlinch = -10.0;
        double bangAt = -1.0;  // something really loud just started; waits to see if it's a bang or keeps going
        float bangPeak = 0.f;
        double blocksAt = -10.0;  // when the host last sent per-block levels (pet_feed_sound_levels), for the beat finder
        float livelyT = 0.f;  // how long the room's been lively (talking, the TV, typing), a sign someone's about
        double stirHeardAt = -100.0;

        float celsius = 20.f, tempNow = 20.f, tempBase = 20.f;
        double tempAt = -10.0, lastCold = -10.0;
        bool tempInit = false;

        // touch gestures
        float path = 0.f, turn = 0.f;
        double lastTapT = -10.0, lastSwipe = -10.0;
        V2 lastDir, lastTapPos;
        bool dirInit = false, held = false;
        bool spent = false;  // this touch already did its job (silenced the alarm, say), so the rest of it does nothing
        bool second = false;  // this touch came right after a tap in the same spot: a double tap, or tap-and-hold
        bool talk = false;    // that second touch is being held: press-to-talk, listening until it lets go
        int swipes = 0;

        // how long it's been sitting still, so being picked up afterwards counts as you being there
        float stillT = 0.f;

        // being carried around without an IMU, e.g. a host's window being dragged (pet_feed_carried)
        V2 carry;
        double carryAt = -10.0;

        // battery (pet_feed_battery). battPct < 0: no reading yet
        float battPct = -1.f, prevPct = -1.f;
        double battAt = -1000.0;
        bool plugged = false, prevPlugged = false, battInit = false;

        // the BOOT button: clicks are counted until the gap between them runs out
        bool btnWas = false, btnHeld = false, btnLong = false;
        double btnDownT = 0.0, btnUpT = -10.0;
        int btnClicks = 0;
    } sn;

    // The boot animation's clock and state (see revealStep). plan picks which boot is playing.
    float bootTuck = 1.f, revealOneIn = 1.f;
    double bootStart = -100.0;
    const RevealPlan* plan = &kBootPlan;
    bool bootBurst[3] = {false, false, false}, revealOn = false, lookSwapped = false;
    // During the boot the eyes start as one ball of light that divides into two (or, for a change of
    // look, two that merge and divide again). revealStep fills this in; the drawing reads it.
    struct Blob {
        bool on = false;
        bool merged = false;  // drawn as one shape: the left eye carries the right's outline and the neck between
        float k = 0.f;        // 0 the eye's own outline .. 1 a round blob
        float r = 0.f;        // the blob's radius, face units
        float x = 0.f;        // its centre's distance from the middle, face units
        float home = 1.f;     // 0 at the blob's centre .. 1 at the eye's own place (it overshoots)
        float light = 0.f;    // 0 the eye's own colours .. 1 the ball's light
        float pupil = 1.f;    // pupil size, 0 for none. Overshoots as the pupils pop up
        V2 sq{1.f, 1.f};      // the blob's squash & stretch, along `axis` and across it
        float axis = 0.f;     // radians; it turns while the ball swirls
        float shiver = 0.f, strain = 0.f;
    } blob;
    struct Sparkle {
        V2 p;
        float life = 0.4f, size = 0.05f;
        double born = -100.0;
    } sparkles[10];
    float bt() const { return t - bootStart; }
    bool booting() const { return seq == kBoot || seq == kClassic || classicOn || seq == kPowerOn || seq == kBootPick || bootPick; }  // touch waits for it
    bool revealing() const { return seq == kBoot || seq == kReveal || seq == kClassic || seq == kPowerOn; }

    // The battery display: the eyes tuck away and the screen fills with liquid to the charge level for
    // a few seconds (battUntil), with bubbles while it's charging.
    float battFill = 0.f;  // how far up the liquid is: battLvl clamped to 0..1
    Spring battLvl;        // the liquid's level: pours in, sloshes past the mark and back, drains away after
    // bubbles in the battery liquid, drifting up through it, wobbling, and popping at the top
    struct Bubble {
        float x = 0.f, x0 = 0.f, y = 0.f, r = 0.f, v = 0.f, ph = 0.f, a = 0.f, pop = -1.f;
        bool on = false;
    };
    static constexpr int kBubN = 10;
    Bubble bubs[kBubN];
    double nextBubAt = 0.0;
    double battUntil = -1.0;
    float resetHold = 0.f;  // 0..1, how far into the long press that does a factory reset

    // ---- clock and timer. There's no on-screen UI: when it shows the time, the timer, or the mute
    // state, its eyes turn into the picture ("peek") and back. wallUnix/wallAt is the last wall clock
    // the host fed (pet_feed_time); hasTime() trusts it for 10 s.
    double wallUnix = 0.0;
    double wallAt = -1000.0;
    int tzMin = 0;
    enum { PEEK_NONE, PEEK_CLOCK, PEEK_TIMER, PEEK_MUTE, PEEK_UNMUTE, PEEK_STOPWATCH, PEEK_DICE, PEEK_COIN, PEEK_YES,
           PEEK_NO, PEEK_ALARM, PEEK_REMIND, PEEK_DIAL, PEEK_ALARMS, PEEK_MAZE };  // what its eyes become (pet_state_t.peek: keep the old numbers)
    // a timer of an hour or more (or the dial wound that far): shown as h:mm:ss
    long long longTimeSecs() const {
        if (picture == PEEK_DIAL) return dialKind != DK_ALARM ? (long long)dialShown * 60 : 0;
        if (picture == PEEK_TIMER) return (long long)std::ceil(timerOn ? timerLeft() : timerSetFor);
        return 0;
    }
    bool longTimePicture() const { return longTimeSecs() >= 3600; }
    static bool digitPicture(int k) {
        return k == PEEK_CLOCK || k == PEEK_TIMER || k == PEEK_STOPWATCH || k == PEEK_ALARM || k == PEEK_REMIND || k == PEEK_DIAL;
    }
    // the little tools: the stopwatch, and what the dice / coin came up
    bool swOn = false;
    double swStart = 0.0;
    float swHeld = 0.f;        // (stopped: what it came to)
    bool swUi = false;         // the stopwatch is up (BOOT / PWR are its buttons; a shake puts it away)
    double swUiTouched = 0.0;
    bool btnSw = false;        // (this BOOT press was the stopwatch's)
    int toolResult = 1;        // the die's 1..6, the coin's 0 heads / 1 tails
    int toolSeed = 0;          // (which faces the die tumbles through)
    int toolAsk = 0;           // yes / no: 1 yes, 2 no, waiting for its think to end
    double toolAskAt = 0.0;
    int toolReact = 0;         // after the die: 6 is great, 1 is a shame
    double toolReactAt = 0.0;
    float swElapsed() const { return swOn ? (float)(t - swStart) : swHeld; }
    int peek = PEEK_NONE;
    float peekK = 0.f, peekSide = 1.f;
    double peekStart = 0.0, peekEnd = 0.0;
    int peekDigits[4] = {-1, -1, -1, -1};  // left tens, left ones, right tens, right ones (-1 = blank)
    float clockMorph = 0.f;                      // 0 = eyes .. 1 = the eyes have become the picture
    int picture = PEEK_NONE;                     // the picture they're becoming (kept while they flow back)
    double pictureLandT = -100.0;                 // when it landed
    double toolPopT = 1e9;                        // a tool: when it popped out (the eyes gone)
    bool toolLeaving = false;                     // (and it's going: the eyes coming back)
    // a digit that changes rolls, like a reel: the old one out, the new one in
    int digitsShown[4] = {-1, -1, -1, -1}, rollFrom[4] = {-1, -1, -1, -1};
    float rollK[4] = {1.f, 1.f, 1.f, 1.f}, rollDir[4] = {1.f, 1.f, 1.f, 1.f};  // +1: up (counting up), -1: down
    Spring digitJel[4];  // each digit's own squash as it lands from a roll
    Spring clockOffX;  // in digit heights: slides the time sideways so the lit strokes sit centred
    bool timerOn = false, ringing = false;
    double timerEndUnix = 0.0;
    float timerSetFor = 0.f;
    double timerEndT = 0.0, ringStart = 0.0, nextChime = 0.0, nextWatch = 0.0;
    int lastCountdown = -1;
    bool hasTime() const { return t - wallAt < 10.f; }
    // what the timer is: a plain one, a focus session, the break after one
    enum { TK_PLAIN, TK_FOCUS, TK_BREAK };
    int timerKind = TK_PLAIN;
    int focusRounds = 0;        // focus sessions done in a row (every 4th break is a long one)
    float focusLen = 1500.f;    // (how long you like them: the last one asked for)
    bool focusReady = false;    // a break's over: BOOT (or "focus") starts the next
    double focusReadyT = 0.0;
    bool focusing() const { return timerOn && timerKind == TK_FOCUS; }
    // how it's ringing: a timer's alarm, the alarm clock, or a reminder's gentle nudge
    enum { RING_TIMER, RING_ALARM, RING_NUDGE };
    int ringKind = RING_TIMER;
    // the alarm clock (up to 4 alarms, each maybe every day, on or off) and a reminder (one), by the wall clock
    struct AlarmSlot {
        int min = 0;             // its time, minutes past midnight (local)
        bool daily = false, on = false;
        double at = 0.0;         // when it next rings (on)
    };
    static constexpr int kAlarms = 4;
    AlarmSlot alarms[kAlarms];
    int nAlarms = 0;
    double snoozeUnix = 0.0, remindUnix = 0.0, alarmShowAt = 0.0;
    bool remindAbs = false;
    int snoozes = 0;
    double nextAlarmAt() const {  // (the soonest one on: UTC seconds, 0 = none)
        double w = 0.0;
        for (int i = 0; i < nAlarms; i++)
            if (alarms[i].on && alarms[i].at > 0.0 && (w <= 0.0 || alarms[i].at < w)) w = alarms[i].at;
        return w;
    }

    // ---- memory and personality (see pet_memory.h). `mem` is what's saved to flash; the rest is
    // working state. The *W floats are 0..1 weights that fade in and out and colour the idle face.
    Memory mem;
    bool memDirty = true, memUrgent = true, memSavedAsleep = false, memLoaded = false, memSynced = false;
    double memSavedT = -1000.0, memMinuteT = -1000.0, seenT = 0.0, seenFullT = -1000.0;
    double memShift = 0.0, memLastNow = 0.0;      // memShift: seconds skipped by pet_memory_time_travel (tests); memLastNow: last frame's clock
    float greetAway = -1.f;
    double greetUntil = 0.0;     // a greeting is owed until then, waiting for a free moment
    bool celebrate = false;
    float grudgeW = 0.f, waitW = 0.f, mopeyW = 0.f;
    double nextDoor = 0.0, nextFond = 40.0, lastScareT = -1000.0;
    int waiting = 0, touchPets = 0, hurtStreak = 0;
    uint32_t wokeHours = 0;  // bitmask of hours today it woke up by itself to wait for you
    int32_t wokeForYouDay = -1;  // the day it last woke up by itself for your morning
    double pinnedAt = -1.0;  // a bedtime you told it ("good night", or the host saying you've gone at night): see stir
    double goneAt = -1.0;    // when the host said you'd gone (pet_feed_presence); -1 once you're back

    // ---- voice commands. Press-to-talk: the host does the speech recognition and hands the words to
    // heard(). It never answers in words, only with chirps and faces.
    int listening = 0;  // 0 not, 1 listening, 2 let go and waiting for the words
    float listenBob = 0.f;
    double listenT0 = 0.0, listenStop = 0.0;
    int cmdPending = PET_CMD_NONE;
    float cmdSecs = 0.f;
    double cmdAt = 0.0;
    double nowUnix() const { return wallUnix + (double)(t - wallAt); }
    float timerLeft() const {
        if (!timerOn) return -1.f;
        if (timerEndUnix > 0.0 && hasTime()) return (float)(timerEndUnix - nowUnix());
        return timerEndT - t;
    }

    // ---- sound. Everything it makes is synthesised here, no samples. Behaviour code calls sound(),
    // which drops a cue in a small lock-free ring; the host's audio thread calls renderAudio(), which
    // picks the cues up and mixes them. Add a sound by adding an SND_ kind, its length in kSoundDur,
    // and a case in renderAudio.
    struct SoundCue {
        uint8_t kind;
        float delay, amp, len;  // amp: how loud, 0..1; len: how long, for the sounds that vary
    } cues[32];
    std::atomic<uint32_t> cueHead{0}, cueTail{0};  // one writer (pet_update), one reader (the audio thread)
    std::atomic<float> volume{0.6f};
    std::atomic<bool> mutedA{false};  // the audio thread's copy of `muted`
    bool muted = false;
    bool silent = false;  // no speaker at all (a build without audio): always muted, and unmuting does nothing
    struct Voice {
        int kind = -1;
        float t = 0.f, ph = 0.f, amp = 1.f, len = 0.f, z1 = 0.f, z2 = 0.f;  // z1/z2: filter state, or a crackle's current pop
    } voices[12];
    uint32_t noise = 0x1234567u;
    double selfUntil = -10.0;  // its own sounds are playing until then, so the mic hearing them doesn't startle it
    // shortest length of each sound in seconds, in SND_ order (a cue's len can make it longer)
    static constexpr float kSoundDur[SND_N] = {0.02f, 0.014f, 0.1f, 0.6f, 1.1f, 0.12f, 0.26f, 0.22f, 0.32f,
                                               0.8f, 0.9f, 1.4f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};

    void sound(int kind, float delay = 0.f, float amp = 1.f, float len = 0.f) {
        if (muted || custSeeking) return;  // (scrubbing the studio's timeline: no sounds)
        if (kind >= SND_HELLO) {  // the newer sounds aren't in this engine: "done" is the set and a ting, the rest are quiet
            if (kind == SND_DONE) {
                sound(SND_SET, delay, amp);
                sound(SND_TING, delay + 0.45f, amp);
            }
            return;
        }
        // focusing: it keeps quiet with you (only what you asked for, and the end, make a sound)
        if (focusing() && kind != SND_SET && kind != SND_MMHM && kind != SND_HUH && kind != SND_CHIME && kind != SND_TING &&
            kind != SND_BEEP)
            return;
        const float dur = std::max(kSoundDur[kind], len);
        selfUntil = std::max(selfUntil, t + delay + dur + 0.25f);  // 0.25 s for speaker/mic latency and the room's echo
        const uint32_t h = cueHead.load(std::memory_order_relaxed);
        if (h - cueTail.load(std::memory_order_acquire) >= 32u) return;  // ring full (audio not running?): drop it
        cues[h % 32u] = {(uint8_t)kind, delay, amp, dur};
        cueHead.store(h + 1u, std::memory_order_release);
    }

    // A struck bell: a 3 ms attack, an exponential decay, and two quieter overtones. tau < 0 is silence,
    // so notes can be staggered by passing tau - offset.
    static float bell(float f, float tau, float decay) {
        if (tau < 0.f) return 0.f;
        const float a = std::min(1.f, tau / 0.003f) * std::exp(-tau / decay);
        return a * (std::sin(kTau * f * tau) + 0.4f * std::sin(kTau * 2.f * f * tau) + 0.15f * std::sin(kTau * 3.01f * f * tau));
    }

    // pet_audio_render, on the host's audio thread: fills `out` with mono 16-bit samples and returns 1
    // if any of them aren't silence (0 means the host can skip the buffer).
    int renderAudio(int16_t* out, int frames, int rate) {
        if (mutedA.load(std::memory_order_relaxed)) {  // muted: silence, and queued cues are thrown away rather than saved for later
            cueTail.store(cueHead.load(std::memory_order_acquire), std::memory_order_release);
            for (Voice& v : voices) v.kind = -1;
            std::memset(out, 0, sizeof(int16_t) * (size_t)frames);
            return 0;
        }
        // pick up new cues; if all 12 voices are busy the first one gets stolen
        for (uint32_t tl = cueTail.load(std::memory_order_relaxed); tl != cueHead.load(std::memory_order_acquire);
             tl = cueTail.load(std::memory_order_relaxed)) {
            const SoundCue c = cues[tl % 32u];
            Voice* v = &voices[0];
            for (Voice& vv : voices)
                if (vv.kind < 0) {
                    v = &vv;
                    break;
                }
            v->kind = c.kind;
            v->t = -c.delay;
            v->ph = v->z1 = v->z2 = 0.f;
            v->amp = c.amp;
            v->len = c.len;
            cueTail.store(tl + 1u, std::memory_order_release);
        }
        const float* kDur = kSoundDur;
        const float vol = clampf(volume.load(std::memory_order_relaxed), 0.f, 1.f) * 0.55f, dt = 1.f / (float)rate;  // 0.55: headroom
        // one-pole low-pass coefficients for the firework bang: 1.8 kHz for the crack, 320 Hz for the rumble
        const float kCrack = 1.f - std::exp(-kTau * 1800.f * dt), kRumble = 1.f - std::exp(-kTau * 320.f * dt);
        const float popFade = std::exp(-dt / 0.0016f);  // each crackle pop dies in ~1.6 ms
        auto white = [&] {  // cheap LCG white noise, -1..1
            noise = noise * 1664525u + 1013904223u;
            return (float)(noise >> 8) / 8388608.f - 1.f;
        };
        bool any = false;
        for (int i = 0; i < frames; i++) {
            float acc = 0.f;
            for (Voice& v : voices) {
                if (v.kind < 0) continue;
                const float tau = v.t;
                v.t += dt;
                if (tau >= std::max(kDur[v.kind], v.len)) {
                    v.kind = -1;
                    continue;
                }
                if (tau < 0.f) continue;
                float x = 0.f, f = 0.f;
                switch (v.kind) {
                    case SND_TICK:  // a little ratchet clack, for a digit rolling over
                        x = 0.5f * std::sin(kTau * 2600.f * tau) * std::exp(-tau / 0.004f);
                        break;
                    case SND_CLICK: {
                        noise = noise * 1664525u + 1013904223u;
                        const float n = (float)(noise >> 8) / 8388608.f - 1.f;
                        x = (0.35f * n + 0.3f * std::sin(kTau * 1200.f * tau)) * std::exp(-tau / 0.002f);
                        break;
                    }
                    case SND_BEEP:  // the last five seconds of a countdown
                        x = 0.45f * std::sin(kTau * 1760.f * tau) * std::min(1.f, tau / 0.004f) *
                            std::min(1.f, (kDur[SND_BEEP] - tau) / 0.02f);
                        break;
                    case SND_SET:  // timer set: ding-ding, rising
                        x = 0.35f * (bell(1318.5f, tau, 0.22f) + bell(1760.f, tau - 0.11f, 0.25f));
                        break;
                    case SND_CHIME:  // the alarm: a bright little arpeggio
                        x = 0.3f * (bell(1046.5f, tau, 0.3f) + bell(1318.5f, tau - 0.12f, 0.3f) +
                                    bell(1568.f, tau - 0.24f, 0.4f));
                        break;
                    case SND_BOOP:  // perking up (it's listening, or sound is back on)
                        f = 520.f * std::pow(1.5f, std::min(tau / 0.09f, 1.f));
                        break;
                    case SND_MMHM:  // "got it": up, a gap, then down
                        f = tau < 0.1f ? 600.f + 1200.f * tau : (tau < 0.13f ? 0.f : 720.f - 500.f * (tau - 0.13f));
                        break;
                    case SND_HUH:  // didn't understand: a rising question
                        f = 420.f * std::pow(1.95f, std::min(tau / 0.18f, 1.f));
                        break;
                    case SND_TING:  // a wink's glint, or a call to a friend: a tiny, bright two-note ting
                        x = 0.22f * (bell(2637.f, tau, 0.07f) + 0.8f * bell(3520.f, tau - 0.045f, 0.09f));
                        break;
                    case SND_WHISTLE: {  // a rocket going up: a thin rising whistle with a fizz, fading as it slows
                        const float L = std::max(v.len, 0.2f), u = std::min(tau / L, 1.f);
                        const float fw = (1050.f + 1500.f * std::pow(u, 0.8f)) * (1.f + 0.015f * std::sin(kTau * 17.f * tau));
                        v.ph += kTau * fw * dt;
                        if (v.ph > kTau) v.ph -= kTau;
                        const float n = white(), fizz = n - v.z1;  // first difference: high-passed noise
                        v.z1 = n;
                        const float env = std::min(1.f, tau / 0.06f) * (1.f - smooth01(0.7f * L, L, tau));
                        x = v.amp * env * (0.2f * std::sin(v.ph) + 0.05f * fizz);
                        break;
                    }
                    case SND_BANG: {  // a burst: a sharp crack, a thump dropping in pitch, a rumble dying away
                        const float fb = 45.f + 95.f * std::exp(-tau / 0.08f);
                        v.ph += kTau * fb * dt;
                        if (v.ph > kTau) v.ph -= kTau;
                        const float n = white();
                        v.z1 += kCrack * (n - v.z1);
                        v.z2 += kRumble * (n - v.z2);
                        const float att = std::min(1.f, tau / 0.002f);
                        x = v.amp * att * (0.8f * std::sin(v.ph) * std::exp(-tau / 0.12f) + 1.6f * v.z1 * std::exp(-tau / 0.07f) +
                                           3.f * v.z2 * std::exp(-tau / 0.28f));
                        break;
                    }
                    case SND_CRACKLE: {  // a willow's glitter: little pops, thick at first, thinning out
                        const float L = std::max(v.len, 0.3f), u = tau / L;
                        if ((white() * 0.5f + 0.5f) < (70.f * (1.f - u) + 8.f) * dt) v.z1 = 0.4f + 0.6f * (white() * 0.5f + 0.5f);
                        v.z1 *= popFade;
                        x = v.amp * 0.45f * white() * v.z1 * (1.f - smooth01(0.6f, 1.f, u));
                        break;
                    }
                    default: break;
                }
                if (f > 0.f) {  // the chirps above only set a pitch: here it becomes a gliding tone with a soft envelope
                    v.ph += kTau * f * dt;
                    if (v.ph > kTau) v.ph -= kTau;
                    const float d = kDur[v.kind];
                    x = 0.4f * (std::sin(v.ph) + 0.25f * std::sin(2.f * v.ph)) * std::min(1.f, tau / 0.008f) *
                        std::min(1.f, (d - tau) / 0.03f);
                }
                acc += x;
            }
            acc *= vol;
            acc = acc / (1.f + std::fabs(acc));  // soft limit, so stacked sounds squash instead of clipping
            const int sv = (int)std::lround(acc * 32767.f);
            out[i] = (int16_t)(sv > 32767 ? 32767 : (sv < -32768 ? -32768 : sv));
            any = any || sv != 0;
        }
        return any ? 1 : 0;
    }

    // Haptics. buzz() queues a one-shot pulse (taps, thunks, ticks; amp 0..1, dur in seconds); the
    // continuous ones (purring, shivering, dizziness, the reset countdown) are worked out in haptic().
    // The host reads haptic() once a frame and drives the motor with it.
    struct Pulse {
        double at = -100.0;
        float dur = 0.f, amp = 0.f;
    } pulses[12];
    double hapticFrom = 0.0;  // start of the frame being reported, so a pulse shorter than a frame still gets felt

    void buzz(float amp, float dur, float delay = 0.f) {  // reuses whichever slot finishes soonest
        if (custSeeking) return;  // scrubbing the studio's timeline: no buzzes
        Pulse* best = &pulses[0];
        for (Pulse& pl : pulses)
            if (pl.at + pl.dur < best->at + best->dur) best = &pl;
        best->at = t + delay;
        best->dur = dur;
        best->amp = amp;
    }

    float haptic() {
        const double from = hapticFrom;
        hapticFrom = t;
        float h = 0.f;
        for (const Pulse& pl : pulses)  // a pulse anywhere in this frame counts, so short taps aren't lost
            if (pl.at < t + 1e-4f && pl.at + pl.dur > from) h = std::max(h, pl.amp);
        if (shown == XP_PURR) h = std::max(h, 0.3f + 0.2f * (0.5f + 0.5f * std::sin(kTau * 3.2f * tw)));  // purr: 3.2 Hz throb
        if (t < shiverUntil && shiverAmt > 0.f)  // an 11 Hz stutter: cold, scared, yawning, stretching
            h = std::max(h, std::min(shiverAmt, 1.f) * (std::sin(kTau * 11.f * tw) > 0.f ? 0.55f : 0.15f));
        if (dizzy > 0.05f) h = std::max(h, 0.5f * dizzy * std::fabs(std::sin(spinPh)));
        if (resetHold > 0.f)  // the factory-reset hold: faster and stronger as it gets close
            h = std::max(h, resetHold * (std::sin(kTau * (5.f + 9.f * resetHold) * tw) > 0.f ? 0.95f : 0.25f));
        if (seq == kBoot && plan == &kBootPlan && bt() >= kOrbCharge0 && bt() < kBootPlan.intro)  // the boot's charging rumble
            h = std::max(h, 0.15f + 0.45f * smooth01(kOrbCharge0, kBootPlan.intro, bt()));
        if (blob.on && blob.strain > 0.f)  // the ball straining as it divides, or swirling
            h = std::max(h, blob.strain * (std::sin(kTau * 13.f * tw) > 0.f ? 0.5f : 0.15f));
        return clampf(h, 0.f, 1.f) * P()[P_SENSE_HAPTICS];  // the haptics strength setting scales everything
    }
    Spring battUi;
    // Everything drawn that isn't the eyes: the battery, floating hearts, the boot orb, fireworks and
    // so on. It's rebuilt as outlines (face units) every frame and filled by the rasteriser; `box` and
    // the other Box fields are what changed, so only that part of the screen is redrawn.
    struct UiScene {
        bool on = false;
        V2 outer[48], inner[48], fill[48], nub[16], bolt[8], sparkle[10][16];
        int nFill = 0, nBolt = 0, nSparkle = 0;
        V2 heart[10][32];  // hearts floating up, or the other floaters (snow, notes, bolts) flagged below
        float heartA[10] = {};
        bool heartSnow[10] = {}, heartNote[10] = {}, heartBolt[10] = {};
        int nHeart = 0;
        // the boot: a ball of light with a soft glow and motes drifting into it (then it splits into the eyes)
        V2 orb[40], halo[2][40], motes[8][10];
        float orbA = 0.f, haloA[2] = {0.f, 0.f}, moteA = 0.f;
        int nMotes = 0;
        // the power-on (kPowerOn): flat shapes in layers, painted in order. The speck and its halo, the pop's
        // flash and rings, then the little Saturn: its ring's back half, the planet, the dark gap where the
        // ring crosses in front of it, the front half. A layer is its parts filled as one (kPwrFill), or each
        // on its own and united (kPwrUnion: the ring is a chain of quads and discs, which may overlap any
        // which way), or a plain round disc or ring worked out row by row (kPwrRound: the pop's flash and
        // rings, which span a lot of screen but cover little of it; only the pixels they touch are visited).
        static constexpr int kPwrPts = 2560, kPwrParts = 160, kPwrLayers = 10;  // (the power-on: ~1100 and ~110 at the most; the clock mid-change, ~2000)
        V2 pwrPts[kPwrPts];
        Contour pwrCs[kPwrParts];
        Box pwrBox[kPwrParts];  // each part's bounds, so a band only looks at the parts that reach it
        struct PwrLayer {
            int c0, nc;  // its parts: pwrCs[c0] onwards
            RGB col;
            float a;
            int kind;
            Box box;
            float cx, cy, r0, r1;  // kPwrRound only: its centre and radii in pixels (r0 is 0 for a disc)
        } pwrLayer[kPwrLayers];
        static constexpr int kPwrFill = 0, kPwrUnion = 1, kPwrRound = 2;
        int nPwrPts = 0, nPwrCs = 0, nPwrLayers = 0;
        // the stopwatch, running: only the figures that changed need drawing again (a hundredth's two digits,
        // most frames), so a frame costs the board next to nothing
        bool swTight = false;
        Box swTightBox;
        Box swHeldBox;  // (all of the stopwatch, while only its changed figures were being redrawn)
        // the time left on a timer / focus session / break: an arc round the edge of the screen, from the top
        // clockwise, over a faint track. Drawn on its own, row by row: as it shrinks, only its tip is redrawn
        bool ring = false;
        float ringCx = 0.f, ringCy = 0.f, ringR = 0.f, ringW = 0.f, ringFrac = 0.f, ringA = 0.f;
        V2 ringS{0.f, -1.f};  // (the top, on the screen as it's turned)
        RGB ringCol;
        float ringOpen = 0.f, ringReach = 0.f;  // being wound: swollen, and reaching for the finger (ringF)
        V2 ringF{0.f, -1.f};
        int swPrev[9] = {}, swPrevN = -1;
        bool batt = false;
        // the battery as liquid behind its eyes: the surface height per screen column (upright pixels), its
        // colours, the bubbles rising while it charges, and the boxes to redraw where things moved
        bool liq = false;
        float liqS[640];
        int liqW = 0;
        RGB liqBody, liqTop, liqBub;
        float bubX[10], bubY[10], bubR[10], bubA[10], bubPop[10];  // bubPop: < 0 whole, 0..1 bursting
        int nBub = 0;
        Box liqBox, bubBox[10];
        float low = 0.f;  // 0..1, how far the fill has turned red (battery low)
        Box box;
        // New Year's fireworks in the sky behind the eyes: each slot is a rocket or a burst of streaks
        static constexpr int kFwLive = 8, kFwSparks = 18;
        V2 fw[kFwLive][kFwSparks * 6], fwFlash[kFwLive][12];
        float fwA[kFwLive] = {}, fwFlashA[kFwLive] = {};
        int fwN[kFwLive] = {}, fwCol[kFwLive] = {};  // fwCol -1 marks a rocket
        int nFw = 0;
        Box skyBox;
        // the weather (clouds, rain and its splashes, a bolt and its flash, the sun or moon, fog):
        // shapes of one or more contours, each its own colour and fade
        static constexpr int kWxPts = 1200, kWxShapes = 64;
        V2 wxPts[kWxPts];
        struct WxShape {
            int off, n, nc;  // nc contours of n points each, from wxPts[off]
            float a;
            uint32_t col;
        } wx[kWxShapes];
        int nWxPts = 0, nWx = 0;
    } ui;

    EyeScene eye[2];
    struct PupilCache {
        int shape = -99, n = 0, nh = 0;
        float aspect = 0.f;
        V2 pu[N_PUPIL], ho[N_HOLE];
    };
    PupilCache pupilCache[2];  // pupil outlines are slow to build: cached, two at most (one per eye)
    int pupilCacheNext = 0;
    Box prevBox, dirty;
    Box prevBub[10], dirtyBub[10];  // each bubble's own little box: where it was and where it is
    Box prevLiq, dirtyLiq;  // the liquid's surface gets its own rect, so it doesn't stretch the eyes' box across the screen
    bool fullDirty = true;
    int turn = 0;  // quarter turns clockwise the screen is mounted at (pet_set_screen_turn); drawn already turned
    // How fast the picture is changing (pet_screen_motion), so the host can drop the frame rate when
    // it's nearly still: the fastest-moving point of the eyes' outlines in the last update. The body
    // outline is compared point by point; the pupil and lids only by their bounds.
    float motionPx = 1e6f;
    V2 motionBody[2][N_BODY];
    float motionBox[2][4][4] = {};
    int motionN[2][4] = {};
    bool motionInit = false;
    pet_scratch scratch;  // working memory for plain pet_render(); callers rendering on several cores bring their own

    ~pet() {
        delete guest;
        customUnload();
    }
    pet(const pet&) = delete;
    pet& operator=(const pet&) = delete;
    pet(int w, int h, uint32_t seed) : W(w), H(h), rng(seed) {
        for (int i = 0; i < P_COUNT; i++) val[i] = cur[i] = kParams[i].def;
        for (int e = 0; e < 2; e++) {
            const float* p = e == 1 ? gExpr[PET_EXPR_NEUTRAL].r : gExpr[PET_EXPR_NEUTRAL].l;
            for (int c = 0; c < POSE_N; c++) {
                pose[e][c].reset(p[c]);
                poseGoal[e][c] = p[c];
            }
        }
        bounce.reset(1.f);
        for (Spring& j : jel) j.reset(1.f);
        for (Spring& j : digitJel) j.reset(1.f);
        lean.reset(1.f);
        for (float& ph : driftPhase) ph = rng.range(0.f, kTau);
        for (float& ph : feelPh) ph = rng.range(0.f, kTau);
        for (int e = 0; e < 2; e++)
            for (int c = 0; c < POSE_N; c++) poseTgt[e][c] = poseGoal[e][c];
        nextBlink = rng.range(0.8f, 2.5f);
        nextMoment = rng.range(3.f, 6.f);
        nextBit = rng.range(6.f, 12.f);
        mem = newMemory(seed);  // a fresh personality from the seed; a host with a saved memory loads it over this
        buildScene();
    }

    const float* P() const { return cur; }

    // ------------------------------------------------------------ behavior
    // Waking, sleeping and sequences. A sequence (seq) is a keyed little animation from the tables
    // above; while one plays it owns the face. endSeq() hands control back to the idle behaviour.

    // what woke it last, for the host's log (pet_wake_reason); "-" while it's asleep
    const char* wakeWhy = "";
    void wake(const char* why) {  // activity(), with a reason in case it wakes it
        if (asleep) wakeWhy = why;
        activity();
    }
    void activity() {
        lastActivity = t;
        chainBit = chainNext = -1;
        dozedAlone = false;
        if (asleep) {
            if (!wakeWhy[0] || wakeWhy[0] == '-') wakeWhy = "something";  // a caller that didn't give a reason
            asleep = false;
            if (imoodForced < 0) setIdleMood(rng.f01() < 0.6f ? IM_SLEEPY : pickMood(0.f), false);  // 60% of wake-ups start in the sleepy mood
            feel.energy = std::min(feel.energy, 0.3f);  // still drowsy for a minute or so
            if (!customTrigger(dp::TRIG_WAKE)) playSequence(kWake, (int)(sizeof(kWake) / sizeof(kWake[0])));
        } else if (seq == kFallAsleep) {  // nudged while dozing off: it snaps out of it
            endSeq();
            startBlink();
        } else if (bit >= 0 && bitAuto) {  // you're back: it drops whatever idle bit it was doing
            endSeq();
        }
    }

    void fallAsleep() {
        if (asleep || seq == kFallAsleep || swUi) return;
        dozedAlone = false;
        if (customTrigger(dp::TRIG_SLEEP)) {
            custSleepAfter = true;
            return;
        }
        playSequence(kFallAsleep, (int)(sizeof(kFallAsleep) / sizeof(kFallAsleep[0])));
    }

    // Face-down on the table: nobody can see the screen, so it skips the dozing-off animation.
    void sleepNow() {
        wakeWhy = "-";
        asleep = true;
        temp = -1;
        endSeq();
    }

    // Woken by a loud bang there's no stretch and yawn: the eyes fly open.
    void wakeStartled() {
        asleep = false;
        lastActivity = t;
        endSeq();
        nudge(-0.1f, 0.4f, 0.2f);  // jolted awake
        setTemp(PET_EXPR_SURPRISED, 0.9f);
        bounce.v -= 1.2f;
        nextBlink = t + rng.range(0.9f, 1.4f);
    }

    void playSequence(const SeqKey* keys, int n) {
        if (cust && cust->nRedos && keys != custKeys.data()) {  // the owner redid this one: theirs instead
            const int id = storyId(keys);
            for (int i = id >= 0 ? 0 : cust->nRedos; i < cust->nRedos; i++)
                if (cust->redos[i].story == id && customPlay(cust->redos[i].clip)) {
                    for (int k = 0; k < n; k++) custSleepAfter = custSleepAfter || keys[k].act == ACT_SLEEP;
                    return;
                }
        }
        endSeq();
        seq = keys;
        seqN = n;
        seqI = 0;
        seqMirrors = false;
        seqStart = t;
        temp = -1;
        nMoment = 0;
    }

    void endSeq() {
        seq = nullptr;
        slideBackNow();
        if (t >= loveStart && t < loveEnd) loveEnd = std::max(t, loveStart + kSwap);  // heart eyes end with the sequence
        if (bit >= 0) {
            bit = -1;
            crossUntil = std::min(crossUntil, t);
            nextMoment = std::max(nextMoment, t + 2.5f);  // a breather before the next head tilt
        }
        seqLookOn = arcOn = false;
        eyesFrom = eyesTo = {0.f, 0.f};
        eyesDur = 0.f;
        momRoll = momYaw = 0.f;
        momLean = 1.f;
    }

    // ---- Hex packs (pet_custom.h)
    static int storyId(const SeqKey* keys) {
        for (int i = 0; i < kBitCount; i++)
            if (kBits[i].keys == keys) return i;
        for (int i = 0; i < kStoryCount; i++)
            if (kStories[i].keys == keys) return kStoryBase + i;
        return -1;
    }
    static Expr* faceBackup() {  // the engine's own faces, from before any pack redid them
        static Expr saved[PET_EXPR_COUNT];
        static bool have = false;
        if (!have) {
            for (int i = 0; i < PET_EXPR_COUNT; i++) saved[i] = gExpr[i];
            have = true;
        }
        return saved;
    }
    void customUnload() {
        if (custClip >= 0 && seq == custKeys.data()) endSeq();
        custClip = custPending = -1;
        if (cust) {
            Expr* saved = faceBackup();
            for (int i = 0; i < cust->nFaces; i++)
                if (cust->faces[i].face < PET_EXPR_COUNT) gExpr[cust->faces[i].face] = saved[cust->faces[i].face];
            dp::customFree(cust);
            cust = nullptr;
        }
    }
    bool customLoad(const uint8_t* bytes, size_t len) {
        float neutral[2][dp::CUSTOM_POSE_CH];
        Expr* saved = faceBackup();
        std::memcpy(neutral[0], saved[PET_EXPR_NEUTRAL].l, sizeof(neutral[0]));
        std::memcpy(neutral[1], saved[PET_EXPR_NEUTRAL].r, sizeof(neutral[1]));
        dp::CustomPack* pk = len ? dp::customParse(bytes, len, neutral) : nullptr;
        if (len && !pk) return false;
        customUnload();
        cust = pk;
        if (!cust) return true;  // (an empty pack: back to how he came)
        custRuleAt.assign(cust->nRules, -1e9);
        for (int i = 0; i < cust->nFaces; i++) {
            const dp::CustomFace& f = cust->faces[i];
            if (f.face >= PET_EXPR_COUNT) continue;
            std::memcpy(gExpr[f.face].l, cust->poses[f.pose].v[0], sizeof(gExpr[f.face].l));
            std::memcpy(gExpr[f.face].r, cust->poses[f.pose].v[1], sizeof(gExpr[f.face].r));
        }
        return true;
    }
    bool customOnlyMine(int face) const {  // a redone face shown as it was made, without his variants
        if (!cust) return false;
        for (int i = 0; i < cust->nFaces; i++)
            if (cust->faces[i].face == face) return (cust->faces[i].flags & 1) != 0;
        return false;
    }
    static constexpr float kCustTail = 0.15f;  // a clip blends in over this, and (not looping) back to him after its end
    bool customPlay(int clip) {
        if (!cust || clip < 0 || clip >= cust->nClips) return false;
        custSnapIn = false;
        const dp::CustomClip& C = cust->clips[clip];
        custKeys.clear();
        for (int i = 0; i < C.nEvents; i++) {
            const dp::CustomEvent& E = C.events[i];
            static const uint8_t ok[] = {ACT_BLINK, ACT_BOUNCE, ACT_GLANCE, ACT_SHIVER, ACT_LOOK, ACT_EYES, ACT_ARC, ACT_HEAD,
                                         ACT_LEAN, ACT_KICK, ACT_CROSS, ACT_HOME, ACT_BUZZ, ACT_SPARKLE, ACT_SOUND, ACT_JELLY,
                                         ACT_GLINT, ACT_LOVE};
            if (std::find(std::begin(ok), std::end(ok), E.act) == std::end(ok)) continue;
            SeqKey k{E.t, -1, 1.f, E.act, E.a, E.b, E.c};
            auto at = std::upper_bound(custKeys.begin(), custKeys.end(), k, [](const SeqKey& a, const SeqKey& b) { return a.at < b.at; });
            custKeys.insert(at, k);
        }
        // (a clip that doesn't loop plays all of its length, then hands back to him over a short tail)
        custKeys.push_back(SeqKey{(C.flags & 1) ? C.length : C.length + kCustTail, -1, 1.f, (C.flags & 1) ? (int)ACT_NONE : (int)ACT_END, 0.f, 0.f, 0.f});
        battUntil = std::min(battUntil, t);  // (a status display showing goes away for it)
        playSequence(custKeys.data(), (int)custKeys.size());
        seqSide = 1.f;  // (just as made: never the mirror image a story of his last played)
        for (Heart& h : hearts)  // (his own music notes from before don't float on over it)
            if (h.note) h.life = 0.f;
        custClip = clip;
        custW = 0.f;
        custPending = -1;
        return true;
    }
    bool customPlaying() {
        if (custClip >= 0 && (!cust || seq != custKeys.data())) {
            custClip = -1;
            if (custSleepAfter) {
                custSleepAfter = false;
                wakeWhy = "-";
                asleep = true;
            }
        }
        return custClip >= 0;
    }
    // A trigger happened: true if a rule played something instead of his own reaction.
    bool customTrigger(int trig, int detail = -1, bool canReplace = true) {
        if (!cust) return false;
        const float now = hasTime() ? todMin(memNow()) : -1.f;
        for (int i = 0; i < cust->nRules; i++) {
            const dp::CustomRule& R = cust->rules[i];
            if (R.trigger != trig || (R.detail >= 0 && R.detail != detail)) continue;
            if (!(R.when & (asleep ? 2 : 1))) continue;
            if (R.from != R.to) {
                if (now < 0.f) continue;
                const bool in = R.from < R.to ? (now >= R.from && now < R.to) : (now >= R.from || now < R.to);
                if (!in) continue;
            }
            if (t - custRuleAt[i] < (double)R.cooldown) continue;
            if (R.chance < 100 && rng.f01() * 100.f >= (float)R.chance) continue;
            custRuleAt[i] = t;
            if (R.action == 1) {  // a face for a few seconds
                if (R.target < PET_EXPR_COUNT) setTemp((int)R.target, 3.f);
                return canReplace && R.mode == 0;
            }
            if (canReplace && R.mode == 0) {
                if (asleep) wakeWhy = "-", asleep = false;
                customPlay(R.target);
                return true;
            }
            custPending = R.target;
            custPendingUntil = t + 8.0;
            return false;
        }
        return false;
    }
    // Every frame (before the physics): the clip's pose for now; a pending one when he's free; time rules.
    void customStep() {
        if (cust && hasTime()) {
            const int m = (int)todMin(memNow());
            if (m != custMinute) {
                if (custMinute >= 0) customTrigger(dp::TRIG_TIME, m);
                custMinute = m;
            }
        }
        if (custPending >= 0 && !customPlaying()) {
            if (t > custPendingUntil) custPending = -1;
            else if (!seq && temp < 0 && !asleep) customPlay(custPending);
        }
        custCut[0] = custCut[1] = 9.f;
        if (!customPlaying()) {
            custW = 0.f;
            std::memset(custAdd, 0, sizeof(custAdd));
            return;
        }
        const dp::CustomClip& C = cust->clips[custClip];
        float lt = (float)(t - seqStart);
        if ((C.flags & 1) && lt >= C.length) {  // (round again)
            seqStart = t;
            seqI = 0;
            lt = 0.f;
        }
        // (started from the studio's paused pose, it ends paused on its last frame, as the studio then shows it:
        // not handed back to his own look for a moment first)
        if (custSnapIn && !(C.flags & 1) && lt >= C.length) custFrozen = true;
        float o[2][dp::CUSTOM_POSE_CH];
        dp::customClipPose(cust, &C, std::min(lt, C.length), o);  // (the tail holds the last pose as it hands back)
        std::memcpy(custOut, o, sizeof(o));
        if (!(C.flags & 8)) {
            float lo[2], hi[2];
            dp::customClipEnds(cust, &C, std::min(lt, C.length), LID_B, lo, hi);
            for (int e = 0; e < 2; e++) custCut[e] = std::max(cheekOf(lo[e]), cheekOf(hi[e]));
        }
        custW = custSnapIn ? 1.f : std::min(1.f, lt / kCustTail);
        if (!(C.flags & 1)) custW = std::min(custW, std::max(0.f, (C.length + kCustTail - lt) / kCustTail));
        if (C.nKeys == 0 && C.nTracks == 0) custW = 0.f;  // (only actions: his own face carries on)
        if (C.flags & 8) {  // over his own face: just its changes from its first pose, on top of whatever face he has
            float b[2][dp::CUSTOM_POSE_CH];
            dp::customClipPose(cust, &C, 0.f, b);
            const bool flip = poseFlip();
            for (int e = 0; e < 2; e++)
                for (int c = 0; c < POSE_N; c++) {
                    const int s = (e == 1) != flip ? 1 : 0;
                    custAdd[e][c] = custW * (o[s][c] - b[s][c]);
                }
        }
    }
    float customIdleWeight(int i, bool attending) const {
        const dp::CustomIdle& I = cust->idles[i];
        if (attending && !(I.flags & 1)) return 0.f;
        float w = I.weight;
        if (I.moods && !(I.moods & (1u << imood))) w *= 0.25f;  // (much likelier in the moods it suits)
        return w;
    }
    bool custSoft() const { return custFlag(2); }
    bool custFlag(int f) const { return custClip >= 0 && cust && (cust->clips[custClip].flags & f); }
    // A clip's own choices (the studio's switches): 4 his life carries on over it (blinks, breathing, darting, his
    // mood's tint, his sway), 8 it plays over his own face (its changes added to it) rather than as its own face.
    bool custOver() const { return custFlag(8); }
    // How much his own life is kept off: a held pose, or a clip that hasn't asked for it (as it blends in).
    float custQuietK() const { return custHoldOn ? 1.f : (custClip >= 0 && !custSoft() && !custFlag(4) ? clampf(custW, 0.f, 1.f) : 0.f); }
    // How much a made pose is shown just as made, 0..1: a held pose, or a clip that isn't soft (as it blends in).
    // There his own touches stay off it: the mood's tint on the lids and pupils, the bottom lid's lag, his blinks.
    float custExactK() const { return custHoldOn ? 1.f : (custClip >= 0 && !custSoft() && !custOver() ? clampf(custW, 0.f, 1.f) : 0.f); }
    void customTargets() {  // a soft clip: his springs carry him to its poses
        if (custW <= 0.f || !custSoft()) return;
        const bool flip = poseFlip();
        for (int e = 0; e < 2; e++)
            for (int c = 0; c < POSE_N; c++) poseTgt[e][c] += custW * (custOut[(e == 1) != flip ? 1 : 0][c] - poseTgt[e][c]);
    }
    void customExact() {  // after the physics: a clip (not soft) or a held pose is shown just as made
        if (custHoldOn) {
            for (int e = 0; e < 2; e++)
                for (int c = 0; c < POSE_N; c++) pose[e][c].y = custHold[e][c] - perfOff[e][c], pose[e][c].v = 0.f;
            return;
        }
        if (custW <= 0.f || custSoft() || custOver()) return;
        const bool flip = poseFlip();
        for (int e = 0; e < 2; e++)
            for (int c = 0; c < POSE_N; c++) {
                Spring& s = pose[e][c];
                const float want = custOut[(e == 1) != flip ? 1 : 0][c] - perfOff[e][c];
                s.y += custW * (want - s.y);
                if (custW >= 1.f) s.v = 0.f;
            }
    }

    bool hasBattery() const { return t - sn.battAt < 30.f && sn.battPct >= 0.f; }
    bool onPower() const { return t - sn.battAt >= 30.f || sn.battPct < 0.f || sn.plugged; }
    float batteryLow() const {  // 0 fine .. 1 nearly flat (ramps from 30% down to 3%), only while unplugged
        return (hasBattery() && !sn.plugged) ? smooth01(30.f, 3.f, sn.battPct) : 0.f;
    }
    // How long it stays up alone. By day it hardly ever sleeps; from the afternoon on it nods off a little
    // sooner as the day wears on, and at night quickly. (It stays up longer when it's waiting for you.)
    // Plugged in and it isn't night yet: no reason to nap, so it stays up and busy however long it's left
    // alone (it still goes down at your bedtime, face-down, or when you tell it to).
    bool dozedAlone = false;  // it nodded off by itself (not told to, not face-down): plugging in may wake it
    bool stayUp() const { return t - sn.battAt < 30.f && sn.plugged && nightK() < 0.3f; }
    float sleepAfter() const {
        if (stayUp()) return 1e9f;
        return P()[P_PERS_SLEEP] * dayLateness() * lerpf(1.f, 0.35f, batteryLow()) * (1.f + 2.f * waitW) *
               (goneAt >= 0.0 ? 0.4f : 1.f);  // you've gone: no one to stay up for
    }
    float dayLateness() const {  // 1 by day, falling through the evening, ~0.036 at night
        if (!hasTime() || P()[P_PERS_BODYCLOCK] < 0.5f) return 1.f;
        const float day = std::max(240.f, dayMod(mem.bedMin - mem.wakeMin));  // your waking day as it's learnt it, in minutes
        const float x = dayMod(todMin(memNow()) - mem.wakeMin);
        const float late = x < day ? x / day : 1.f;
        return lerpf(1.f, 0.12f, smooth01(0.45f, 1.f, late)) * lerpf(1.f, 0.3f, nightK());
    }
    // when it starts getting drowsy on the way there: the last 30% of that, at most 75 s
    float drowsyAt() const {
        const float s = sleepAfter();
        return s - std::min(0.3f * s, 75.f);
    }

    // ------------------------------------------------------- voice commands
    // listen(true) when the talk button goes down, listen(false) when it's let go, then heard() with
    // whatever the host's recogniser made of it. The command runs 0.45 s later, after the nod.
    void listen(bool on) {
        if (on) {
            if (listening == 1) return;
            seen();
            if (asleep) {  // it heard you: eyes straight open, no wake-up animation
                wakeWhy = "your voice (listening)";
                asleep = false;
                feel.energy = std::max(feel.energy, 0.4f);
            }
            lastActivity = t;
            if (seq) endSeq();
            if (peek != PEEK_NONE && !ringing) peekEnd = std::min(peekEnd, t);
            listening = 1;
            listenT0 = t;
            cmdPending = PET_CMD_NONE;
            sound(SND_BOOP);  // perks up
            buzz(0.3f, 0.025f);
            bounce.v -= 0.6f;
        } else if (listening == 1) {
            listening = 2;  // thinking: the words are on their way from the host
            listenStop = t;
        }
    }

    pet_command_t heard(const char* words) {
        float secs = 0.f;
        const pet_command_t cmd = parseCommand(words, &secs);
        const bool any = words && *words;
        listening = 0;
        if (temp == XP_LISTEN) temp = -1;
        if (!any) return PET_CMD_NONE;  // you said nothing: it just settles back
        customTrigger(dp::TRIG_VOICE, (int)cmd, false);
        seen();
        lastActivity = t;
        if (seq) endSeq();
        if (cmd == PET_CMD_NONE) {  // words it doesn't know: a puzzled "huh?"
            playSequence(kHuh, SEQ_N(kHuh));
            sound(SND_HUH);
            return cmd;
        }
        playSequence(kGotIt, SEQ_N(kGotIt));  // "mm-hm": a nod, then it does it
        sound(SND_MMHM);
        buzz(0.3f, 0.025f);
        cmdPending = cmd;
        cmdSecs = secs;
        cmdAt = t + 0.45f;
        return cmd;
    }

    // The little tools (asked for out loud)
    void rollDice() {
        toolResult = 1 + (int)(rng.f01() * 6.f) % 6;
        toolSeed = (int)(rng.f01() * 5.f);
        startPeek(PEEK_DICE, 4.f);
        buzz(0.3f, 0.02f, 0.75f);  // (it lands: a knock)
        buzz(0.5f, 0.03f, 1.7f);
        toolReact = toolResult == 6 ? 6 : toolResult == 1 ? 1 : 0;
        toolReactAt = t + 4.5f;
    }
    void flipCoin() {
        toolResult = rng.f01() < 0.5f ? 0 : 1;
        startPeek(PEEK_COIN, 3.9f);
        buzz(0.35f, 0.02f, 0.6f);  // the flick...
        buzz(0.55f, 0.03f, 1.85f);  // ...and it lands
        toolReact = 0;
    }
    // The stopwatch: asked for, its eyes give way to it and it stays up, a real stopwatch. BOOT starts it
    // (and after a stop, carries on), PWR stops it (and stopped, sets it back to nought); a shake puts it
    // away (still running, if it was). Left stopped and untouched ten minutes, it goes by itself.
    void openStopwatch(bool run) {
        if (asleep) wake("the stopwatch");
        startPeek(PEEK_STOPWATCH, 1e6f);
        swUi = true;
        swUiTouched = t;
        if (run) swGo();
    }
    void closeStopwatch() {
        if (!swUi) return;
        swUi = false;
        if (peek == PEEK_STOPWATCH) peekEnd = std::min(peekEnd, t);
    }
    void swGo() {  // start, or carry on from where it stopped
        swUiTouched = t;
        if (swOn) return;
        swOn = true;
        swStart = t - (double)swHeld;
        sound(SND_TICK);
        buzz(0.4f, 0.025f);
    }
    void swHalt() {
        swUiTouched = t;
        if (!swOn) return;
        swHeld = swElapsed();
        swOn = false;
        sound(SND_TICK);
        buzz(0.45f, 0.03f);
    }
    void swReset() {
        swUiTouched = t;
        swOn = false;
        swHeld = 0.f;
        buzz(0.3f, 0.02f);
        buzz(0.3f, 0.02f, 0.1f);
    }
    void startStopwatch() { openStopwatch(true); }
    void stopStopwatch() {
        swHalt();
        openStopwatch(false);  // (what it came to)
    }
    void toolStep() {
        if (toolAsk && t >= toolAskAt) {  // its answer
            const bool yes = toolAsk == 1;
            toolAsk = 0;
            if (seq == kPonder) endSeq();
            startPeek(yes ? PEEK_YES : PEEK_NO, 2.4f);
            if (yes) {
                bounce.v -= 0.9f;  // a nod
                head[1].v -= 2.5f;
                sound(SND_MMHM);
            } else {
                buzz(0.3f, 0.03f, 0.12f);
            }
        }
        if (toolReact && t >= toolReactAt && peek == PEEK_NONE && clockMorph <= 0.f) {
            const int r = toolReact;
            toolReact = 0;
            if (!seq && !asleep && temp < 0) {
                if (r == 6) {  // a six!
                    setTemp(XP_DELIGHT, 1.3f);
                    sparkleBurst(0.6f, 0.9f, 5, 0.07f);
                    bounce.v += 0.8f;
                } else {  // a one: oh well
                    setTemp(PET_EXPR_SAD, 1.f);
                }
            }
        }
    }

    void listenStep(float dt) {
        if (listening) {
            if (temp != XP_LISTEN || tempUntil < t + 0.1f) setTemp(XP_LISTEN, 0.3f);
            // its pupils bob with your voice: how far over the room's background it is, 4..22 dB mapped to 0..1
            const float lv = sn.soundInit && t - sn.soundAt < 0.5f ? clampf((sn.fast - sn.room - 4.f) / 18.f, 0.f, 1.f) : 0.f;
            listenBob += (lv - listenBob) * (1.f - std::exp(-dt / 0.05f));
            if (listening == 1 && t - listenT0 > 10.f) {  // 10 s: probably a stuck button, stop listening
                listening = 2;
                listenStop = t;
            }
            if (listening == 2 && t - listenStop > 2.5f) {  // no words within 2.5 s: it gives up
                listening = 0;
                if (temp == XP_LISTEN) temp = -1;
            }
        } else {
            listenBob *= std::exp(-dt / 0.1f);
        }
        toolStep();
        if (cmdPending != PET_CMD_NONE && t >= cmdAt) {
            const int cmd = cmdPending;
            cmdPending = PET_CMD_NONE;
            if (seq == kGotIt) endSeq();
            switch (cmd) {
                case PET_CMD_TIME: startPeek(PEEK_CLOCK, 3.4f); break;
                case PET_CMD_TIMER: startTimer(cmdSecs); break;
                case PET_CMD_FOCUS: startFocus(cmdSecs); break;
                case PET_CMD_BREAK: startBreak(cmdSecs, true); break;
                case PET_CMD_ALARM: setAlarm(cmdSecs); break;
                case PET_CMD_ALARM_OFF: cancelAlarm(); break;
                case PET_CMD_ALARM_SHOW: {
                    const double a = nextAlarmAt(), at = snoozeUnix > 0.0 && (a <= 0.0 || snoozeUnix < a) ? snoozeUnix : a;
                    if (at > 0.0) {
                        alarmShowAt = at;
                        startPeek(PEEK_ALARM, 3.f);
                    } else {
                        playSequence(kNope, SEQ_N(kNope));
                    }
                    break;
                }
                case PET_CMD_ALARMS: openAlarmMenu(); break;
                case PET_CMD_SNOOZE: snooze(); break;
                case PET_CMD_REMIND: setReminder(cmdSecs, false); break;
                case PET_CMD_REMIND_AT: setReminder(cmdSecs, true); break;
                case PET_CMD_REMIND_OFF: cancelReminder(); break;
                case PET_CMD_DIAL: openDial((int)cmdSecs % 10, cmdSecs >= 10.f); break;
                case PET_CMD_TIME_LEFT:
                    if (timerOn) startPeek(PEEK_TIMER, 3.f);
                    else if (remindUnix > 0.0) startPeek(PEEK_REMIND, 3.f);
                    else if (swOn) openStopwatch(false);  // (a stopwatch, then: how long it's been)
                    else playSequence(kNope, SEQ_N(kNope));  // there isn't one
                    break;
                case PET_CMD_STOP:
                    if (ringing) stopRing();
                    else if (timerOn || focusReady) stopTimer();
                    else if (swOn) stopStopwatch();
                    else playSequence(kNope, SEQ_N(kNope));
                    break;
                case PET_CMD_DICE: rollDice(); break;
                case PET_CMD_GAME: startMaze(); break;
                case PET_CMD_COIN: flipCoin(); break;
                case PET_CMD_YESNO:  // a think first (looking up one way, then the other), then the answer
                    playSequence(kPonder, SEQ_N(kPonder));
                    seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
                    seqMirrors = true;
                    toolAsk = rng.f01() < 0.5f ? 1 : 2;
                    toolAskAt = t + kPonderFor;
                    break;
                case PET_CMD_STOPWATCH: startStopwatch(); break;
                case PET_CMD_STOPWATCH_STOP:
                    if (swOn) stopStopwatch();
                    else playSequence(kNope, SEQ_N(kNope));
                    break;
                case PET_CMD_STOPWATCH_SHOW: openStopwatch(false); break;
                case PET_CMD_MUTE:
                    if (ringing) stopRing();
                    if (!muted) setMuted(true, true);
                    break;
                case PET_CMD_UNMUTE:
                    if (muted) setMuted(false, true);
                    break;
                case PET_CMD_SLEEP:  // good night: that's your bedtime (the surest sign there is)
                    closeStopwatch();
                    stir(memNow(), true);
                    pinnedAt = mem.lastStir;
                    fallAsleep();
                    break;
                case PET_CMD_MORNING:  // "good morning": a happy wiggle, shaking off the sleep
                    playSequence(kGreetWiggle, SEQ_N(kGreetWiggle));
                    seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
                    seqMirrors = true;
                    happyAfter = t + 1.6f;
                    nudge(0.15f, 0.2f, 0.1f);
                    break;
                case PET_CMD_PRAISE:  // praise: heart eyes (55%) or a happy wiggle, and a little more trust
                    if (rng.f01() < 0.55f) playSequence(kLove, SEQ_N(kLove));
                    else playSequence(kGreetWiggle, SEQ_N(kGreetWiggle));
                    seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
                    seqMirrors = true;
                    bond(TR_TRUST, 0.01f);
                    nudge(0.2f, 0.1f, 0.1f);
                    break;
                default: break;
            }
        }
    }

    // ------------------------------------------------- memory and personality
    // Its long-term side: three bond traits (trust, confidence, playfulness) that move a little a
    // day, grudges that fade by the wall clock, the hours you're usually around, your bedtime and
    // wake-up time, birthdays and milestones. memNow() is the wall clock (plus any test time shift),
    // or 0 if it doesn't know the time yet; most of this waits until it does.
    double memNow() const { return hasTime() ? nowUnix() + memShift : 0.0; }
    int32_t localDay(double now) const { return (int32_t)std::floor((now + tzMin * 60.0) / 86400.0); }
    int localHour(double now) const {
        const double s = std::fmod(now + tzMin * 60.0, 86400.0);
        return std::min(23, (int)((s < 0.0 ? s + 86400.0 : s) / 3600.0));
    }
    float trust() const { return mem.trait[TR_TRUST]; }
    float confidence() const { return mem.trait[TR_CONFIDENCE]; }
    float playfulness() const { return mem.trait[TR_PLAY]; }
    bool greeting() const {
        return seq == kGreetWiggle || seq == kGreetReunion || seq == kGreetShy || seq == kGreetSulk || seq == kCelebrate;
    }

    // A nudge to a bond trait. Returns diminish near the ends, a day's change is capped (+0.05 up,
    // -0.04 down), it forgives faster than it's hurt, and it never sinks below 0.08, so it never
    // stops responding to you.
    void bond(int i, float d) {
        float& x = mem.trait[i];
        if (d > 0.f) {
            const float dx = std::min(d * (1.f - x), std::max(0.f, 0.05f - mem.todayUp[i]));
            x += dx;
            mem.todayUp[i] += dx;
        } else if (d < 0.f) {
            const float dx = std::min(-d * (0.3f + 0.7f * x), std::max(0.f, 0.04f - mem.todayDown[i]));
            x -= dx;
            mem.todayDown[i] += dx;
        }
        x = clampf(x, 0.08f, 1.f);
        memDirty = true;
    }

    // Rough handling (made dizzy, a barrage of pokes) and it sulks. A one-off lasts seconds to a few
    // minutes, depending on its temper (sulkMinutes), how bad it was (sev 0..1), how much it trusts
    // you, and a bit of chance. Keep at it while it's still sulking and each new hurt adds more than
    // the last, up to a 6 hour cap.
    void hurt(float sev, float dTrust, float dConf) {
        bond(TR_TRUST, -dTrust);
        bond(TR_CONFIDENCE, -dConf);
        if (sev <= 0.f) return;
        const float secs = 60.f * mem.temper.sulkMinutes * (0.4f + 0.6f * sev) * lerpf(1.4f, 0.5f, trust()) *
                           rng.range(0.7f, 1.3f);
        if (mem.grudge > 0.f) {
            hurtStreak++;
            mem.grudgeHurt = std::max(mem.grudgeHurt, sev);
            mem.grudge = std::min(6.f * 3600.f, mem.grudge + secs * (float)(1 + hurtStreak));
        } else {
            hurtStreak = 0;
            mem.grudgeHurt = sev;
            mem.grudge = secs;
        }
        memDirty = memUrgent = true;
    }

    // Petting always helps it let go: each stroke takes off at least 15 s or 12% of what's left, more
    // for a cuddly, trusting pet.
    void forgive(float strokes) {
        if (mem.grudge <= 0.f) return;
        const float k = (0.5f + mem.temper.cuddly) * (0.6f + 0.8f * trust());
        mem.grudge = std::max(0.f, mem.grudge - strokes * std::max(15.f, 0.12f * mem.grudge) * k);
        memDirty = true;
    }

    int spotAt(V2 p) const {  // which of a 3x3 grid of spots on the face a touch is in (0 top left)
        const int col = std::min(2, std::max(0, (int)((p.x + 1.f) * 1.5f)));
        const int row = std::min(2, std::max(0, (int)((1.f - p.y) * 1.5f)));
        return row * 3 + col;
    }
    // ---- its body clock, tuned to your nights. It learns when you go to bed and get up from the long
    // gap in signs of you overnight (a touch, the button, picking it up, the room lively for a while),
    // then gets sleepy around your bedtime, sleeps through your night, and is groggy when you get up.
    // Times are minutes after local midnight; bedMin can run past 1440 for a bedtime after midnight.
    float todMin(double now) const {  // minutes after local midnight
        const double s = std::fmod(now + tzMin * 60.0, 86400.0);
        return (float)((s < 0.0 ? s + 86400.0 : s) / 60.0);
    }
    static float dayMod(float m) {  // into 0 .. 1440
        m = std::fmod(m, 1440.f);
        return m < 0.f ? m + 1440.f : m;
    }
    static float wrapMin(float d) { return dayMod(d + 720.f) - 720.f; }  // a difference, into -720 .. 720
    // Saying good night, or the host telling it you've gone at night, pins your bedtime: for an hour
    // after that, a few more signs of you (putting things away) don't move it. `sure` marks one of those.
    void stir(double now, bool sure = false) {  // a sign of you, at wall-clock time `now`
        if (now <= 0.0) return;
        if (!sure && pinnedAt > 0.0 && now >= pinnedAt && now - pinnedAt < 3600.0) return;
        const double last = mem.lastStir;
        if (now <= last) return;
        const bool pinned = pinnedAt > 0.0 && std::fabs(last - pinnedAt) < 1.0;
        mem.lastStir = now;
        if (!sure) pinnedAt = -1.0;
        const double gap = now - last;
        if (last <= 0.0 || gap < 3.0 * 3600.0 || gap > 12.0 * 3600.0) return;
        // A 3-12 h gap: your night, or just a long afternoon out? Its middle has to be within 5 h (3.5 h
        // once it's seen a few nights) of the middle of the nights it already knows.
        const float len = dayMod(mem.wakeMin - mem.bedMin), mid = mem.bedMin + 0.5f * len;
        if (std::fabs(wrapMin(todMin(last + 0.5 * gap) - mid)) > (mem.nights < 3 ? 300.f : 210.f)) return;
        // It learns quickly over the first three nights, then one odd night only moves it 20% of the way,
        // at most 2 h. A bedtime you told it counts for more (40%, up to 3 h).
        const float w = std::max(mem.nights < 3 ? 0.5f : 0.2f, pinned ? 0.4f : 0.f), step = pinned ? 180.f : 120.f;
        mem.bedMin = clampf(mem.bedMin + w * clampf(wrapMin(todMin(last) - mem.bedMin), -step, step), 720.f, 2160.f);
        mem.wakeMin = clampf(mem.wakeMin + w * clampf(wrapMin(todMin(now) - mem.wakeMin), -120.f, 120.f), -360.f, 1080.f);
        mem.nights++;
        memDirty = true;
    }
    // The host says you've gone (pet_feed_presence(0): the lid shut, the screen locked). At night that
    // means bed, so it settles down too and takes it as your bedtime. If the last sign of you was more
    // than 3 min before (the screen locked by itself), that last sign stands as the bedtime instead.
    void gone() {
        const double now = memNow();
        goneAt = t;
        if (now > 0.0 && now - mem.lastStir < 180.0) {
            stir(now, nightK() > 0.3f);
            if (nightK() > 0.3f) pinnedAt = mem.lastStir;
        }
        if (autoMode && !asleep && nightK() > 0.3f && peek == PEEK_NONE && !ringing) fallAsleep();
        memDirty = memUrgent = true;
    }

    // How deep into its night it is: 0 in the day, rising from 2.5 h before your bedtime, 1 through your
    // night, fading over the first hour or so after you get up. There's also a small afternoon dip
    // (0.2, about halfway through your day). Turned off when P_PERS_BODYCLOCK is off.
    float nightK() const {
        if (!hasTime() || P()[P_PERS_BODYCLOCK] < 0.5f) return 0.f;
        const float len = dayMod(mem.wakeMin - mem.bedMin), x = dayMod(todMin(memNow()) - mem.bedMin);
        auto eve = [](float s) { return smooth01(-150.f, 30.f, s); };        // s: minutes from your bedtime
        auto morn = [](float u) { return 1.f - smooth01(-30.f, 75.f, u); };  // u: minutes from getting up
        if (x < len) return std::min(eve(x), morn(x - len));
        const float up = x - len, dip = (up - 0.47f * (1440.f - len)) / 50.f;  // the afternoon dip, about halfway through your day
        return std::max({eve(x - 1440.f), morn(up), 0.2f * std::exp(-dip * dip)});
    }

    int favouriteSpot() const {  // the spot it's been petted on most (needs a score of 20), or -1
        int best = -1;
        for (int i = 0; i < 9; i++)
            if (mem.spot[i] >= 20.f && (best < 0 || mem.spot[i] > mem.spot[best])) best = i;
        return best;
    }
    bool usualHour(int h) const { return mem.days >= 3 && mem.hours[h] >= 0.4f; }  // you're often around in hour h
    int routineHour() const {
        int best = -1;
        for (int h = 0; h < 24; h++)
            if (usualHour(h) && (best < 0 || mem.hours[h] > mem.hours[best])) best = h;
        return best;
    }

    // At each local midnight: the hours it saw you that day go into its routine (a slow 12% average),
    // favourite spots fade a little, and a day without you lets its traits drift 3.5% back toward its
    // own nature. Days missed while it was off are caught up, up to 400.
    void dayTick(double now) {
        const int32_t day = localDay(now);
        if (mem.dayDone < 0 || day < mem.dayDone) {
            mem.dayDone = day;
            return;
        }
        if (day == mem.dayDone) return;
        const int n = std::min(day - mem.dayDone, (int32_t)400);
        for (int k = 0; k < n; k++) {
            const int32_t ended = mem.dayDone + k;
            for (int h = 0; h < 24; h++) mem.hours[h] = 0.88f * mem.hours[h] + 0.12f * (float)((mem.todayHours >> h) & 1u);
            mem.todayHours = 0;
            for (float& sp : mem.spot) sp *= 0.985f;  // so favourites can change
            for (int i = 0; i < TR_N; i++) {
                if (ended != mem.lastDay) mem.trait[i] += (traitBase(mem.temper, i) - mem.trait[i]) * 0.035f;
                mem.todayUp[i] = mem.todayDown[i] = 0.f;
            }
        }
        mem.dayDone = day;
        wokeHours = 0;
        memDirty = true;
    }

    void markSeen(double now) {
        dayTick(now);
        const int32_t day = localDay(now);
        if (day != mem.lastDay) {  // a new day together: the streak, and day-count milestones
            mem.streak = mem.lastDay == day - 1 ? mem.streak + 1 : 1;
            mem.days++;
            mem.lastDay = day;
            static const int kMiles[4] = {7, 30, 100, 365};
            for (int i = 0; i < 4; i++)
                if (mem.days >= kMiles[i] && !(mem.milestones & (1u << i))) {
                    mem.milestones |= 1u << i;
                    celebrate = true;
                }
            if (mem.born > 0.0) {  // its birthday: the date it first woke up
                int by, bm, bd, y, m, d;
                civilFromDays(localDay(mem.born), by, bm, bd);
                civilFromDays(day, y, m, d);
                if (y > by && m == bm && d == bd && mem.birthdayYear != y) {
                    mem.birthdayYear = y;
                    celebrate = true;
                }
            }
            memDirty = memUrgent = true;
        }
        const int32_t party = P()[P_PERS_HOLIDAYS] > 0.5f ? partyOn(day, localHour(now)) : -1;
        if (party >= 0 && mem.partyFor != party) {  // a holiday: a little party the first time it sees you that day
            mem.partyFor = party;
            celebrate = true;
            memDirty = memUrgent = true;
        }
        const uint32_t bit = 1u << localHour(now);
        if (!(mem.todayHours & bit)) {
            mem.todayHours |= bit;
            memDirty = true;
        }
    }

    // Someone's around: a touch, the button, being picked up, talking to it. Returns how long they
    // were gone (by the wall clock if it knows it); 3 minutes or more and it greets them.
    float seen() {
        const double now = memNow();
        float away = t - seenT;
        if (now > 0.0 && mem.lastSeen > 0.0 && memSynced) away = (float)std::max(0.0, now - mem.lastSeen);
        seenT = t;
        goneAt = -1.0;
        if (now > 0.0) mem.lastSeen = now;
        stir(now);
        waiting = 0;
        if (t - seenFullT > 10.f || away > 10.f) {
            seenFullT = t;
            if (now > 0.0) markSeen(now);
            memDirty = true;
        }
        if (away >= 180.f) {
            greetAway = std::max(greetAway, away);
            greetUntil = t + 15.f;
        }
        return away;
    }

    // How it greets you depends on how long you were gone: a glance (under an hour), a happy wiggle,
    // a big sparkly reunion (20 h or more), or shy at first after a week. Still sulking, it gives you
    // the cold shoulder. A trusting, sociable pet makes more of it. Thresholds are right below.
    void greet(float away) {
        const float tr = trust(), warm = 0.5f * tr + 0.5f * mem.temper.sociable;
        const float hour = 3600.f, day = 86400.f;
        if (grudgeW <= 0.35f) sound(SND_HELLO, 0.15f, away >= 7.f * day ? 0.55f : away >= hour ? 1.f : 0.75f);  // hi-ya! (shy: softly)
        if (grudgeW > 0.35f) {
            playSequence(kGreetSulk, SEQ_N(kGreetSulk));
        } else if (away >= 7.f * day) {
            playSequence(kGreetShy, SEQ_N(kGreetShy));
            nudge(0.15f, 0.15f, 0.3f);
        } else if (away >= 20.f * hour && tr > 0.22f) {
            playSequence(kGreetReunion, SEQ_N(kGreetReunion));
            nudge(0.25f, 0.25f, 0.3f);
        } else if (away >= hour && warm > 0.3f) {
            playSequence(kGreetWiggle, SEQ_N(kGreetWiggle));
            nudge(0.15f, 0.12f, 0.3f);
        } else {
            playSequence(kGreetGlance, SEQ_N(kGreetGlance));
            nudge(0.08f, 0.06f, 0.3f);
        }
        seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
        seqMirrors = true;
    }

    // Once the clock is known after starting up: catch up on the time it was switched off (grudges
    // fade, days tick over) and greet you if it's been a while.
    void memSync() {
        if (memSynced || !hasTime()) return;
        memSynced = true;
        const double now = memNow();
        if (mem.born <= 0.0) mem.born = now;  // its first boot, or the clock wasn't known back then
        if (mem.savedAt > 0.0 && now > mem.savedAt) mem.grudge = std::max(0.f, mem.grudge - (float)(now - mem.savedAt));
        dayTick(now);
        if (memLoaded && mem.lastSeen > 0.0 && now - mem.lastSeen >= 180.0) {  // someone switched it on, so someone's here
            greetAway = (float)(now - mem.lastSeen);
            greetUntil = t + 15.f;
        }
        mem.lastSeen = now;
        stir(now);  // being switched on is a sign of you too
        markSeen(now);
        seenT = seenFullT = t;
        memDirty = true;
    }

    // How long since someone was around: by the wall clock when it's known (so time the host spent
    // asleep, or a test's time shift, counts), otherwise by its own clock.
    float awayNow() const {
        const double now = memNow();
        return (memSynced && now > 0.0 && mem.lastSeen > 0.0) ? (float)std::max(0.0, now - mem.lastSeen) : t - seenT;
    }

    // Every frame: grudges fade, the sulk/wait/mope weights ease toward where they should be, and once
    // a minute it checks its routine. Greetings and celebrations wait here for a free moment.
    void memStep(float dt, bool attending) {
        memSync();
        const double now0 = memNow();
        const float wallDt = (now0 > 0.0 && memLastNow > 0.0) ? (float)clampf((float)(now0 - memLastNow), 0.f, 1e7f) : dt;
        memLastNow = now0;
        if (wallDt > 30.f && now0 > 0.0) dayTick(now0);  // the clock jumped (the host slept, or a test skipped time)
        if (mem.grudge > 0.f) mem.grudge = std::max(0.f, mem.grudge - wallDt);  // grudges fade by the wall clock, not by frames
        if (mem.grudge <= 0.f) mem.grudgeHurt = 0.f;
        const float gw = smooth01(0.f, 30.f, mem.grudge) * (0.55f + 0.45f * mem.grudgeHurt);  // fades out over its last 30 s
        grudgeW += (gw - grudgeW) * (1.f - std::exp(-dt / 1.5f));
        if (!asleep) memSavedAsleep = false;

        if (t - memMinuteT >= 60.f) {  // once a minute
            memMinuteT = t;
            const double now = memNow();
            if (now > 0.0) dayTick(now);
            // Morning: once it's learnt when you get up (three nights), it wakes to meet you with a
            // stretch and a yawn, from 12 min before to 90 min after. That's the only time it wakes by
            // itself; otherwise only something real wakes it.
            if (now > 0.0 && asleep && mem.nights >= 3 && P()[P_PERS_BODYCLOCK] > 0.5f && localDay(now) != wokeForYouDay) {
                const float d = wrapMin(todMin(now) - mem.wakeMin);
                if (d > -12.f && d < 90.f && awayNow() > 1800.f) {
                    wokeForYouDay = localDay(now);
                    wake("your morning (it knows when you get up)");  // the usual sleepy wake-up
                }
            }
            // a minute of good company with nothing scary: it grows a little braver and fonder
            if (awayNow() < 60.f && t - lastScareT > 120.f && !asleep) {
                bond(TR_CONFIDENCE, 0.004f);
                bond(TR_TRUST, 0.002f);
            }
            // Its routine: around the hour you're usually there, after 10 min without you it watches
            // the door (waiting 1). If the hour passes and you never came, it mopes (waiting 2).
            waiting = 0;
            if (now > 0.0 && awayNow() > 600.f) {
                const int h = localHour(now), prev = (h + 23) % 24;
                const bool here = (mem.todayHours >> h) & 1u, before = (mem.todayHours >> prev) & 1u;
                if (usualHour(h) && !here) waiting = 1;
                else if (usualHour(prev) && !usualHour(h) && !before && !here) waiting = 2;
                // asleep, it doesn't wake up to wait for you: only your mornings wake it, above
            }
        }
        waitW += ((waiting == 1 && !asleep ? 1.f : 0.f) - waitW) * (1.f - std::exp(-dt / 2.f));
        mopeyW += ((waiting == 2 && !asleep ? 1.f : 0.f) - mopeyW) * (1.f - std::exp(-dt / 4.f));
        if (waitW > 0.5f && t >= nextDoor && autoMode && !seq && !attending && !sn.down && temp < 0 && peek == PEEK_NONE) {
            nextDoor = t + rng.range(10.f, 22.f);  // a look toward "the door": always the same side for a given pet
            glanceSteps = 0;
            glance = {(mem.seed & 1u ? 1.f : -1.f) * rng.range(0.65f, 0.85f), rng.range(-0.05f, 0.12f)};
            glanceUntil = t + rng.range(1.2f, 2.f);
        }
        // a trusting pet gives you slow blinks while you're there (more often the more it trusts you)
        if (attending && autoMode && !seq && !asleep && temp < 0 && mood == PET_EXPR_NEUTRAL && peek == PEEK_NONE &&
            t >= nextFond) {
            nextFond = t + rng.range(25.f, 55.f) / std::max(0.2f, trust());
            if (trust() > 0.6f && rng.f01() < trust()) playBit(kBitSlowBlinkIdx, false);
        }
        // a greeting or a celebration, once there's a free moment for it
        const bool free = !asleep && autoMode && peek == PEEK_NONE && !ringing && t >= battUntil &&
                          (seq == nullptr || (bit >= 0 && bitAuto)) && dizzy < 0.05f;
        if (greetAway > 0.f) {
            if (t > greetUntil) {
                greetAway = -1.f;
            } else if (free) {
                if (seq) endSeq();
                greet(greetAway);
                greetAway = -1.f;
            }
        } else if (celebrate && free) {
            if (seq) endSeq();
            celebrate = false;
            playSequence(kCelebrate, SEQ_N(kCelebrate));
            seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
            seqMirrors = true;
            nudge(0.2f, 0.2f, 0.2f);
        }
    }

    // Should the host write the memory to flash now? Soon after something important (2 s), otherwise
    // at most every 5 minutes, and once on falling asleep. Flash wears, so don't make these shorter.
    int memShouldSave() const {
        if (!memDirty) return 0;
        if (memUrgent && t - memSavedT > 2.f) return 1;
        if (t - memSavedT > 300.f) return 1;
        return asleep && !memSavedAsleep ? 1 : 0;
    }

    // ----------------------------------------------------------- clock + timer
    // A peek turns the eyes into a picture for a few seconds: the time, the timer, or the speaker
    // icon for mute. clockStep runs the morph each way, the digit rolls, and the countdown/alarm.
    void setPeekDigits(int kind) {
        int a = -1, b = -1, c = 0, d = 0;
        if (kind == PEEK_CLOCK) {
            if (!hasTime()) {  // it doesn't know the time: show -- -- (digit 10 is a dash)
                a = b = c = d = 10;
            } else {
                const long long loc = (long long)std::floor(nowUnix()) + (long long)tzMin * 60;
                const int sec = (int)(((loc % 86400) + 86400) % 86400);
                int hh = sec / 3600;
                const int mm = (sec / 60) % 60;
                if (P()[P_CLOCK_24H] < 0.5f) {
                    hh %= 12;
                    if (hh == 0) hh = 12;
                }
                a = hh >= 10 || P()[P_CLOCK_24H] >= 0.5f ? hh / 10 : -1;
                b = hh % 10;
                c = mm / 10;
                d = mm % 10;
            }
        } else if (kind == PEEK_DIAL) {  // what's being wound: a time of day, or a length (m:00, or h:mm)
            const int v = dialShown;
            if (dialKind == DK_ALARM) {
                int hh = v / 60;
                const int mm = v % 60;
                if (P()[P_CLOCK_24H] < 0.5f) {
                    hh %= 12;
                    if (hh == 0) hh = 12;
                }
                a = hh >= 10 || P()[P_CLOCK_24H] >= 0.5f ? hh / 10 : -1;
                b = hh % 10, c = mm / 10, d = mm % 10;
            } else if (v < 60) {
                a = v >= 10 ? v / 10 : -1;
                b = v % 10, c = 0, d = 0;
            } else {
                const int hh = v / 60, mm = v % 60;
                a = hh >= 10 ? (hh / 10) % 10 : -1;
                b = hh % 10, c = mm / 10, d = mm % 10;
            }
        } else if (kind == PEEK_ALARM || (kind == PEEK_REMIND && remindAbs)) {  // the time it's set for
            const double at = kind == PEEK_ALARM ? alarmShowAt : remindUnix;
            if (at <= 0.0) {
                a = b = c = d = 10;
            } else {
                const long long loc = (long long)std::floor(at + 0.5) + (long long)tzMin * 60;
                const int sec = (int)(((loc % 86400) + 86400) % 86400);
                int hh = sec / 3600;
                const int mm = (sec / 60) % 60;
                if (P()[P_CLOCK_24H] < 0.5f) {
                    hh %= 12;
                    if (hh == 0) hh = 12;
                }
                a = hh >= 10 || P()[P_CLOCK_24H] >= 0.5f ? hh / 10 : -1;
                b = hh % 10;
                c = mm / 10;
                d = mm % 10;
            }
        } else if (kind == PEEK_REMIND) {  // how long till it: minutes : seconds, or hours : minutes
            const int left = std::max(0, (int)std::ceil(remindUnix > 0.0 && hasTime() ? remindUnix - nowUnix() : 0.0));
            int major = left / 60, minor = left % 60;
            if (major >= 60) {
                minor = major % 60;
                major /= 60;
            }
            a = major >= 10 ? (major / 10) % 10 : -1;
            b = major % 10;
            c = minor / 10;
            d = minor % 10;
        } else if (kind == PEEK_STOPWATCH) {  // minutes : seconds, then hours : minutes
            const int up = std::max(0, (int)std::floor(swElapsed()));
            int major = up / 60, minor = up % 60;
            if (major >= 60) {
                minor = major % 60;
                major /= 60;
            }
            a = major >= 10 ? (major / 10) % 10 : -1;
            b = major % 10;
            c = minor / 10;
            d = minor % 10;
        } else {
            const int left = std::max(0, (int)std::ceil(timerOn ? timerLeft() : timerSetFor));
            int major = left / 60, minor = left % 60;  // minutes : seconds,
            if (major >= 60) {                         // or hours : minutes for an hour or more
                minor = major % 60;
                major /= 60;
            }
            a = major >= 10 ? (major / 10) % 10 : -1;
            b = major % 10;
            c = minor / 10;
            d = minor % 10;
        }
        const int v[4] = {a, b, c, d};
        for (int i = 0; i < 4; i++) peekDigits[i] = v[i];
    }

    void startPeek(int kind, float seconds) {  // show `kind` for `seconds` (the morph in and out comes on top)
        if (asleep) return;
        const bool fresh = peek == PEEK_NONE || peek != kind;
        if (kind != PEEK_STOPWATCH) swUi = false;  // (something else to show: the stopwatch goes)
        peek = kind;
        picture = kind;
        peekStart = t;
        peekEnd = t + seconds;
        peekSide = rng.f01() < 0.5f ? -1.f : 1.f;
        setPeekDigits(kind);
        if (fresh && clockMorph < 0.05f) snapDigits();  // starting fresh: no roll. Already showing, new digits roll in
        putBatteryAway();  // the battery display makes way
        sound(SND_CLICK);
        buzz(0.25f, 0.02f);
    }

    // Where the middle of the lit strokes is (in digit heights), so the time can be centred: a "1"
    // or a blank leading digit would otherwise leave it sitting off to one side.
    float digitsCentre() const {
        float x0 = 1e9f, x1 = -1e9f;
        for (int i = 0; i < 4; i++) {
            const int d = peekDigits[i];
            if (d < 0) continue;
            float g0, g1;
            glyphSpan(d, g0, g1);
            x0 = std::min(x0, digitSlotX(i) + g0);
            x1 = std::max(x1, digitSlotX(i) + g1);
        }
        return x1 > x0 ? 0.5f * (x0 + x1) : 0.f;
    }

    void snapDigits() {
        for (int i = 0; i < 4; i++) {
            digitsShown[i] = peekDigits[i];
            rollK[i] = 1.f;
        }
        clockOffX.reset(-digitsCentre());
    }

    // Muted or unmuted (triple-press BOOT, or "be quiet"): if `show`, its eyes become a little
    // speaker with a cross, or with sound waves rippling out (and a boop).
    void setMuted(bool m, bool show) {
        if (silent) {  // no speaker: stays muted, and the triple press and "be quiet" do nothing
            muted = true;
            mutedA.store(true, std::memory_order_relaxed);
            return;
        }
        muted = m;
        mutedA.store(m, std::memory_order_relaxed);
        if (!show) return;
        buzz(0.5f, 0.04f);
        if (!m) buzz(0.35f, 0.03f, 0.16f);
        startPeek(m ? PEEK_MUTE : PEEK_UNMUTE, 1.8f);
    }

    void startTimer(float seconds, int kind = TK_PLAIN, bool show = true) {
        if (ringing) stopRing();
        timerKind = kind;
        if (kind == TK_PLAIN) focusReady = false, focusRounds = 0;  // (a plain timer ends a run of focus sessions)
        timerOn = true;
        ringing = false;
        timerSetFor = std::max(seconds, 1.f);
        timerEndT = t + timerSetFor;
        timerEndUnix = hasTime() ? nowUnix() + timerSetFor : 0.0;
        lastCountdown = -1;
        nextWatch = t + rng.range(40.f, 80.f);
        if (asleep || !show) return;
        bounce.v -= 0.9f;  // a nod: got it
        head[1].v -= 2.5f;
        sound(SND_SET);
        buzz(0.4f, 0.03f);
        startPeek(PEEK_TIMER, 2.2f);
    }

    void stopTimer() {
        if (ringing) {  // stopped while ringing: phew
            ringing = false;
            if (seq == kAlarm) endSeq();
            wantBlink = true;
            nudge(0.03f, 0.f, 0.f);
        }
        timerOn = false;
        timerEndUnix = 0.0;
        timerKind = TK_PLAIN;
        focusReady = false;
        if (peek == PEEK_TIMER) peekEnd = std::min(peekEnd, t + 0.2f);
    }

    void startRinging(int kind = RING_TIMER) {
        customTrigger(dp::TRIG_ALARM, kind, false);
        ringing = true;
        ringKind = kind;
        if (kind == RING_TIMER) {
            timerOn = false;
            timerEndUnix = 0.0;
        }
        ringStart = t;
        nextChime = t;
        if (asleep) {  // it wakes for it, eyes flying open
            wakeWhy = kind == RING_ALARM ? "the alarm clock" : kind == RING_NUDGE ? "a reminder" : "its timer";
            asleep = false;
            lastActivity = t;
            endSeq();
        }
        temp = -1;
        peek = PEEK_NONE;
        swUi = false;
    }

    // ---- the alarms list ("my alarms"): a few times, each with a switch (on / off) and a loop (every day) beside
    // it, and a + for a new one. Tap a time to wind it, a switch or loop to flip it, swipe a row away to delete it
    bool alarmMenu = false, dialFromMenu = false;
    int editAlarm = -1;                       // (the dial is changing this one; -1 a new one)
    double menuTouched = 0.0, menuDownT = 0.0;
    float menuRowY[kAlarms] = {}, menuOnK[kAlarms] = {}, menuDayK[kAlarms] = {}, menuPlusY = 0.f;
    int menuPress = -1, menuDel = -1;         // the row under the finger; the one going (swiped away)
    int menuSwRow = -1;                       // (the one that's been swiped: sliding, or springing back)
    bool menuSwipe = false, menuPast = false;
    float menuDx = 0.f, menuDxV = 0.f;        // (the swiped row's slide, face units, and its speed)
    float menuRowV[kAlarms] = {}, menuPlusV = 0.f;  // (rows gliding to their places: a little springy)
    float menuCrossK = 0.f;                   // the cross behind a swiped row: 1 = far enough to go (bright)
    Spring menuPop;                           // (its pop as it gets there)
    V2 menuDown;
    int menuItems() const { return nAlarms + (nAlarms < kAlarms ? 1 : 0); }
    float menuPitch() const { return menuItems() >= 5 ? 0.29f : 0.33f; }
    float menuTargetY(int i) const { return (0.5f * (float)(menuItems() - 1) - (float)i) * menuPitch(); }
    void openAlarmMenu() {
        if (asleep) return;
        closeStopwatch();
        if (dialOn) dialOn = false, dialFromMenu = false;
        if (!alarmMenu || peek != PEEK_ALARMS) {  // (fresh: everything where it goes)
            for (int i = 0; i < nAlarms; i++) {
                menuRowY[i] = menuTargetY(i);
                menuOnK[i] = alarms[i].on ? 1.f : 0.f;
                menuDayK[i] = alarms[i].daily ? 1.f : 0.f;
            }
            menuPlusY = menuTargetY(nAlarms);
            menuDx = menuDxV = 0.f;
            for (int i = 0; i < kAlarms; i++) menuRowV[i] = 0.f;
            menuPlusV = menuCrossK = 0.f;
            menuPop.reset(0.f);
            menuDel = menuPress = menuSwRow = -1;
        }
        alarmMenu = true;
        menuTouched = t;
        if (peek != PEEK_ALARMS) startPeek(PEEK_ALARMS, 1e6f);
    }
    void closeAlarmMenu() {
        if (!alarmMenu) return;
        alarmMenu = false;
        if (peek == PEEK_ALARMS) peekEnd = std::min(peekEnd, t);
    }
    int menuHit(V2 q) const {  // (which row a point is on: an alarm, nAlarms the +, -1 none)
        const float h = 0.5f * menuPitch();
        for (int i = 0; i < nAlarms; i++)
            if (std::fabs(q.y - menuRowY[i]) < h && std::fabs(q.x) < 0.7f) return i;
        if (nAlarms < kAlarms && std::fabs(q.y - menuPlusY) < h && std::fabs(q.x) < 0.25f) return nAlarms;
        return -1;
    }
    void menuTouch() {
        if (menuDel >= 0) return;  // (one's going)
        const V2 q = sn.pos;
        if (sn.down && !sn.wasDown) {
            menuDown = q;
            menuDownT = t;
            menuPress = menuHit(q);
            menuSwipe = menuPast = false;
            menuTouched = t;
            seen();
            if (menuPress >= 0) buzz(0.2f, 0.01f);
        } else if (sn.down) {
            const V2 dv = q - menuDown;
            if (!menuSwipe && menuPress >= 0 && menuPress < nAlarms && std::fabs(dv.x) > 0.06f && std::fabs(dv.x) > 1.5f * std::fabs(dv.y)) {
                menuSwipe = true;
                if (menuSwRow != menuPress) menuDx = menuDxV = 0.f;
                menuSwRow = menuPress;
            }
            if (menuSwipe) {  // (left it follows you; right, it hardly gives)
                menuDx = dv.x < 0.f ? dv.x : 0.06f * std::tanh(dv.x / 0.06f);
                menuDxV = 0.f;
                const bool past = menuDx < -0.32f;
                if (past != menuPast) {  // (far enough to go: a click, and the cross pops; back again: a softer one)
                    buzz(past ? 0.6f : 0.25f, 0.02f);
                    if (past) menuPop.v += 9.f;
                }
                menuPast = past;
            }
            menuTouched = t;
        } else if (sn.wasDown) {
            const int i = menuPress;
            menuPress = -1;
            if (menuSwipe) {
                menuSwipe = false;
                if (menuDx < -0.32f) {  // away it goes
                    menuDel = i;
                    menuDxV = -2.f;
                    buzz(0.5f, 0.03f);
                    buzz(0.35f, 0.02f, 0.12f);
                    sound(SND_TICK);
                } else if (menuDx < -0.05f) {
                    buzz(0.15f, 0.01f);  // (not far enough: back it comes)
                }
                return;
            }
            if (i < 0 || len(q - menuDown) > 0.07f || t - menuDownT > 0.5) return;
            if (i == nAlarms) {  // + : a new one
                editAlarm = -1;
                dialFromMenu = true;
                alarmMenu = false;
                openDial(DK_ALARM, false);
                dialFromMenu = true;
            } else if (menuDown.x > 0.27f) {  // its switch
                setAlarmOn(i, !alarms[i].on);
                buzz(alarms[i].on ? 0.55f : 0.35f, 0.025f);
                sound(SND_TICK);
            } else if (menuDown.x < -0.42f) {  // its loop: every day, or just the once
                alarms[i].daily = !alarms[i].daily;
                buzz(0.45f, 0.02f);
                sound(SND_TICK);
            } else {  // its time: wind it
                editAlarm = i;
                alarmMenu = false;
                openDial(DK_ALARM, alarms[i].daily);
                dialFromMenu = true;
            }
        }
    }
    void menuStep(float dt) {
        if (alarmMenu && peek != PEEK_ALARMS) alarmMenu = false;  // (something else came up)
        if (!alarmMenu) return;
        peekEnd = t + 1e6;
        if (!sn.down && t - menuTouched > 30.0) {  // (nobody's there: put away)
            closeAlarmMenu();
            return;
        }
        const float kk = 1.f - std::exp(-dt / 0.06f);
        // (a spring, a touch under damped: it settles with the slightest overshoot)
        auto spring = [&](float& y, float& v, float to, float k, float c) {
            for (int sub = 0; sub < 2; sub++) {
                const float h = 0.5f * dt;
                v += (k * (to - y) - c * v) * h;
                y += v * h;
            }
            if (std::fabs(to - y) < 1e-4f && std::fabs(v) < 1e-3f) y = to, v = 0.f;
        };
        for (int i = 0; i < nAlarms; i++) {
            spring(menuRowY[i], menuRowV[i], menuTargetY(i), 260.f, 22.f);
            menuOnK[i] += ((alarms[i].on ? 1.f : 0.f) - menuOnK[i]) * kk;
            menuDayK[i] += ((alarms[i].daily ? 1.f : 0.f) - menuDayK[i]) * kk;
        }
        spring(menuPlusY, menuPlusV, menuTargetY(nAlarms), 260.f, 22.f);
        const bool far = menuDel >= 0 || (menuSwipe && menuDx < -0.32f);
        menuCrossK += ((far ? 1.f : 0.f) - menuCrossK) * (1.f - std::exp(-dt / 0.05f));
        menuPop.step(dt, 0.f, 5.f, 0.35f);
        if (menuDel >= 0) {  // flung away (faster and faster), then gone: the rest close up
            menuDxV -= 14.f * dt;
            menuDx += menuDxV * dt;
            if (menuDx < -1.7f) {
                deleteAlarm(menuDel);
                menuDel = menuSwRow = -1;
                menuDx = menuDxV = menuCrossK = 0.f;
            }
        } else if (!menuSwipe) {
            spring(menuDx, menuDxV, 0.f, 320.f, 20.f);  // (not far enough: back it comes, with a little bounce)
            if (menuDx == 0.f) menuSwRow = -1;
        }
    }

    // ---- the dial: "set a timer" (or focus, the alarm, a reminder) with no time said. Its eyes show one and you
    // wind it round the edge like a clock's minute hand (a lap is an hour); the ring swells and reaches for your
    // finger as you do. A tap or BOOT: that's it. A shake: never mind
    enum { DK_TIMER, DK_FOCUS, DK_ALARM, DK_REMIND };
    bool dialOn = false, dialDaily = false;
    int dialKind = DK_TIMER, dialShown = 5;
    float dialVal = 5.f, dialLastAng = 0.f, dialMoved = 0.f;
    double dialDownT = 0.0, dialTouched = 0.0;
    V2 dialFinger{0.f, 1.f};
    float dialOpen = 0.f, dialReach = 0.f;  // (the ring: swollen, and reaching for the finger)
    float lastTimerMin = 5.f, lastRemindMin = 10.f;
    int lastAlarmMin = 420;
    void openDial(int kind, bool daily) {
        if (asleep) return;
        closeStopwatch();
        dialOn = true;
        dialKind = kind;
        dialDaily = daily;
        dialVal = kind == DK_TIMER ? lastTimerMin : kind == DK_FOCUS ? focusLen / 60.f : kind == DK_REMIND ? lastRemindMin
                  : (float)(editAlarm >= 0 && editAlarm < nAlarms ? alarms[editAlarm].min : lastAlarmMin);
        dialShown = (int)std::lround(dialVal);
        dialTouched = t;
        startPeek(PEEK_DIAL, 1e6f);
    }
    void closeDial() {
        if (!dialOn) return;
        dialOn = false;
        if (dialFromMenu) {  // (back to the list)
            dialFromMenu = false;
            editAlarm = -1;
            openAlarmMenu();
            return;
        }
        if (peek == PEEK_DIAL) peekEnd = std::min(peekEnd, t);
    }
    void dialConfirm() {
        const int v = dialShown, kind = dialKind;
        dialOn = false;
        switch (kind) {
            case DK_TIMER: lastTimerMin = (float)v, startTimer((float)v * 60.f); break;
            case DK_FOCUS: startFocus((float)v * 60.f); break;
            case DK_ALARM: lastAlarmMin = v, setAlarm((float)v + 1440.f + (dialDaily ? 2880.f : 0.f)); break;  // (or that one changed)
            default: lastRemindMin = (float)v, setReminder((float)v * 60.f, false); break;
        }
    }
    void dialTouch() {  // (the finger: winding, or a tap to say that's it)
        if (sn.down) {
            const float ang = std::atan2(sn.pos.x, sn.pos.y);  // (clockwise from the top)
            if (!sn.wasDown) {
                dialDownT = t;
                dialMoved = 0.f;
                seen();
                buzz(0.3f, 0.015f);  // (got it: a little tap under your finger)
            } else if (len(sn.pos) > 0.12f && len(dialFinger) > 0.12f) {  // (right by the middle, the angle jumps about)
                float d = ang - dialLastAng;
                if (d > kPi) d -= kTau;
                if (d < -kPi) d += kTau;
                dialMoved += std::fabs(d);
                dialVal += d / kTau * 60.f;
                if (dialKind == DK_ALARM) {
                    dialVal = std::fmod(dialVal, 1440.f);
                    if (dialVal < 0.f) dialVal += 1440.f;
                } else {
                    const float hi = dialKind == DK_FOCUS ? 240.f : dialKind == DK_TIMER ? 1439.f : 1440.f;
                    const bool atEnd = dialVal <= 1.f || dialVal >= hi;
                    dialVal = clampf(dialVal, 1.f, hi);
                    if ((dialVal <= 1.f || dialVal >= hi) && !atEnd) buzz(0.9f, 0.04f);  // (as far as it goes: a thud)
                }
            }
            dialLastAng = ang;
            dialFinger = sn.pos;
            dialTouched = t;
        } else if (sn.wasDown) {
            dialVal = (float)dialShown;  // (it settles on the minute)
            if (dialMoved < 0.15f && t - dialDownT < 0.35f) dialConfirm();  // a tap: that's it
        }
        int v = (int)std::lround(dialVal);
        if (dialKind == DK_ALARM) v = ((v % 1440) + 1440) % 1440;
        if (v != dialShown && dialOn) {  // a detent for each minute: firmer on the fives, a knock on the hour
            const bool hour = v % 60 == 0, five = v % 5 == 0;
            if (t - dialTickT > 0.03) {  // (spun fast: not a buzz every frame)
                dialTickT = t;
                buzz(hour ? 0.95f : five ? 0.55f : 0.28f, hour ? 0.03f : five ? 0.018f : 0.01f);
                sound(SND_TICK, 0.f, hour ? 1.f : five ? 0.7f : 0.4f);
            }
        }
        dialShown = v;
    }
    double dialTickT = 0.0;
    void dialStep(float dt) {
        if (dialOn && peek != PEEK_DIAL) dialOn = false;  // (something else came up)
        if (dialOn) {
            peekEnd = t + 1e6;
            if (!sn.down && t - dialTouched > 20.0) closeDial();  // (nobody's winding it: never mind)
        }
        const float to = dialOn ? 1.f : 0.f, reach = dialOn && sn.down ? 1.f : 0.f;
        dialOpen += (to - dialOpen) * (1.f - std::exp(-dt / 0.12f));
        dialReach += (reach - dialReach) * (1.f - std::exp(-dt / (reach > dialReach ? 0.08f : 0.2f)));
        if (std::fabs(dialOpen - to) < 0.002f) dialOpen = to;
        if (std::fabs(dialReach - reach) < 0.002f) dialReach = reach;
    }

    // ---- focus sessions: a stretch of quiet work (it keeps calm and quiet with you), then a break
    void startFocus(float secs) {
        if (secs > 0.f) focusLen = secs;
        focusReady = false;
        closeStopwatch();
        startTimer(focusLen, TK_FOCUS);
    }
    void startBreak(float secs, bool show) {
        const int rounds = focusRounds;
        // (a break to match the session: a fifth of it, 1 to 5 min; every 4th a longer one, three fifths, up to 15)
        const bool longOne = rounds > 0 && rounds % 4 == 0;
        const float fit = longOne ? clampf(0.6f * focusLen, 60.f, 900.f) : clampf(0.2f * focusLen, 60.f, 300.f);
        startTimer(secs > 0.f ? secs : std::round(fit / 60.f) * 60.f, TK_BREAK, show);
        focusRounds = rounds;
    }
    void focusDone() {  // done! a happy ding and a sparkle, and that's it (no break after: one session, as long as you set)
        timerOn = false;
        timerEndUnix = 0.0;
        timerKind = TK_PLAIN;
        focusReady = false;
        if (asleep) {
            wakeWhy = "the end of a focus session";
            asleep = false;
            lastActivity = t;
            endSeq();
        }
        sound(SND_DONE);
        buzz(0.5f, 0.04f);
        buzz(0.5f, 0.04f, 0.2f);
        if (seq) endSeq();
        setTemp(XP_DELIGHT, 1.6f);
        sparkleBurst(0.55f, 0.9f, 6, 0.07f);
        bounce.v += 0.8f;
        focusRounds = 0;
    }
    double breakShowAt = 0.0;
    float ringK = 0.f;                // (the ring's fade)
    RGB ringColNow{0.f, 0.f, 0.f};
    Box ringDirty;                    // what changed of it this frame
    // the ring: how much of the timer is left, and how it looks (worked out each frame; only redrawn as it moves)
    double ringLastT = 0.0;
    void buildRing(const Projector& pr) {
        const float dt = clampf((float)(t - ringLastT), 0.f, 0.1f);
        ringLastT = t;
        const bool want = (dialOn || (timerOn && !ringing && timerSetFor > 0.f)) && !pixelStyle() && !booting();
        ringK = want ? std::min(1.f, ringK + dt / 0.5f) : std::max(0.f, ringK - dt / 0.35f);
        const float* p = P();
        const RGB ecol = unpack(p[P_EYE_COLOR]), bg = unpack(p[P_BG_COLOR]);
        auto mixc = [](RGB a, RGB b, float m) { return RGB{lerpf(a.r, b.r, m), lerpf(a.g, b.g, m), lerpf(a.b, b.b, m)}; };
        if (want) ringColNow = timerKind == TK_BREAK ? mixc(ecol, bg, 0.45f) : ecol;  // (a break: softer)
        // (quiet: thin, close to the bezel, softer than the eyes)
        const float Rv = 0.5f * (float)std::min(W, H), w = std::max(2.5f, 0.018f * Rv);
        const float cx = 0.5f * (float)W, cy = 0.5f * (float)H, R = Rv - 0.5f * w - 0.02f * Rv;
        const V2 c0 = pr.turned(V2{cx, cy}), up = pr.turned(V2{cx, cy - 100.f}) - c0;
        const float ul = std::max(len(up), 1e-6f);
        const float a = smooth01(0.f, 1.f, ringK) * (asleep ? 0.5f : 1.f);
        float frac = ui.ringFrac;
        if (want && dialOn) {  // being wound: where the minute hand would be (a lap an hour)
            const float m = std::fmod(std::max(dialVal, 0.f), 60.f);
            frac = m < 1e-3f && dialVal >= 1.f && dialKind != DK_ALARM ? 1.f : m / 60.f;
        } else if (want) {
            frac = clampf(timerLeft() / std::max(timerSetFor, 1.f), 0.f, 1.f);
        }
        const V2 fp = pr.turned(V2{pr.cx + dialFinger.x * pr.scale, pr.cy - dialFinger.y * pr.scale}) - c0;
        const float fl = len(fp);
        const V2 fdir = fl > 1e-3f ? fp * (1.f / fl) : ui.ringF;
        const Box whole{(int)std::floor(c0.x - R - w) - 2, (int)std::floor(c0.y - R - w) - 2, (int)std::ceil(c0.x + R + w) + 3,
                        (int)std::ceil(c0.y + R + w) + 3};
        ringDirty = Box{};
        const bool was = ui.ring;
        const bool swollen = dialOpen > 0.f || dialReach > 0.f || ui.ringOpen > 0.f || ui.ringReach > 0.f;
        // (being wound it only needs redrawing when it swells, reaches, or the finger moves round: left alone, it's still)
        const bool resized = dialOpen != ui.ringOpen || dialReach != ui.ringReach;
        const bool fingerMoved = (dialReach > 0.f || ui.ringReach > 0.f) &&
                                 (std::fabs(fdir.x - ui.ringF.x) > 1e-4f || std::fabs(fdir.y - ui.ringF.y) > 1e-4f);
        const bool looks = !was || a != ui.ringA || resized || ringColNow.r != ui.ringCol.r || ringColNow.g != ui.ringCol.g ||
                           ringColNow.b != ui.ringCol.b || R != ui.ringR || std::fabs(c0.x - ui.ringCx) > 0.01f ||
                           std::fabs(c0.y - ui.ringCy) > 0.01f || std::fabs(up.x / ul - ui.ringS.x) > 1e-4f;
        ui.ring = a > 0.003f;
        if (!ui.ring) {
            if (was) ringDirty = whole;  // (gone: where it was)
            ui.ringA = 0.f;
            ui.ringOpen = ui.ringReach = 0.f;
            return;
        }
        const float moved = std::fabs(frac - ui.ringFrac) * kTau * R;  // (how far its tip went, pixels)
        if (looks || (moved > w && !swollen) || std::fabs(frac - ui.ringFrac) > 0.5f) {  // it came, faded, changed colour, or jumped: all of it
            ringDirty = whole;
        } else if (swollen) {  // being wound: only the stretch that changed, and the bulge where the finger was and is
            const float hb = 0.5f * w, op = std::max(dialOpen, ui.ringOpen), re = std::max(dialReach, ui.ringReach);
            const float hwMax = hb * (1.f + 1.3f * op + 3.f * re), rOut = R + hb + 2.f, rIn = R + hb - 2.f * hwMax - re * 2.4f * w - 2.f;
            const V2 S = ui.ringS, c = V2{ui.ringCx, ui.ringCy};
            auto arcBox = [&](float a0, float a1) {  // the band between two phases (radians from the top, clockwise)
                if (a1 < a0) std::swap(a0, a1);
                float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
                const int n = std::max(2, (int)std::ceil((a1 - a0) / 0.15f) + 1);
                for (int i = 0; i < n; i++) {
                    const float ph = a0 + (a1 - a0) * (float)i / (float)(n - 1), sn = std::sin(ph), cs = std::cos(ph);
                    const V2 E{S.x * cs - S.y * sn, S.x * sn + S.y * cs};
                    for (const float r : {rIn, rOut}) {
                        const V2 q = c + E * r;
                        x0 = std::min(x0, q.x), y0 = std::min(y0, q.y), x1 = std::max(x1, q.x), y1 = std::max(y1, q.y);
                    }
                }
                return Box{(int)std::floor(x0) - 2, (int)std::floor(y0) - 2, (int)std::ceil(x1) + 3, (int)std::ceil(y1) + 3};
            };
            auto fingerPh = [&](V2 f) { return std::atan2(S.x * f.y - S.y * f.x, dot(S, f)); };
            const float bulge = 1.05f, cap = (hwMax + 3.f) / std::max(R, 1.f);  // (past ~60 degrees the bulge is nothing)
            Box d{};
            if (fingerMoved) {
                const float p0 = fingerPh(ui.ringF), p1 = fingerPh(fdir);
                d = unite(arcBox(p0 - bulge, p0 + bulge), arcBox(p1 - bulge, p1 + bulge));
            }
            if (frac != ui.ringFrac) d = unite(d, arcBox(ui.ringFrac * kTau - cap, frac * kTau + cap));
            ringDirty = d;
        } else if (moved >= 0.35f && !swollen) {  // it shrank a little: just round its tip, where it was and where it is
            auto tip = [&](float f) {
                const float ph = f * kTau, sn = std::sin(ph), cs = std::cos(ph);
                const V2 S = ui.ringS, E{S.x * cs - S.y * sn, S.x * sn + S.y * cs};
                const V2 q = V2{ui.ringCx, ui.ringCy} + E * R;
                const float e = 0.5f * w + 2.f;
                return Box{(int)std::floor(q.x - e), (int)std::floor(q.y - e), (int)std::ceil(q.x + e) + 1, (int)std::ceil(q.y + e) + 1};
            };
            ringDirty = unite(tip(ui.ringFrac), tip(frac));
        } else {
            frac = ui.ringFrac;  // (not far enough to show: it stays as drawn)
        }
        ui.ringCx = c0.x, ui.ringCy = c0.y, ui.ringR = R, ui.ringW = w, ui.ringA = a, ui.ringCol = ringColNow;
        ui.ringS = up * (1.f / ul);
        ui.ringFrac = frac;
        ui.ringOpen = dialOpen, ui.ringReach = dialReach, ui.ringF = fdir;
        ringDirty = intersect(ringDirty, Box{0, 0, W, H});
    }
    void breakDone() {  // the break's over: it perks up, ready when you are
        timerOn = false;
        timerEndUnix = 0.0;
        timerKind = TK_PLAIN;
        focusReady = true;
        focusReadyT = t;
        if (asleep) {
            wakeWhy = "the end of a break";
            asleep = false;
            lastActivity = t;
            endSeq();
        }
        sound(SND_BOOP);
        sound(SND_SET, 0.3f);
        buzz(0.45f, 0.03f);
        buzz(0.45f, 0.03f, 0.15f);
        if (!seq) {
            playSequence(kGreetWiggle, SEQ_N(kGreetWiggle));
            seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
            seqMirrors = true;
        }
    }

    // ---- the alarm clock and reminders (by the wall clock)
    double localMidnightBefore(double now) const {  // (UTC seconds of local midnight, today)
        const double loc = now + tzMin * 60.0;
        return std::floor(loc / 86400.0) * 86400.0 - tzMin * 60.0;
    }
    // when a time of day (minutes past midnight) next comes round; not sure of am / pm: whichever half comes next
    double nextAt(int mins, bool fixed) const {
        const double now = nowUnix(), day = localMidnightBefore(now);
        double best = 0.0;
        for (int k = 0; k < (fixed ? 1 : 2); k++) {
            const int m = fixed ? mins : (mins % 720) + 720 * k;
            double at = day + m * 60.0;
            while (at <= now + 1.0) at += 86400.0;
            if (best <= 0.0 || at < best) best = at;
        }
        return best;
    }
    void sortAlarms() {  // (earliest in the day first)
        for (int i = 1; i < nAlarms; i++)
            for (int j = i; j > 0 && alarms[j].min < alarms[j - 1].min; j--) std::swap(alarms[j], alarms[j - 1]);
    }
    // a new alarm (or the one being changed from the list); the same time again just turns that one on
    void setAlarm(float arg) {
        const bool fromMenu = dialFromMenu;
        const int edit = editAlarm;
        dialFromMenu = false;
        editAlarm = -1;
        if (!hasTime()) {  // it doesn't know the time
            playSequence(kNope, SEQ_N(kNope));
            return;
        }
        const double at = nextAt(PET_CLOCK_ARG_MIN(arg), PET_CLOCK_ARG_FIXED(arg));
        const int mins = (int)std::lround(std::fmod(at - localMidnightBefore(at), 86400.0) / 60.0) % 1440;
        int slot = -1;
        for (int i = 0; i < nAlarms; i++)
            if (alarms[i].min == mins && i != edit) slot = i;
        if (slot >= 0 && edit >= 0 && edit < nAlarms) {  // (changed to one that's there already: the two become one)
            for (int i = edit; i < nAlarms - 1; i++) alarms[i] = alarms[i + 1];
            nAlarms--;
            if (slot > edit) slot--;
        } else if (slot < 0 && edit >= 0 && edit < nAlarms) {
            slot = edit;
        }
        if (slot < 0 && nAlarms < kAlarms) slot = nAlarms++;
        for (int i = 0; slot < 0 && i < nAlarms; i++)  // full: the first one that's off makes way
            if (!alarms[i].on) slot = i;
        if (slot < 0) {
            playSequence(kNope, SEQ_N(kNope));
            if (fromMenu) openAlarmMenu();
            return;
        }
        AlarmSlot& a = alarms[slot];
        const bool keepDaily = slot == edit && a.daily;
        a.min = mins;
        a.daily = PET_CLOCK_ARG_DAILY(arg) || keepDaily;
        a.on = true;
        a.at = at;
        sortAlarms();
        snoozeUnix = 0.0;
        snoozes = 0;
        bounce.v -= 0.9f;  // a nod: got it
        head[1].v -= 2.5f;
        sound(SND_SET);
        buzz(0.4f, 0.03f);
        if (fromMenu) {
            openAlarmMenu();
        } else {
            alarmShowAt = at;
            startPeek(PEEK_ALARM, 2.6f);
        }
    }
    void setAlarmOn(int i, bool on) {
        if (i < 0 || i >= nAlarms) return;
        alarms[i].on = on;
        alarms[i].at = on && hasTime() ? nextAt(alarms[i].min, true) : 0.0;
    }
    void deleteAlarm(int i) {
        if (i < 0 || i >= nAlarms) return;
        for (int j = i; j < nAlarms - 1; j++) {
            alarms[j] = alarms[j + 1];
            menuRowY[j] = menuRowY[j + 1];
            menuRowV[j] = menuRowV[j + 1];
            menuOnK[j] = menuOnK[j + 1];
            menuDayK[j] = menuDayK[j + 1];
        }
        nAlarms--;
    }
    // "cancel the alarm": the one ringing; or the next one that's on (a one-off goes, an every-day one is off)
    void cancelAlarm() {
        if (ringing && ringKind == RING_ALARM) {
            stopRing();
            return;
        }
        int next = -1;
        for (int i = 0; i < nAlarms; i++)
            if (alarms[i].on && (next < 0 || alarms[i].at < alarms[next].at)) next = i;
        if (next < 0 && snoozeUnix <= 0.0) {
            playSequence(kNope, SEQ_N(kNope));
            return;
        }
        snoozeUnix = 0.0;
        if (next >= 0) {
            if (alarms[next].daily) setAlarmOn(next, false);
            else deleteAlarm(next);
        }
        buzz(0.3f, 0.02f);
        buzz(0.3f, 0.02f, 0.1f);
        nudge(-0.03f, 0.f, 0.f);
    }
    void snooze() {  // the alarm again in 9 minutes; it has a little doze itself
        if (!(ringing && ringKind == RING_ALARM)) {
            playSequence(kNope, SEQ_N(kNope));
            return;
        }
        ringing = false;
        if (seq == kAlarm) endSeq();
        snoozes++;
        snoozeUnix = hasTime() ? nowUnix() + 540.0 : 0.0;
        buzz(0.3f, 0.03f);
        setTemp(PET_EXPR_SLEEPY, 2.f);
    }
    void setReminder(float arg, bool abs) {
        if (!hasTime()) {
            playSequence(kNope, SEQ_N(kNope));
            return;
        }
        remindAbs = abs;
        remindUnix = abs ? nextAt(PET_CLOCK_ARG_MIN(arg), PET_CLOCK_ARG_FIXED(arg)) : nowUnix() + std::max(arg, 1.f);
        bounce.v -= 0.9f;
        head[1].v -= 2.5f;
        sound(SND_SET);
        buzz(0.4f, 0.03f);
        startPeek(PEEK_REMIND, 2.6f);
    }
    void cancelReminder() {
        if (ringing && ringKind == RING_NUDGE) {
            stopRing();
            return;
        }
        if (remindUnix <= 0.0) {
            playSequence(kNope, SEQ_N(kNope));
            return;
        }
        remindUnix = 0.0;
        buzz(0.3f, 0.02f);
        buzz(0.3f, 0.02f, 0.1f);
    }
    // stops whatever's ringing (the timer, the alarm clock, a reminder)
    void stopRing() {
        if (!ringing) return;
        if (ringKind == RING_TIMER) {
            stopTimer();
            return;
        }
        ringing = false;
        if (seq == kAlarm || seq == kGreetWiggle) endSeq();
        wantBlink = true;
        nudge(0.03f, 0.f, 0.f);
        if (ringKind == RING_ALARM) snoozeUnix = 0.0, snoozes = 0;
    }
    // (pet_alarms_restore: an every-day one that went by while it was off moves on; a one-off that was due in
    // the last 5 minutes still rings, one before that is off)
    void restoreAlarm(int min, bool daily, bool on, double at) {
        if (nAlarms >= kAlarms) return;
        AlarmSlot& a = alarms[nAlarms++];
        a.min = ((min % 1440) + 1440) % 1440;
        a.daily = daily;
        a.on = on;
        a.at = 0.0;
        if (!on) return;
        const double now = nowUnix();
        if (at > now - 300.0) a.at = at;
        else if (daily) a.at = nextAt(a.min, true);
        else a.on = false;
    }
    void alarmStep() {
        if (!hasTime()) return;
        const double now = nowUnix();
        bool alarmDue = false;
        for (int i = 0; i < nAlarms; i++) {
            AlarmSlot& a = alarms[i];
            if (!a.on || a.at <= 0.0 || now < a.at) continue;
            alarmDue = true;
            if (a.daily) a.at = nextAt(a.min, true);  // (tomorrow's)
            else a.on = false, a.at = 0.0;           // (a one-off: done, but it stays in the list)
        }
        const bool snoozeDue = snoozeUnix > 0.0 && now >= snoozeUnix;
        if (alarmDue || snoozeDue) {
            if (alarmDue) snoozes = 0;
            snoozeUnix = 0.0;
            // (one long gone, while it was off, is let go)
            if (!(ringing && ringKind == RING_TIMER)) {
                if (ringing) stopRing();
                startRinging(RING_ALARM);
            }
        }
        if (remindUnix > 0.0 && now >= remindUnix) {
            remindUnix = 0.0;
            if (!ringing) startRinging(RING_NUDGE);
        }
    }
    // the soonest it has to be up for anything (UTC seconds, 0 = nothing)
    double nextWake() const {
        double w = 0.0;
        auto take = [&](double v) {
            if (v > 0.0 && (w <= 0.0 || v < w)) w = v;
        };
        if (timerOn) take(timerEndUnix);
        take(nextAlarmAt());
        take(snoozeUnix);
        take(remindUnix);
        return w;
    }

    // ---- the maze: round, to fit his screen. A centre (the goal) and rings round it, cut into cells that
    // double outward (6, 12, 12, 24, 24) so they stay about square. A new one every time, carved depth first
    // (every cell joined, one way between any two: it can always be done); the start is the outer cell
    // farthest from the middle. Tilt him: the ball (his pupil's colour) rolls downhill and knocks on the walls.
    // Haptics: a knock as hard as it hits, a faint grain as it rolls, a soft click each ring nearer the middle,
    // and a rising triple when it drops in.
    static constexpr int kMzRings = 4;
    static constexpr float kMzR0 = 0.2f, kMzW = 0.16f, kMzBall = 0.043f, kMzWall = 0.024f;
    static constexpr int kMzN[kMzRings + 1] = {1, 6, 12, 12, 24};  // cells in each ring (0: the centre)
    static constexpr int kMzCells = 1 + 6 + 12 + 12 + 24;
    static constexpr int kMzMax = 24;
    bool mzIn[kMzRings + 1][kMzMax] = {}, mzCw[kMzRings + 1][kMzMax] = {};  // walls: inside a cell; on its clockwise side
    struct MzArc {
        float r, a0, a1;  // radians, a0 < a1
    };
    struct MzSeg {
        V2 a, b;
    };
    MzArc mzArc[64];
    MzSeg mzSeg[kMzRings * kMzMax];
    int nMzArc = 0, nMzSeg = 0, mzRingNow = 0;
    V2 mzBall, mzVel;
    double mzStart = -10.0, mzWonAt = -1.0, mzLastKnock = -10.0;
    float mzRoll = 0.f;
    V2 mzDrawnBall, mzPrevBall;  // (where the ball is drawn, and where it was before: with the maze up and still,
                                 // only round them is redrawn. Built more than once a frame, so kept till it moves)
    bool mzDrawnSteady = false;
    float mzF[3] = {0.f, 0.f, 1.f};  // what the accelerometer feels, barely smoothed: tilt, and jolts too
    bool mzOn = false;
    static float mzRin(int k) { return k == 0 ? 0.f : kMzR0 + (float)(k - 1) * kMzW; }
    static float mzAng(int k, float s) { return kTau * s / (float)kMzN[k]; }
    static V2 mzCellC(int k, int s) {
        if (k == 0) return {0.f, 0.f};
        const float r = mzRin(k) + 0.5f * kMzW, a = mzAng(k, (float)s + 0.5f);
        return {r * std::cos(a), r * std::sin(a)};
    }
    static int mzRingOf(V2 p) {
        const float r = len(p);
        return r < kMzR0 ? 0 : std::min(kMzRings, 1 + (int)((r - kMzR0) / kMzW));
    }
    void startMaze() {
        if (asleep) return;
        constexpr int kCells = kMzCells;
        int base[kMzRings + 1];
        for (int k = 0, b = 0; k <= kMzRings; k++) base[k] = b, b += kMzN[k];
        auto id = [&](int k, int s) { return base[k] + s; };
        auto ringOf = [&](int c) {
            int k = kMzRings;
            while (base[k] > c) k--;
            return k;
        };
        // a cell's neighbours, and the wall between: (kind 0, cell's own inner wall; 1, cell's cw wall)
        struct Nb {
            int cell, wk, wr, ws;
        };
        auto nbs = [&](int c, Nb* out) {
            const int k = ringOf(c), s = c - base[k];
            int n = 0;
            if (k == 0) {
                for (int q = 0; q < kMzN[1]; q++) out[n++] = {id(1, q), 0, 1, q};
                return n;
            }
            const int m = kMzN[k] / kMzN[k - 1];
            out[n++] = {k == 1 ? 0 : id(k - 1, s / m), 0, k, s};  // in
            out[n++] = {id(k, (s + 1) % kMzN[k]), 1, k, s};          // clockwise
            const int sl = (s + kMzN[k] - 1) % kMzN[k];
            out[n++] = {id(k, sl), 1, k, sl};                          // anticlockwise
            if (k < kMzRings) {
                const int m2 = kMzN[k + 1] / kMzN[k];
                for (int q = 0; q < m2; q++) out[n++] = {id(k + 1, s * m2 + q), 0, k + 1, s * m2 + q};  // out
            }
            return n;
        };
        for (int k = 0; k <= kMzRings; k++)
            for (int s2 = 0; s2 < kMzMax; s2++) mzIn[k][s2] = mzCw[k][s2] = true;
        bool seen[kCells] = {};
        int stack[kCells], n = 0;
        stack[n++] = 0;
        seen[0] = true;
        Nb nb[8];
        while (n > 0) {
            const int cur = stack[n - 1];
            const int nn = nbs(cur, nb);
            int opts[8], no = 0;
            for (int q = 0; q < nn; q++)
                if (!seen[nb[q].cell]) opts[no++] = q;
            if (!no) {
                n--;
                continue;
            }
            const Nb& w = nb[opts[rng.next() % (uint32_t)no]];
            (w.wk == 0 ? mzIn : mzCw)[w.wr][w.ws] = false;
            seen[w.cell] = true;
            stack[n++] = w.cell;
        }
        // the start: the outer cell the longest way from the middle
        int dist[kCells], q[kCells], qh = 0, qt = 0;
        for (int c = 0; c < kCells; c++) dist[c] = -1;
        dist[0] = 0;
        q[qt++] = 0;
        while (qh < qt) {
            const int cur = q[qh++];
            const int nn = nbs(cur, nb);
            for (int k = 0; k < nn; k++)
                if (!(nb[k].wk == 0 ? mzIn : mzCw)[nb[k].wr][nb[k].ws] && dist[nb[k].cell] < 0)
                    dist[nb[k].cell] = dist[cur] + 1, q[qt++] = nb[k].cell;
        }
        int start = base[kMzRings];
        for (int s2 = 0; s2 < kMzN[kMzRings]; s2++)
            if (dist[base[kMzRings] + s2] > dist[start]) start = base[kMzRings] + s2;
        mzBall = mzCellC(kMzRings, start - base[kMzRings]);
        mzVel = {0.f, 0.f};
        mzRingNow = kMzRings;
        for (int i = 0; i < 3; i++) mzF[i] = sn.acc[i];
        // the walls: each ring's inner circle in runs (and the rim, whole), then the spokes
        nMzArc = nMzSeg = 0;
        for (int k = 1; k <= kMzRings + 1; k++) {
            const int N = kMzN[std::min(k, kMzRings)];
            auto on = [&](int s2) { return k > kMzRings || mzIn[k][s2]; };
            int first = 0;  // (start the runs at a gap, so one doesn't wrap round)
            while (first < N && on(first)) first++;
            if (first == N) {
                mzArc[nMzArc++] = {mzRin(k), 0.f, kTau};
                continue;
            }
            int s2 = 0;
            while (s2 < N) {
                const int a = (first + s2) % N;
                if (!on(a)) {
                    s2++;
                    continue;
                }
                const int s0 = s2;
                while (s2 < N && on((first + s2) % N)) s2++;
                const float a0 = mzAng(k > kMzRings ? kMzRings : k, (float)(first + s0)), a1 = mzAng(k > kMzRings ? kMzRings : k, (float)(first + s2));
                if (nMzArc < 64) mzArc[nMzArc++] = {mzRin(k), a0, a1};
            }
        }
        for (int k = 1; k <= kMzRings; k++)
            for (int s2 = 0; s2 < kMzN[k]; s2++)
                if (mzCw[k][s2]) {
                    const float a = mzAng(k, (float)s2 + 1.f), r0 = mzRin(k), r1 = r0 + kMzW;
                    mzSeg[nMzSeg++] = {{r0 * std::cos(a), r0 * std::sin(a)}, {r1 * std::cos(a), r1 * std::sin(a)}};
                }
        mzOn = true;
        mzStart = t;
        mzWonAt = -1.0;
        startPeek(PEEK_MAZE, 1e6f);
        buzz(0.35f, 0.02f, 0.3f);
    }
    void mazeStep(float dt) {
        if (!mzOn) return;
        if (peek != PEEK_MAZE) {  // (put away: a tap, a shake)
            mzOn = false;
            return;
        }
        if (mzWonAt >= 0.0) {
            mzBall = mzBall * std::exp(-8.f * dt);  // (it settles in the middle)
            if (t - mzWonAt > 1.3) {
                mzOn = false;
                peekEnd = t;
                setTemp(PET_EXPR_JOY, 3.f);
                sparkleBurst(0.4f, 0.95f, 10, 0.1f, 0.35f);
            }
            return;
        }
        if (t - mzStart > 300.0) {  // (left alone)
            mzOn = false;
            peekEnd = t;
            return;
        }
        if (t - peekStart < 1.4) return;  // (it's still being drawn on)
        // A marble on a tray: what it feels across the screen is the accelerometer's reading, turned round
        // (tilt, and the tray being jolted). Rolling, it picks up 5/7 of that (the rest spins it up); rolling
        // friction (against how hard it's pressed down) stops it on the level; a whisper of air drag.
        // Gravity here is as if the maze were a toy about 13 cm across.
        constexpr float kG = 6.f;  // (face units / s^2 per g)
        const bool live = t - sn.motionAt < 1.0;
        const float kf = 1.f - std::exp(-dt / 0.03f);
        for (int i = 0; i < 3; i++) mzF[i] += ((live ? sn.acc[i] : (i == 2 ? 1.f : 0.f)) - mzF[i]) * kf;
        const V2 push = V2{-mzF[0], -mzF[1]} * (kG * 5.f / 7.f);
        const float press = std::fabs(mzF[2]) * kG, v0 = len(mzVel);
        mzVel = mzVel + push * dt;
        const float v1 = len(mzVel), rr = 0.035f * press * dt;  // (rolling friction)
        if (v1 > 1e-6f) mzVel = mzVel * (std::max(v1 - rr, 0.f) / v1);
        if (v0 < 0.02f && len(push) < 0.035f * press) mzVel = {0.f, 0.f};  // (at rest, and not steep enough to start)
        mzVel = mzVel * std::exp(-0.15f * dt);
        const float sp = len(mzVel);
        if (sp > 3.f) mzVel = mzVel * (3.f / sp);
        const int steps = std::min(14, 1 + (int)(len(mzVel) * dt / 0.006f));
        const float h = dt / (float)steps, reach = kMzBall + kMzWall;
        float knock = 0.f;
        auto hit = [&](V2 cp) {
            const V2 dv = mzBall - cp;
            const float d = len(dv);
            if (d >= reach || d < 1e-6f) return;
            const V2 nrm = dv * (1.f / d);
            mzBall = cp + nrm * reach;
            const float vn = mzVel.x * nrm.x + mzVel.y * nrm.y;
            if (vn < 0.f) {
                knock = std::max(knock, -vn);
                const V2 vt = mzVel - nrm * vn;
                mzVel = vt * 0.93f - nrm * (0.4f * vn);  // a bounce that loses most of it; it scrapes a little along the wall
            }
        };
        for (int st = 0; st < steps; st++) {
            mzBall = mzBall + mzVel * h;
            const float br = len(mzBall);
            float th = std::atan2(mzBall.y, mzBall.x);
            if (th < 0.f) th += kTau;
            for (int i = 0; i < nMzArc; i++) {
                const MzArc& A = mzArc[i];
                if (std::fabs(br - A.r) > reach + 0.02f) continue;
                float u = th;
                if (u < A.a0) u += kTau;
                if (u <= A.a1) {
                    if (br > 1e-5f) hit(mzBall * (A.r / br));
                } else {  // past the end: the nearer end
                    const V2 e0{A.r * std::cos(A.a0), A.r * std::sin(A.a0)}, e1{A.r * std::cos(A.a1), A.r * std::sin(A.a1)};
                    hit(len(mzBall - e0) < len(mzBall - e1) ? e0 : e1);
                }
            }
            for (int i = 0; i < nMzSeg; i++) {
                const V2 a = mzSeg[i].a, ab = mzSeg[i].b - a;
                const float l2 = ab.x * ab.x + ab.y * ab.y;
                const float u = clampf(((mzBall.x - a.x) * ab.x + (mzBall.y - a.y) * ab.y) / l2, 0.f, 1.f);
                hit(a + ab * u);
            }
        }
        if (knock > 0.15f && t - mzLastKnock > 0.07) {  // a knock on a wall: as hard as it hit
            buzz(clampf(0.18f + 0.55f * knock, 0.18f, 0.8f), clampf(0.008f + 0.012f * knock, 0.008f, 0.02f));
            mzLastKnock = t;
        }
        const float v = len(mzVel);
        mzRoll += v * dt;  // rolling: a faint grain, closer together as it speeds up
        if (mzRoll > 0.07f) {
            mzRoll = 0.f;
            if (v > 0.25f && t - mzLastKnock > 0.05) buzz(clampf(0.06f + 0.08f * v, 0.06f, 0.16f), 0.006f);
        }
        const int ring = mzRingOf(mzBall);
        if (ring < mzRingNow) {  // a ring nearer: a soft click
            mzRingNow = ring;
            if (ring > 0) buzz(0.32f, 0.012f);
        }
        if (len(mzBall) < 0.06f) {  // dropped in!
            mzWonAt = t;
            mzVel = {0.f, 0.f};
            sound(SND_SET);
            buzz(0.45f, 0.025f);
            buzz(0.65f, 0.025f, 0.09f);
            buzz(1.f, 0.06f, 0.18f);
        }
    }

    void clockStep(float dt) {
        if (swUi) {  // the stopwatch stays up till it's put away
            if (peek != PEEK_STOPWATCH) swUi = false;
            else if (!swOn && t - swUiTouched > 600.0) closeStopwatch();
            else peekEnd = t + 1e6;
        }
        // the peek: pupils into digits and back
        if (peek != PEEK_NONE && t >= peekEnd) peek = PEEK_NONE;
        if (peek == PEEK_TIMER && !timerOn && t < peekEnd - 0.3f && timerSetFor <= 0.f) peek = PEEK_NONE;
        if (digitPicture(peek)) setPeekDigits(peek);  // (live)
        const bool showing = peek != PEEK_NONE && !(peek == PEEK_CLOCK && t - peekStart < 0.35f);  // (it checks first)
        // the pupils slip away, then each eye melts into its digits; and back the other way round
        peekK += ((showing || clockMorph > 0.f ? 1.f : 0.f) - peekK) * (1.f - std::exp(-dt / 0.06f));
        const float was = clockMorph;
        if (showing && peekK > 0.8f) clockMorph = std::min(1.f, clockMorph + dt / 0.55f);
        else if (!showing) clockMorph = std::max(0.f, clockMorph - dt / 0.45f);
        if (was <= 0.f && clockMorph > 0.f) bounce.v -= 0.6f;  // gathering itself: a little squash before it melts
        if (picture != PEEK_NONE) {  // the eyes blink shut and vanish, and the picture pops out
            if (was <= 0.f && clockMorph > 0.f) toolPopT = t + 1e6;
            if (was < kToolPop && clockMorph >= kToolPop && showing) toolPopT = t;
            toolLeaving = !showing;
        }
        if (was < 1.f && clockMorph >= 1.f) {  // (they land: a squash, then they wobble and settle)
            buzz(0.22f, 0.02f);
            pictureLandT = t;
            bounce.v -= 0.9f;
            if (picture == PEEK_UNMUTE) sound(SND_BOOP);  // and here's its voice back
        }
        if (was > 0.f && clockMorph <= 0.f) bounce.v += 0.7f;  // the eyes are back: boing
        if (clockMorph <= 0.f && peek == PEEK_NONE) picture = PEEK_NONE;
        if (clockMorph <= 0.f) {
            snapDigits();
        } else {  // a digit that changes rolls one step (up for the clock, down for a countdown), with a tick. 0.42 s a roll
            bool changed = false;
            for (int i = 0; i < 4; i++) {
                if (peekDigits[i] != digitsShown[i]) {
                    if (clockMorph >= 1.f) {
                        rollFrom[i] = digitsShown[i];
                        rollK[i] = 0.f;
                        rollDir[i] = peek == PEEK_TIMER ? -1.f : 1.f;
                    }
                    digitsShown[i] = peekDigits[i];
                    changed = true;
                }
                const float rk = rollK[i];
                rollK[i] = clockMorph < 1.f ? 1.f : std::min(1.f, rollK[i] + dt / 0.42f);
                if (rk < 0.8f && rollK[i] >= 0.8f) digitJel[i].v -= 1.3f;  // it lands in its slot: a squash
            }
            for (Spring& j : digitJel) j.step(dt, 1.f, 4.2f, 0.3f);
            if (picture == PEEK_DIAL) clockOffX.reset(-digitsCentre());  // (wound fast: always right in the middle)
            else clockOffX.step(dt, -digitsCentre(), 1.6f, 1.f);  // (glides when the time gets wider or narrower)
            if (changed && clockMorph > 0.5f && digitPicture(picture) && picture != PEEK_DIAL) {
                sound(SND_TICK);
                buzz(0.15f, 0.012f);
            }
        }
        // the timer
        if (timerOn) {
            const float left = timerLeft();
            if (left <= 0.f) {
                if (timerKind == TK_FOCUS) focusDone();
                else if (timerKind == TK_BREAK) breakDone();
                else startRinging();
            } else if (left <= 10.f && timerKind == TK_PLAIN) {  // antsy: a pulse every second, ticks for the last five
                const int sec = (int)std::ceil(left);
                if (sec != lastCountdown) {
                    lastCountdown = sec;
                    if (!asleep) bounce.v -= 0.35f;
                    if (sec <= 5) {
                        sound(SND_BEEP);
                        buzz(0.35f, 0.03f);
                    }
                }
            } else if (t >= nextWatch && !asleep && seq == nullptr && autoMode) {  // glances at its "watch" every 45-90 s
                nextWatch = t + rng.range(45.f, 90.f);
                glanceSteps = 1;
                glance = {rng.f01() < 0.5f ? -0.35f : 0.35f, -0.5f};
                glanceUntil = t + 0.9f;
            }
        }
        alarmStep();
        dialStep(dt);
        menuStep(dt);
        if (breakShowAt > 0.0 && t >= breakShowAt) {
            breakShowAt = 0.0;
            if (timerOn && timerKind == TK_BREAK && !ringing) startPeek(PEEK_TIMER, 2.6f);
        }
        if (ringing && ringKind == RING_NUDGE) {  // a reminder: a gentle "hey!" every few seconds, for half a minute
            if (t >= nextChime) {
                nextChime = t + 4.f;
                sound(SND_TING);
                sound(SND_BOOP, 0.25f);
                buzz(0.45f, 0.03f);
                buzz(0.45f, 0.03f, 0.18f);
                if (!seq) {
                    playSequence(kGreetWiggle, SEQ_N(kGreetWiggle));
                    seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
                    seqMirrors = true;
                }
            }
            if (t - ringStart > 30.f) stopRing();  // (no fuss if you missed it)
        } else if (ringing) {
            if (seq != kAlarm) playSequence(kAlarm, SEQ_N(kAlarm));
            if (t >= nextChime) {
                nextChime = t + 1.2f;
                sound(SND_CHIME);
                for (int i = 0; i < 3; i++) buzz(0.8f, 0.05f, 0.1f * (float)i);
            }
            if (t - ringStart > 60.f) {
                if (ringKind == RING_ALARM && snoozes < 3) {  // the alarm clock: nobody came, so it tries again soon
                    snooze();
                } else {  // nobody came: it stops, and it's a bit put out
                    stopRing();
                    setTemp(PET_EXPR_ANNOYED, 2.5f);
                    nudge(-0.08f, 0.f, 0.f);
                }
            }
        }
        if (focusReady && t - focusReadyT > 900.0) focusReady = false, focusRounds = 0;  // (you've moved on)
    }

    // ---- the classic boot (see kClassic)
    int bootStyle = 0;  // 0 Hex's own (the speck of light), 1 classic
    bool bootPick = false;  // the first boot: once the little Saturn's done, it picks its eyes (kBootPick)
    bool classicOn = false;
    double classicT0 = -100.0;
    V2 ballP, ballV, ballN{0.f, 1.f};
    Spring ballSq;
    float classicFinal[P_COUNT] = {};
    int classicStage = 0, classicFlicks = 0, classicSlides = 0;
    double classicNext = 0.0;
    bool classicSwapped = false, classicWhite = false;
    // The slot machine: the eyes spin past in a row, a different look each, and land on one. It drives
    // slideOff while it runs. The kReel* timings are in seconds and kReelTop is the top speed in looks
    // per second; change them together, since kReelLooks (where it lands) follows from them.
    bool reelOn = false;
    double reelT0 = 0.0;
    float reelPos = 0.f, reelLast = 0.f;
    int reelLook = 0;
    Spring reelLand;
    static constexpr float kReelWind = 0.32f, kReelHold = 0.14f, kReelUp = 0.16f, kReelRun = 0.5f, kReelDown = 1.05f,
                           kReelTop = 8.f, kReelHand = 0.25f,  // kReelHand: this long before it would stop, a spring takes over
                           kReelShut = 0.24f;                   // the eyes closing, before the wind-up
    bool reelSprung = false;
    float reelY = 0.f;  // how far it crouches for the launch
    static constexpr int kReelLooks = 14;  // it lands on the 14th look
    // Where the reel is (in looks passed) u seconds after it starts: a small pull back, a hold, speeding
    // up, a run at top speed, then slowing to land. The landing itself is a spring, in classicStep.
    static float reelAt(float u) {
        const float back = -0.07f;
        if (u < kReelWind) {  // a slow pull back, easing into the hold
            const float w = u / kReelWind;
            return back * w * w * (3.f - 2.f * w);
        }
        u -= kReelWind;
        if (u < kReelHold) return back;
        u -= kReelHold;
        if (u < kReelUp) return back + 0.5f * kReelTop * u * u / kReelUp;
        const float p1 = back + 0.5f * kReelTop * kReelUp;
        u -= kReelUp;
        if (u < kReelRun) return p1 + kReelTop * u;
        const float p2 = p1 + kReelTop * kReelRun;
        u -= kReelRun;
        const float d = std::min(u, kReelDown);
        return p2 + kReelTop * d - 0.5f * kReelTop * d * d / kReelDown;
    }
    static float reelEnd() { return reelAt(kReelWind + kReelHold + kReelUp + kReelRun + kReelDown); }
    float reelVel = 0.f;  // the reel's speed, from reelAt (reelPos jumps as it wraps to the next look)
    uint32_t classicSeed = 1;
    // The classic boot's slime is one metaball field: balls and strands, each contributing r^2 / d^2,
    // summed. It's sampled on a grid in screen pixels as it's built (buildClassic, then gooPart) and
    // shaded per pixel (compositeGoo): slime where the field is over 1, its white heart where it's over
    // `heart`. Using levels of one field keeps the rim an even width whatever shape it's pulled into.
    static constexpr int kGooMax = 100;     // grid points a side, at most
    static constexpr float kGooApart = 1.1f;  // how far apart the halves' centres are when it lets go, in glass radii
    static constexpr int kGooParts = 8;     // the grid is worked out in this many parts, which can run on any cores (pet_prepare)
    struct Goo {
        bool on = false;
        float x0 = 0.f, y0 = 0.f, h = 4.f;  // the first grid point and the spacing, in pixels
        int nx = 0, ny = 0;
        float heart = 2.25f;
        float f[kGooMax * kGooMax];
        // What makes the field, set up by buildClassic: balls (turned and squashed), strands (two segments
        // each; the larger of the two counts) and tails, with the divisions done once up front.
        struct BallF { float x, y, cx, sx, cy, sy, r2; };
        struct SegF { float ax, ay, dx, dy, inv, r2; };
        BallF bf[6 + 8];
        SegF pf[8], tf[8];
        int nb = 0, np = 0, nt = 0;
        V2 o, ax, ay;     // face units to pixels: o + ax x + ay y (idet inverts it)
        float idet = 1.f;
        uint8_t must[(kGooMax / 2 + 1) * (kGooMax / 2 + 1)];  // coarse squares something thin passes near: always sampled in full
        int parts = 0;
        std::atomic<uint8_t> done[kGooParts];
        // where each part found slime (x0 y0 x1 y1, pixels; x1 < x0: none), for next frame's guess at what to redraw
        float ext[kGooParts][4];
        bool extOk = false;  // last frame's parts were all worked out, so ext can be trusted
    } slime;
    // The strands through its neck: heights at the left and right ends (in a half's radius), the
    // thinnest radius (in glass radii), the pull it snaps at, and where along it breaks (-1 left
    // .. 1 right). Add a row or change `snap` to change how it tears apart.
    struct GooStrand {
        float yl, yr, thin, snap, at;
    };
    static constexpr GooStrand kGooStrands[4] = {{0.55f, 0.62f, 0.04f, 0.7f, -0.3f},
                                                 {0.18f, 0.08f, 0.048f, 0.84f, 0.25f},
                                                 {-0.2f, -0.14f, 0.044f, 0.92f, -0.05f},
                                                 {-0.56f, -0.62f, 0.036f, 0.62f, 0.35f}};
    static constexpr float kGooLast = 0.92f;  // the last strand to snap is the split; its ends are back in by kSlimeApart
    static float gooSnapAt(float su) {  // boot time when the pull reaches `su` (the pull is smoothstep of time; bisected back)
        float lo = 0.f, hi = 1.f;
        for (int i = 0; i < 16; i++) {
            const float x = 0.5f * (lo + hi);
            (x * x * (3.f - 2.f * x) < su ? lo : hi) = x;
        }
        return kSlimeSplit + 0.5f * (lo + hi) * (kSlimeApart - kSlimeSplit);
    }

    void playClassicBoot(float oneIn) {
        asleep = false;
        temp = -1;
        std::memcpy(classicFinal, cur, sizeof(classicFinal));  // the look it'll end up with, after all the flicking
        playSequence(kClassic, SEQ_N(kClassic));
        plan = &kClassicPlan;
        revealOneIn = std::max(oneIn, 1.f);
        bootStart = t;
        lastActivity = t;
        bootBurst[0] = bootBurst[1] = bootBurst[2] = false;
        revealOn = true;
        lookSwapped = true;
        for (Sparkle& sp : sparkles) sp.born = -100.f;
        feel.energy = 0.3f;
        classicOn = true;
        classicT0 = t;
        classicStage = classicFlicks = classicSlides = 0;
        classicNext = 0.0;
        classicSeed = rng.next() | 1u;
        classicSwapped = false;
        classicWhite = true;  // the white glass is drawn as the background colour, so only the ball's corner needs redrawing
        val[P_BG_COLOR] = cur[P_BG_COLOR] = classicFinal[P_BG_COLOR];  // dark at first; it fades to white over kClassicDawn
        fullDirty = true;
        ballP = {-0.2f, 0.25f};
        ballV = {1.3f, -0.8f};  // already quick, and it speeds up from here
        ballSq.reset(0.f);
        reelOn = false;
    }
    // jump to a random look right now (only the look params; its tuning stays)
    void flickLook() {
        float v[P_COUNT];
        std::memcpy(v, cur, sizeof(v));
        pet_roll_t r;
        classicSeed = classicSeed * 1664525u + 1013904223u;
        pet_roll(classicSeed, v, &r);
        for (int i = 0; i < P_COUNT; i++)
            if (isLookParam(i)) val[i] = cur[i] = v[i];
        morphing = false;
        fullDirty = true;
    }
    void finalLook() {
        for (int i = 0; i < P_COUNT; i++)
            if (isLookParam(i)) val[i] = cur[i] = classicFinal[i];
        morphing = false;
        fullDirty = true;
    }
    float classicEdge() const {  // the glass's edge, in face units
        return wxPr.scale > 0.f ? 0.5f * (float)std::min(W, H) / wxPr.scale : 1.f;
    }
    static constexpr float kBallR = 0.085f;
    static float mixPacked(float a, float b, float k) {  // blends two packed 24-bit colour params, channel by channel
        const uint32_t x = (uint32_t)a, y = (uint32_t)b;
        uint32_t out = 0;
        for (int sh = 0; sh < 24; sh += 8) {
            const float ca = (float)((x >> sh) & 255u), cb = (float)((y >> sh) & 255u);
            out |= (uint32_t)(ca + (cb - ca) * k + 0.5f) << sh;
        }
        return (float)out;
    }
    void classicStep(float dt) {
        if (!classicOn) return;
        const float c = (float)(t - classicT0);
        if (classicWhite && c < kClassicDawn + 0.05f) {  // the glass fading up to white
            val[P_BG_COLOR] = cur[P_BG_COLOR] =
                mixPacked(classicFinal[P_BG_COLOR], (float)kClassicGlass, smooth01(0.f, kClassicDawn, c));
            fullDirty = true;
        }
        if (classicWhite && c >= kClassicFill) {  // the ball fills the glass: the background goes back to its own colour underneath
            classicWhite = false;
            val[P_BG_COLOR] = cur[P_BG_COLOR] = classicFinal[P_BG_COLOR];
            fullDirty = true;
        }
        if (c < kClassicBounce + 0.6f) {  // the ball, bouncing round the glass, then home to the middle
            const float R = classicEdge() - kBallR * 1.02f;
            if (c < kClassicHome) {  // faster and faster: target speed 1.5 rising 1.6 a second, capped at 5.6
                const float sp = len(ballV), want = std::min(1.5f + 1.6f * c, 5.6f);
                if (sp > 1e-3f) ballV = ballV * (1.f + (want / sp - 1.f) * std::min(1.f, 3.f * dt));
            } else {  // steered home by a spring to the middle, the bounces dying away
                ballV = ballV + (ballP * -30.f - ballV * 6.f) * dt;
            }
            ballP = ballP + ballV * dt;
            const float d = len(ballP);
            if (d > R) {  // hit the edge: reflect (losing 4%), squashed flat against it
                const V2 n = ballP * (1.f / d);
                const float vn = dot(ballV, n);
                if (vn > 0.f) {
                    ballV = (ballV - n * (2.f * vn)) * 0.96f;
                    ballSq.v += 6.f * std::min(vn / 2.5f, 1.3f);
                    ballN = n;
                    buzz(0.35f * std::min(vn / 2.f, 1.f), 0.02f);
                }
                ballP = n * R;
            }
            ballSq.step(dt, 0.f, 3.2f, 0.32f);
            return;
        }
        if (!bootBurst[1] && c >= gooSnapAt(kGooLast)) {  // snap! the last strand goes and it's in two
            bootBurst[1] = true;
            buzz(1.f, 0.05f);
            for (int i = 0; i < 5; i++)
                spawnSparkle(V2{rng.range(-0.08f, 0.08f), P()[P_LAYOUT_Y] + rng.range(-0.2f, 0.2f)}, rng.range(0.05f, 0.08f),
                             rng.range(0.3f, 0.45f), 0.02f * (float)i);
        }
        if (!classicSwapped && c >= kSlimeApart - 0.05f) {  // while they're still hidden: they arrive in some other look, not their own
            classicSwapped = true;
            flickLook();
        }
        const float sf = kClassicIntro + kClassicFormed;  // from here they're eyes
        if (c < sf) return;
        if (seq == kClassic) return;  // kClassic still has its last moment to run
        if (seq && classicStage < 3) endSeq();  // nothing else plays over it until it's awake
        const float u = c - sf;
        switch (classicStage) {
            case 0:  // they open on a look, then flick through 11 more, a twinkle every third
                if (t >= classicNext) {
                    if (classicFlicks < 11) {
                        flickLook();
                        classicFlicks++;
                        for (int e = 0; e < 2; e++) jel[e].v += 0.9f;  // each new look pops in
                        if (classicFlicks % 3 == 0) sparkleBurst(0.6f, 0.95f, 3, 0.06f);
                        buzz(0.2f, 0.015f);
                        classicNext = t + 0.085 + 0.004 * classicFlicks;
                    } else {  // the eyes shut (a held blink) through the wind-up and open as the reel goes
                        classicStage = 1;
                        classicNext = t + kReelShut;
                        const float sc = 0.75f, shutFor = kReelShut - 0.2f * sc + kReelWind + kReelHold;
                        startBlink(shutFor / sc, sc);
                        nextBlink = t + 3.f;  // no blink of its own in the middle of it
                    }
                }
                break;
            case 1: {  // the slot machine: a pull back, then the looks spin past, slowing to land on one
                if (!reelOn && t >= classicNext) {
                    reelOn = true;
                    slideDir = {1.f, 0.f};
                    reelT0 = t;
                    reelLook = 0;
                    reelLast = 0.f;
                    reelLand.reset(0.f);
                    reelSprung = false;
                }
                if (!reelOn) break;
                if (rng.f01() < dt * 5.f) {  // twinkles drifting by, about five a second
                    const float a = rng.range(0.f, kTau), r = rng.range(0.55f, 0.92f);
                    spawnSparkle(V2{std::cos(a) * r, std::sin(a) * r}, rng.range(0.04f, 0.07f), rng.range(0.35f, 0.6f));
                }
                const float u = (float)(t - reelT0), span = kReelWind + kReelHold + kReelUp + kReelRun + kReelDown;
                float pos = reelAt(u);
                // The wind-up: it crouches, pulling back and squashing down, holds a beat trembling, and
                // lets go (then the speed stretches it).
                const float W = kReelWind + kReelHold;
                const float crouch = u < W ? smooth01(0.f, kReelWind, u) : 1.f - smooth01(W, W + 0.12f, u);
                reelY = -0.05f * crouch;
                const float wq = u < W ? 0.13f * crouch : 0.f;
                slideSq.y += (wq - slideSq.y) * std::min(1.f, (u < W ? 12.f : 30.f) * dt);
                if (u >= W && u < W + dt) slideSq.v -= 1.2f;  // the spring lets go
                if (u >= kReelWind && u < W) pos += 0.004f * std::sin(90.f * u);  // trembling during the hold
                const float hand = span - kReelHand;
                if (u >= hand) {  // the last one lands: still moving, it runs a little past the middle and springs back
                    if (!reelSprung) {
                        reelSprung = true;
                        reelLand.reset(reelAt(hand) - reelEnd());
                        reelLand.v = (reelAt(hand) - reelAt(hand - 0.004f)) / 0.004f;
                    }
                    reelLand.step(dt, 0.f, 1.6f, 0.5f);  // overshoots by ~6% of a look and is back within ~0.8 s
                    pos = reelEnd() + reelLand.y;
                    if (u > hand + 1.f) {
                        reelOn = false;
                        reelY = 0.f;
                        slideOff = {};
                        classicStage = 2;
                        classicNext = t + 0.2;
                        classicFlicks = 0;
                        setTemp(PET_EXPR_ASLEEP, 3.4f);  // the last one closes, and stage 2 keeps flicking as it does
                        break;
                    }
                }
                // each look passes off to the left and the next comes in from the right (swapped while off the glass)
                const float fit = std::round(reelEnd()) / reelEnd();  // scaled to a whole number of looks, so it starts and lands centred
                const float q = pos * fit, k = std::floor(q + 0.5f), f = q - k;
                if ((int)k > reelLook) {
                    reelLook = (int)k;
                    flickLook();
                }
                reelPos = -f * 2.f * slideFar();
                reelVel = (u < hand ? -(reelAt(u + 0.004f) - reelAt(u)) / 0.004f : -reelLand.v) * fit * 2.f * slideFar();
                break;
            }
            case 2:  // six more flicks, slowing, as the eyes shut; once shut it takes its own look
                if (t >= classicNext && classicFlicks < 6) {
                    flickLook();
                    classicFlicks++;
                    classicNext = t + 0.11 + 0.035 * classicFlicks;
                }
                if (classicFlicks >= 6 && t >= classicNext + 0.45) {
                    finalLook();
                    classicStage = 3;
                    classicNext = t + 0.35;
                }
                break;
            case 3:  // a little wake-up (kClassicWake): the eyes open, and it has a look round
                if (t >= classicNext) {
                    temp = -1;
                    playSequence(kClassicWake, SEQ_N(kClassicWake));
                    classicOn = false;
                }
                break;
        }
        (void)u;
    }
    // Sampling the slime's field. These run for every grid point every frame of the slime, so they're
    // kept cheap: a fast reciprocal instead of a divide, and a cap so the inside stays flat.
    static float gooRcp(float x) {  // 1/x to a few parts in a million: a bit-trick guess and two Newton steps
        uint32_t b;
        std::memcpy(&b, &x, 4);
        b = 0x7EF311C3u - b;
        float y;
        std::memcpy(&y, &b, 4);
        y = y * (2.f - x * y);
        return y * (2.f - x * y);
    }
    static float gooSeg(const Goo::SegF& q, float x, float y) {  // r^2 / d^2 to the nearest point on a segment
        const float rx = x - q.ax, ry = y - q.ay;
        const float w = clampf((rx * q.dx + ry * q.dy) * q.inv, 0.f, 1.f);
        const float ex = rx - w * q.dx, ey = ry - w * q.dy;
        return q.r2 * gooRcp(ex * ex + ey * ey + 1e-6f);
    }
    float gooField(float x, float y) const {  // the whole field at a point, face units
        const Goo& g = slime;
        float f = 0.f;
        for (int i = 0; i < g.nb; i++) {
            const Goo::BallF& q = g.bf[i];
            const float dx = x - q.x, dy = y - q.y;
            const float a = dx * q.cx + dy * q.sx, b = dy * q.cy - dx * q.sy;
            f += q.r2 * gooRcp(a * a + b * b + 1e-6f);
        }
        for (int i = 0; i < g.np; i += 2) f += std::max(gooSeg(g.pf[i], x, y), gooSeg(g.pf[i + 1], x, y));
        for (int i = 0; i < g.nt; i++) f += gooSeg(g.tf[i], x, y);
        return std::min(f, 6.f);  // well past both levels: flat inside, so only the real edges are steep
    }
    float gooAt(int i, int j) const {  // the field at grid point (i, j)
        const Goo& g = slime;
        const float qx = g.x0 + (float)i * g.h - g.o.x, qy = g.y0 + (float)j * g.h - g.o.y;  // pixels to face units, via idet
        return gooField((qx * g.ay.y - qy * g.ay.x) * g.idet, (g.ax.x * qy - g.ax.y * qx) * g.idet);
    }
    // The coarse grid is every other point (plus the last one); coarse index k maps to fine index here
    static int gooCoarse(int k, int n) { return std::min(2 * k, n - 1); }
    // One part of the grid: a band of rows of coarse squares, kGooParts in all. Neighbouring parts
    // only share their boundary row of corners, which both write with the same values, so parts can
    // run at once on different cores. The field is worked out exactly at each
    // square's corners; the points in between are worked out too only where it matters, where one of
    // the two edges might cross the square or something thin (a strand, a bead) passes near. Elsewhere
    // the field is smooth and the in-between points are interpolated from the corners.
    void gooPart(int part) {
        Goo& g = slime;
        const int nx = g.nx, ny = g.ny, ncc = nx / 2, ncr = ny / 2;
        const int r0 = part * ncr / kGooParts, r1 = (part + 1) * ncr / kGooParts;
        float* ext = g.ext[part];
        ext[0] = ext[1] = 1e9f, ext[2] = ext[3] = -1e9f;
        if (r1 <= r0) return;
        float* F = g.f;
        const float lv[2] = {1.f, g.heart};  // the two levels that make visible edges: the rim and the heart
        for (int r = r0; r < r1; r++) {
            const int j = gooCoarse(r, ny), j1 = gooCoarse(r + 1, ny);
            for (int c = 0; c <= ncc; c++) {  // the corners: the top row only for the part's first band (otherwise it's the band above's bottom)
                const int i = gooCoarse(c, nx);
                if (r == r0) F[j * nx + i] = gooAt(i, j);
                F[j1 * nx + i] = gooAt(i, j1);
            }
            // each square fills its points except its right column and bottom row, which belong to the next
            // square; the last square in a row or column fills its edge too
            const int jEnd = r + 1 == ncr ? j1 : j1 - 1;
            for (int c = 0; c < ncc; c++) {
                const int i = gooCoarse(c, nx), i1 = gooCoarse(c + 1, nx);
                const float a = F[j * nx + i], b = F[j * nx + i1], cc = F[j1 * nx + i], d = F[j1 * nx + i1];
                const float lo = std::min(std::min(a, b), std::min(cc, d)), hi = std::max(std::max(a, b), std::max(cc, d));
                // How far the field can bow away from a straight line across the square: about 0.19 d^2 / f
                // for a 1/r^2 field, d being its change across the square. Doubled, to be safe.
                const float slack = 0.03f + 0.4f * (hi - lo) * (hi - lo) / std::max(lo, 0.1f);
                const float band = 0.36f * (hi - lo) / g.h + 0.02f;  // about half the steepest slope across it, (hi - lo) sqrt2 / 2h
                bool full = g.must[r * ncc + c] != 0;
                for (int k = 0; k < 2 && !full; k++) full = lv[k] + band > lo - slack && lv[k] - band < hi + slack;
                const int iEnd = c + 1 == ncc ? i1 : i1 - 1;
                const float sx = 1.f / (float)std::max(1, i1 - i), sy = 1.f / (float)std::max(1, j1 - j);
                for (int jj = j; jj <= jEnd; jj++)
                    for (int ii = i; ii <= iEnd; ii++) {
                        if ((ii == i || ii == i1) && (jj == j || jj == j1)) continue;  // a corner: already done
                        if (full) {
                            F[jj * nx + ii] = gooAt(ii, jj);
                        } else {
                            const float fx = (float)(ii - i) * sx, fy = (float)(jj - j) * sy;
                            F[jj * nx + ii] = (a * (1.f - fx) + b * fx) * (1.f - fy) + (cc * (1.f - fx) + d * fx) * fy;
                        }
                    }
            }
        }
        // the slime's extent in these rows (any point over 0.6, near the rim or inside), in pixels
        const int jA = gooCoarse(r0, ny), jB = gooCoarse(r1, ny);
        int ia = nx, ib = -1, ja = ny, jb = -1;
        for (int j = jA; j <= jB; j++) {
            const float* row = F + j * nx;
            for (int i = 0; i < nx; i++)
                if (row[i] > 0.6f) {
                    ia = std::min(ia, i), ib = std::max(ib, i), ja = std::min(ja, j), jb = std::max(jb, j);
                    break;
                }
            for (int i = nx - 1; i > ia; i--)
                if (row[i] > 0.6f) {
                    ib = std::max(ib, i);
                    break;
                }
        }
        if (ib >= 0) {  // one cell of slack each way: the edge can be up to a cell beyond the last point inside
            ext[0] = g.x0 + (float)(ia - 1) * g.h, ext[2] = g.x0 + (float)(ib + 1) * g.h;
            ext[1] = g.y0 + (float)(ja - 1) * g.h, ext[3] = g.y0 + (float)(jb + 1) * g.h;
        }
    }
    int gooPrepareCount() const { return slime.on ? slime.parts : 0; }
    void gooPrepare(int part) {
        if (part < 0 || part >= slime.parts || slime.done[part].load(std::memory_order_acquire)) return;
        gooPart(part);
        slime.done[part].store(1, std::memory_order_release);
    }
    // Drawing with parts not yet prepared: they're done here first. Only safe when drawing on one core;
    // with more, the host must call pet_prepare for every part before drawing.
    void gooReady() const {
        if (!slime.on) return;
        for (int k = 0; k < slime.parts; k++)
            if (!slime.done[k].load(std::memory_order_acquire)) const_cast<pet*>(this)->gooPrepare(k);
    }

    // The classic boot's own shapes, added to the UI scene's extra-shapes list: first the black ball, then
    // the slime. The ball is a plain polygon. The slime is only set up here, as a field sampled on a pixel
    // grid (Goo) that gooPart fills in later and compositeGoo shades, so most of the work below is deciding
    // the grid and which part of the screen needs redrawing.
    template <typename ToPx>
    void buildClassic(const ToPx& toPx, Box& box) {
        {  // if every part of last frame's grid got worked out, we know where it was (used for the redraw box)
            bool all = slime.on && slime.parts == kGooParts;
            for (int k = 0; all && k < kGooParts; k++) all = slime.done[k].load(std::memory_order_acquire) != 0;
            slime.extOk = all;
        }
        slime.on = false;
        if (!classicOn) return;
        const float c = (float)(t - classicT0);
        if (c >= kClassicIntro + 0.3f) return;
        auto shape = [&](int nc, int n, uint32_t col, float a) -> V2* {
            if (ui.nWx >= UiScene::kWxShapes || ui.nWxPts + nc * n > UiScene::kWxPts) return nullptr;
            ui.wx[ui.nWx++] = {ui.nWxPts, n, nc, a, col};
            V2* out = ui.wxPts + ui.nWxPts;
            ui.nWxPts += nc * n;
            return out;
        };
        auto finish = [&](const V2* pts, int nc, int n) {
            for (int k = 0; k < nc; k++) {
                const Contour cs{pts + k * n, n};
                box = unite(box, contourBounds(&cs, 1));
            }
        };
        auto ellipse = [&](V2* out, int n, V2 ctr, float rx, float ry, float rot, bool rev) {
            const float cr = std::cos(rot), sr = std::sin(rot);
            for (int i = 0; i < n; i++) {
                const float a = kTau * (float)(rev ? n - 1 - i : i) / (float)n;
                const V2 q{std::cos(a) * rx, std::sin(a) * ry};
                out[i] = toPx(ctr + V2{q.x * cr - q.y * sr, q.x * sr + q.y * cr});
            }
        };
        if (c < kClassicFill + 0.05f) {  // the ball: it pops in, bounces, then swells to fill the glass
            float r = kBallR * easeOutBackW(c / 0.35f);
            if (c > kClassicBounce) {
                const float u = (c - kClassicBounce) / (kClassicFill - kClassicBounce);
                const float dip = std::sin(kPi * smooth01(0.f, 0.3f, u)) * 0.2f;  // it shrinks a touch first, like a breath in
                r = kBallR * (1.f - dip) + (classicEdge() * 1.5f - kBallR) * smooth01(0.25f, 1.f, u) * smooth01(0.25f, 1.f, u);
            }
            float sq = clampf(ballSq.y, -0.35f, 0.35f);
            float rot = std::atan2(ballN.y, ballN.x);
            const float sp = c < kClassicBounce ? len(ballV) : 0.f;
            if (std::fabs(sq) < 0.04f && sp > 1.5f) {  // in flight, fast: stretched along the way it's going
                sq = -std::min(0.05f * (sp - 1.5f), 0.14f);
                rot = std::atan2(ballV.y, ballV.x);
            }
            V2* b = shape(1, 40, 0x0A0A0Cu, 1.f);
            if (b) {
                ellipse(b, 40, c > kClassicBounce ? ballP * (1.f - smooth01(kClassicBounce, kClassicBounce + 0.2f, c)) : ballP,
                        r * (1.f - sq), r * (1.f + 0.6f * sq), rot, false);
                finish(b, 1, 40);
            }
            return;
        }
        // The slime: a speck in the dark grows into a wobbling blob of jelly, squeezes (anticipation), and is
        // pulled in two. Strands run through the neck as it's drawn out, starting as streaks in its heart and
        // thinning into threads. Each one snaps on its own and its ends spring back into the halves, balling
        // up as they go; the last to snap is the split. It's all one field (Goo), so the neck, the strands and
        // their ends blend into each other smoothly.
        if (c < kSlimeIn || c >= kSlimeApart) return;
        const float Rb = 0.5f * classicEdge(), cy = P()[P_LAYOUT_Y], k2 = 2.f * Rb;  // k2: the glass's width, the unit some offsets are in
        const float g = smooth01(kSlimeIn + 0.15f, kSlimeBig, c);
        const float pop = clampf((c - kSlimeIn) / 0.22f, 0.f, 1.f);
        const float size = 0.06f * Rb * pop + 0.94f * Rb * (1.f - std::pow(1.f - g, 1.8f)) *
                                                  (1.f + 0.06f * std::sin(kTau * 2.5f * g) * (1.f - g) * smooth01(0.f, 0.15f, g));
        const float sq = std::sin(kPi * smooth01(kSlimeBig, kSlimeSplit, c));
        const float u = smooth01(kSlimeSplit, kSlimeApart, c), pull = 1.f - (1.f - u) * (1.f - u);
        const float cx = kGooApart * Rb * pull, R = size * (1.f - 0.29f * pull);
        const float jig = (0.14f + 0.06f * sq) * (1.f - 0.5f * smooth01(0.75f, 1.f, u));
        // the jelly: each half squashes and stretches along an axis that drifts round, settling as it lets go
        const float wA = (0.11f + 0.05f * sq) * smooth01(kSlimeIn + 0.2f, kSlimeIn + 0.7f, c) * (1.f - 0.6f * smooth01(0.6f, 1.f, u));
        struct Ball {
            float x, y, r2, sx = 1.f, sy = 1.f, ca = 1.f, sa = 0.f;  // sx, sy: squash and stretch along an axis turned by (ca, sa)
        };
        struct Seg { float ax, ay, bx, by, r2; };
        Ball balls[6 + 8];
        Seg pairs[8], tails[8];  // a whole strand is two segments (pairs), the field the larger of the two; tails are snapped ends
        int nb = 0, np = 0, nt = 0;
        for (int side = 0; side < 2; side++) {  // each half: a ball and two smaller ones going round inside it
            const float sx = side ? 1.f : -1.f, rm = 0.82f * R * (1.f + 0.1f * sq);
            const float w = wA * std::sin(7.2f * c + (float)side * 2.3f), rot = 0.5f * std::sin(1.7f * c + (float)side * 1.1f);
            balls[nb++] = {sx * cx, cy, rm * rm, 1.f + w, 1.f - 0.8f * w, std::cos(rot), std::sin(rot)};
            for (int k = 0; k < 2; k++) {
                const float a = c * (2.3f + 1.1f * (float)k) * (k ? -1.f : 1.f) + (float)side * 1.7f + (float)k * 2.1f;
                balls[nb++] = {sx * cx + std::cos(a) * jig * R * 2.2f, cy + std::sin(a) * jig * R * 2.2f * (1.f + 0.6f * sq),
                               0.42f * R * 0.42f * R};
            }
        }
        if (c >= kSlimeSplit) {
            const float thin = smooth01(0.15f, 0.7f, u);
            for (const GooStrand& S : kGooStrands) {
                const float rr = (0.26f * R * (1.f - thin) + S.thin * Rb * thin) * (1.f - 0.35f * smooth01(S.snap - 0.12f, S.snap, u)) *
                                 smooth01(0.f, 0.1f, u);  // eases in as the pull starts
                const float yl = cy + S.yl * R, yr = cy + S.yr * R, ym = 0.5f * (yl + yr) - 0.05f * k2 * u * u;
                const float xb = S.at * std::max(cx - 0.8f * R, 0.f);
                const float cs = gooSnapAt(S.snap);
                if (c < cs) {  // whole: from one half's middle, sagging, to the other's
                    pairs[np++] = {-cx, yl, xb, ym, rr * rr};
                    pairs[np++] = {xb, ym, cx, yr, rr * rr};
                    continue;
                }
                const float k = (c - cs) / 0.16f;  // snapped: each end springs back into its half over 0.16 s, balling up
                if (k >= 1.f) continue;
                const float e = 1.f - (1.f - k) * (1.f - k);
                for (int side = 0; side < 2; side++) {
                    const float hx = side ? cx : -cx, hy = side ? yr : yl;
                    const float gone = 1.f - smooth01(0.6f, 1.f, k);  // it shrinks away into the half rather than vanishing
                    const float tx = xb + (0.75f * hx - xb) * e, ty = ym + (hy - ym) * e, re = rr * (1.f - 0.3f * e) * gone;
                    tails[nt++] = {hx, hy, tx, ty, re * re};
                    const float rb = 1.5f * rr * (1.f - 0.5f * e) * gone;
                    balls[nb++] = {tx, ty, rb * rb};
                }
            }
        }
        // Hand the pieces to gooField in the form it wants, with the divisions done once here rather than at
        // every sample.
        Goo& G = slime;
        G.nb = nb, G.np = np, G.nt = nt;
        for (int i = 0; i < nb; i++) {
            const Ball& q = balls[i];
            G.bf[i] = {q.x, q.y, q.ca / q.sx, q.sa / q.sx, q.ca / q.sy, q.sa / q.sy, q.r2};
        }
        auto segF = [](const Seg& q) {
            const float dx = q.bx - q.ax, dy = q.by - q.ay;
            return Goo::SegF{q.ax, q.ay, dx, dy, 1.f / (dx * dx + dy * dy + 1e-9f), q.r2};
        };
        for (int i = 0; i < np; i++) G.pf[i] = segF(pairs[i]);
        for (int i = 0; i < nt; i++) G.tf[i] = segF(tails[i]);
        // The grid is in screen pixels, covering where the slime could be. The screen may be rotated, so toPx is
        // a rotation, a scale and a shift; its axes are kept so gooAt can map pixels back to face units.
        const V2 o = toPx(V2{0.f, 0.f}), ax = toPx(V2{1.f, 0.f}) - o, ay = toPx(V2{0.f, 1.f}) - o;
        const float det = ax.x * ay.y - ax.y * ay.x;
        if (std::fabs(det) < 1e-9f) return;
        G.o = o, G.ax = ax, G.ay = ay, G.idet = 1.f / det;
        const float hw = cx + 1.8f * R + 0.02f, hh = 1.8f * R * (1.f + 0.3f * sq) + 0.05f * k2;  // margin: the summed field still counts out to ~1.5 R
        float px0 = 1e9f, py0 = 1e9f, px1 = -1e9f, py1 = -1e9f;
        for (int k = 0; k < 4; k++) {
            const V2 q = toPx(V2{(k & 1) ? hw : -hw, cy + ((k & 2) ? hh : -hh)});
            px0 = std::min(px0, q.x), px1 = std::max(px1, q.x), py0 = std::min(py0, q.y), py1 = std::max(py1, q.y);
        }
        px0 = std::max(px0, 0.f), py0 = std::max(py0, 0.f), px1 = std::min(px1, (float)W), py1 = std::min(py1, (float)H);
        if (px1 <= px0 || py1 <= py0) return;
        // Grid spacing: 4.5 px, or wider if that wouldn't fit in kGooMax points a side. Smaller is smoother
        // at the edges but every point costs a field evaluation.
        const float h = std::max(4.5f, std::max(px1 - px0, py1 - py0) / (float)(kGooMax - 1));
        G.nx = std::min(kGooMax, (int)std::ceil((px1 - px0) / h) + 1);
        G.ny = std::min(kGooMax, (int)std::ceil((py1 - py0) / h) + 1);
        G.x0 = px0, G.y0 = py0, G.h = h;
        G.heart = 1.f + 1.25f * (1.f - smooth01(kSlimeApart - 0.45f, kSlimeApart - 0.05f, c));  // the white heart spreads over the rim near the end
        const int nx = G.nx, ny = G.ny, ncc = nx / 2, ncr = ny / 2;
        if (ncc < 1 || ncr < 1) return;
        // Mark the coarse squares that something thin (a strand, a small bead) passes near. gooPart samples
        // every point in those instead of interpolating from the corners, which could miss a strand entirely.
        std::memset(G.must, 0, (size_t)ncc * ncr);
        const float pxPerUnit = std::sqrt(std::fabs(det));
        float bx0 = 1e9f, by0 = 1e9f, bx1 = -1e9f, by1 = -1e9f;  // and the box they reach, which needs redrawing
        auto mark = [&](float fx0, float fy0, float fx1, float fy1, float r) {
            const V2 a = toPx(V2{fx0, fy0}), b = toPx(V2{fx1, fy1});
            const float reach = 3.3f * r * pxPerUnit + 1.5f * h;  // beyond this a piece adds under 0.1 to the field
            bx0 = std::min(bx0, std::min(a.x, b.x) - reach), bx1 = std::max(bx1, std::max(a.x, b.x) + reach);
            by0 = std::min(by0, std::min(a.y, b.y) - reach), by1 = std::max(by1, std::max(a.y, b.y) + reach);
            const int i0 = std::max(0, (int)((std::min(a.x, b.x) - reach - px0) / (2.f * h)));
            const int i1 = std::min(ncc - 1, (int)((std::max(a.x, b.x) + reach - px0) / (2.f * h)));
            const int j0 = std::max(0, (int)((std::min(a.y, b.y) - reach - py0) / (2.f * h)));
            const int j1 = std::min(ncr - 1, (int)((std::max(a.y, b.y) + reach - py0) / (2.f * h)));
            for (int j = j0; j <= j1; j++)
                for (int i = i0; i <= i1; i++) G.must[j * ncc + i] = 1;
        };
        const float thinR = 3.f * h / pxPerUnit;  // a bead smaller than this could fall between coarse points
        for (int k = 0; k < np; k++) mark(pairs[k].ax, pairs[k].ay, pairs[k].bx, pairs[k].by, std::sqrt(pairs[k].r2));
        for (int k = 0; k < nt; k++) mark(tails[k].ax, tails[k].ay, tails[k].bx, tails[k].by, std::sqrt(tails[k].r2));
        for (int k = 0; k < nb; k++) {
            const float r = std::sqrt(balls[k].r2) * std::max(balls[k].sx, balls[k].sy);
            if (r < thinR) mark(balls[k].x, balls[k].y, balls[k].x, balls[k].y, r);
        }
        // Where it is, for the redraw box. The grid itself is only filled in later (gooPart, from pet_prepare,
        // possibly on several cores), so use where it was last frame, padded by how far it can move in one
        // frame (a few pixels at most). The first time there's no last frame, so sample every 4th point.
        if (G.extOk) {
            constexpr float kMove = 10.f;
            for (int k = 0; k < kGooParts; k++) {
                const float* e = G.ext[k];
                if (e[2] < e[0]) continue;
                bx0 = std::min(bx0, e[0] - kMove), by0 = std::min(by0, e[1] - kMove);
                bx1 = std::max(bx1, e[2] + kMove), by1 = std::max(by1, e[3] + kMove);
            }
        } else {
            constexpr int kStep = 4;
            int gi0 = nx, gj0 = ny, gi1 = -1, gj1 = -1;
            for (int j = 0;; j = std::min(j + kStep, ny - 1)) {
                for (int i = 0;; i = std::min(i + kStep, nx - 1)) {
                    if (gooAt(i, j) > 0.4f) gi0 = std::min(gi0, i), gi1 = std::max(gi1, i), gj0 = std::min(gj0, j), gj1 = std::max(gj1, j);
                    if (i == nx - 1) break;
                }
                if (j == ny - 1) break;
            }
            if (gi1 >= 0) {  // a step's slack all round: the edge could reach most of the way to the next point out
                bx0 = std::min(bx0, px0 + (float)(gi0 - kStep) * h), bx1 = std::max(bx1, px0 + (float)(gi1 + kStep) * h);
                by0 = std::min(by0, py0 + (float)(gj0 - kStep) * h), by1 = std::max(by1, py0 + (float)(gj1 + kStep) * h);
            }
        }
        if (bx1 < bx0) return;
        G.parts = kGooParts;
        for (int k = 0; k < kGooParts; k++) G.done[k].store(0, std::memory_order_relaxed);
        G.on = true;
        box = unite(box, intersect(Box{(int)std::floor(std::max(bx0, px0)) - 1, (int)std::floor(std::max(by0, py0)) - 1,
                                       (int)std::ceil(std::min(bx1, px0 + (float)(nx - 1) * h)) + 1,
                                       (int)std::ceil(std::min(by1, py0 + (float)(ny - 1) * h)) + 1},
                                   Box{0, 0, W, H}));
    }
    // The slime (Goo), per pixel: the field is interpolated between grid points and the edges anti-aliased.
    // A pixel's coverage is how far the field is from the edge level divided by how steeply it's rising
    // there, so the edge stays about a pixel soft whatever the grid spacing.
    void compositeGoo(Px* buf, int rx, int ry, int rw, int rh) const {
        if (!slime.on || slime.nx < 2 || slime.ny < 2) return;
        // the colours: a warm grey rim round a cream-white heart (change these to recolour the slime)
        constexpr RGB rim{0xE4 / 255.f, 0xDA / 255.f, 0xCA / 255.f}, heart{1.f, 0xF7 / 255.f, 0xE6 / 255.f};
        const float inv = 1.f / slime.h;
        Px heartPx[3], rimPx[3];
        storePx(heartPx, heart);
        storePx(rimPx, rim);
        const int x0 = std::max(rx, (int)slime.x0), y0 = std::max(ry, (int)slime.y0);
        const int x1 = std::min(rx + rw, (int)(slime.x0 + (float)(slime.nx - 1) * slime.h));
        const int y1 = std::min(ry + rh, (int)(slime.y0 + (float)(slime.ny - 1) * slime.h));
        // The first pixel of each column of cells, worked out once. It's a ceil, done by hand since the values
        // are positive here and std::ceil is slow on the ESP32.
        int colX[kGooMax + 1];
        for (int i = 0; i < slime.nx; i++) {
            const float v = slime.x0 + (float)i * slime.h - 0.5f;
            int c = (int)v;
            if ((float)c < v) c++;
            colX[i] = c;
        }
        if (y1 <= y0 || x1 <= x0) return;
        const int i0 = std::max(0, (int)(((float)x0 + 0.5f - slime.x0) * inv)), i1 = std::min(slime.nx - 2, (int)(((float)x1 - 0.5f - slime.x0) * inv));
        // The cells, a row of them at a time (each row of cells covers a few rows of pixels). Each cell is
        // sorted into a kind: 0 outside, 1 all heart, 3 all rim, or 2 an edge runs through it, and only kind 2
        // is shaded pixel by pixel. An edge is smoothed over half its slope either side, and the slope in a
        // cell is at most 1.415 (hi - lo) / h, which is where `e` comes from.
        const float solid = std::max(2.f, slime.heart + 1.f), heartE = std::max(1.f, slime.heart);
        uint8_t kinds[kGooMax];
        int kindsRow = -1, first = 0, last = -1;
        for (int y = y0; y < y1; y++) {
            const float gy = ((float)y + 0.5f - slime.y0) * inv;
            const int j = std::min(std::max((int)gy, 0), slime.ny - 2);
            const float fy = gy - (float)j;
            const float* r0 = slime.f + j * slime.nx;
            const float* r1 = r0 + slime.nx;
            if (j != kindsRow) {
                kindsRow = j;
                first = i1 + 1, last = -1;
                for (int i = i0; i <= i1; i++) {
                    const float a = r0[i], b = r0[i + 1], cc = r1[i], d = r1[i + 1];
                    const float lo = std::min(std::min(a, b), std::min(cc, d)), hi = std::max(std::max(a, b), std::max(cc, d));
                    const float e = 0.7075f * (hi - lo) * inv + 0.01f;
                    uint8_t k = 0;
                    if (hi > 1.f - e) {
                        k = (lo >= solid || lo >= heartE + e) ? 1 : (lo >= 1.f + e && hi <= slime.heart - e) ? 3 : 2;
                        first = std::min(first, i), last = i;
                    }
                    kinds[i] = k;
                }
            }
            Px* row = buf + (size_t)(y - ry) * rw * 3;
            for (int i = first; i <= last; i++) {
                const uint8_t kind = kinds[i];
                if (kind == 0) continue;
                const int xs = std::max(x0, colX[i]), xe = std::min(x1, colX[i + 1]);
                if (xe <= xs) continue;
                Px* px = row + (size_t)(xs - rx) * 3;
                if (kind != 2) {
                    fillPx(px, xe - xs, kind == 1 ? heartPx : rimPx);
                    continue;
                }
                const float a = r0[i], b = r0[i + 1], cc = r1[i], d = r1[i + 1];
                const float ex = (b - a) * (1.f - fy) + (d - cc) * fy;  // the field's change across the cell, along this row
                const float left = a * (1.f - fy) + cc * fy, dvx = ex * inv, dvx2 = dvx * dvx;
                // Along the row, the field and its vertical slope both change by a fixed step per pixel.
                const float fx0 = ((float)xs + 0.5f - slime.x0) * inv - (float)i;
                float v = left + ex * fx0, dvy = ((cc - a) * (1.f - fx0) + (d - b) * fx0) * inv;
                const float dv = ex * inv, ddvy = ((d - b) - (cc - a)) * inv * inv;
                const float hl = slime.heart, hs = slime.heart + 1.f;
                for (int x = xs; x < xe; x++, px += 3, v += dv, dvy += ddvy) {
                    // 1 / slope by the fast inverse square root trick (two Newton steps): no divide or sqrt
                    const float s2 = dvx2 + dvy * dvy + 1e-8f;
                    uint32_t bits;
                    std::memcpy(&bits, &s2, 4);
                    bits = 0x5F3759DFu - (bits >> 1);
                    float is;
                    std::memcpy(&is, &bits, 4);
                    is = is * (1.5f - 0.5f * s2 * is * is);
                    is = is * (1.5f - 0.5f * s2 * is * is);
                    const float k = v >= 2.f ? 1.f : clampf((v - 1.f) * is + 0.5f, 0.f, 1.f);  // well inside: fully covered
                    if (k <= 0.f) continue;
                    const float tH = v >= hs ? 1.f : clampf((v - hl) * is + 0.5f, 0.f, 1.f);
                    // In 12-bit fixed point: blend the rim toward the heart by tH, then over the pixel by k.
                    const int32_t T = (int32_t)(tH * 4096.f + 0.5f), K = (int32_t)(k * 4096.f + 0.5f);
                    for (int ch = 0; ch < 3; ch++) {
                        const int32_t col = (int32_t)rimPx[ch] + ((((int32_t)heartPx[ch] - (int32_t)rimPx[ch]) * T) >> 12);
                        px[ch] = K >= 4096 ? (Px)col : (Px)((int32_t)px[ch] + ((((col - (int32_t)px[ch]) * K)) >> 12));
                    }
                }
            }
        }
    }
    // Ease-out with an overshoot (k = 1.7 sets how far past 1 it goes), for the ball popping in.
    static float easeOutBackW(float u) {
        u = clampf(u, 0.f, 1.f);
        const float k = 1.7f, v = u - 1.f;
        return 1.f + (k + 1.f) * v * v * v + k * v * v;
    }

    // Power-on. Hex's own boot (the speck of light that divides into eyes), or the classic one when
    // bootStyle is 1. oneIn is how rare its look is (1 in N): rarer looks get more sparkles.
    void playBoot(float oneIn) {
        if (bootStyle == 1 && !pixelStyle()) return playClassicBoot(oneIn);
        if (!pixelStyle()) {  // the little Saturn, then it picks its eyes (the pixel faces build theirs: kBoot)
            std::memcpy(classicFinal, cur, sizeof(classicFinal));  // (the eyes it'll pick: its own)
            classicSeed = rng.next() | 1u;
            playPowerOn();
            wakeWhy = "first boot (pet_play_boot)";
            revealOneIn = std::max(oneIn, 1.f);
            feel.energy = 0.3f;  // new to the world: a little sleepy
            bootPick = true;
            return;
        }
        asleep = false;
        temp = -1;
        playSequence(kBoot, SEQ_N(kBoot));
        plan = &kBootPlan;
        revealOneIn = std::max(oneIn, 1.f);
        buzz(0.4f, 0.05f, kOrbBeat1);  // the heartbeats: lub-dub, and again, stronger
        buzz(0.4f, 0.05f, kOrbBeat2);
        buzz(0.6f, 0.06f, kOrbBeat3);
        buzz(0.6f, 0.06f, kOrbBeat4);
        bootStart = t;
        lastActivity = t;
        bootBurst[0] = bootBurst[1] = bootBurst[2] = false;
        revealOn = true;
        lookSwapped = true;  // it's already wearing its own look, hidden under the light
        for (Sparkle& sp : sparkles) sp.born = -100.f;
        feel.energy = 0.3f;  // new to the world: a little sleepy
    }

    // Every later power-on: the little Saturn (kPowerOn). The pixel faces have no Saturn of their own,
    // so they do the tired wake-up instead.
    void playPowerOn() {
        if (pixelStyle()) {
            asleep = true;
            wakeWhy = "power-on (pet_play_poweron)";
            activity();  // asleep + activity = the tired wake-up
            return;
        }
        asleep = false;
        wakeWhy = "power-on (pet_play_poweron)";
        temp = -1;
        playSequence(kPowerOn, SEQ_N(kPowerOn));
        plan = &kPowerPlan;
        revealOneIn = 1.f;
        bootStart = t;
        lastActivity = t;
        bootBurst[0] = bootBurst[1] = bootBurst[2] = false;
        revealOn = true;
        lookSwapped = true;  // it's already wearing its own look; the eyes aren't drawn until they land
        for (Sparkle& sp : sparkles) sp.born = -100.f;
        buzz(0.8f, 0.05f, kPwrPop);  // the pop
        feel.energy = std::min(feel.energy, 0.45f);  // just switched on: not quite with it yet
    }
    // The size of the blob each end of the ring gathers into (face units), from the eyes' own size.
    float powerOnBlobR() const {
        const float* p = P();
        return clampf(0.36f * 0.5f * std::sqrt(p[P_LAYOUT_WIDTH] * p[P_LAYOUT_HEIGHT]), 0.04f, 0.11f);
    }
    // The power-on's eyes, s seconds after the ring's ends have gathered: two round blobs in the eyes'
    // colour, starting where the ends were, fly to the eyes' places (overshooting a little) and grow
    // into the eyes' own shape, the pupils popping in as they land.
    void powerOnHalves(float s) {
        blob = Blob{};
        if (s >= kPwrLand) return;
        const float* p = P();
        const float R = 0.5f * std::sqrt(p[P_LAYOUT_WIDTH] * p[P_LAYOUT_HEIGHT]);
        blob.on = true;
        blob.merged = false;
        blob.x = kPwrRingR;  // where the ring's ends gathered
        blob.home = s >= 0.34f ? 1.f : easeOutBack(s / 0.34f);
        blob.k = 1.f - smooth01(0.1f, 0.38f, s);
        blob.r = lerpf(powerOnBlobR(), R, smooth01(0.f, 0.3f, s));
        blob.light = 0.f;  // no glow: the ring had already taken on the eyes' colour as it snapped
        blob.pupil = s < 0.22f ? 0.f : std::max(0.f, easeOutBack(std::min(1.f, (s - 0.22f) / 0.2f)));
        if (!bootBurst[1]) {
            bootBurst[1] = true;
            buzz(0.6f, 0.04f);  // they're off
        }
        if (s >= 0.3f && !bootBurst[2]) {
            bootBurst[2] = true;
            buzz(0.45f, 0.03f);  // ...and landed
        }
        seqExpr = XP_POP;
        seqSpeed = 6.f;
    }

    // New eyes with a reveal: the old eyes melt into a ball, it swirls, and splits again into the new ones,
    // landing on `values` (a full set of params). oneIn is the new look's rarity, as for playBoot.
    void playReveal(const float* values, float oneIn) {
        if (asleep) {  // waking up to new eyes
            asleep = false;
            lastActivity = t;
        }
        for (int i = 0; i < P_COUNT; i++) {
            val[i] = values[i];
            if (!isLookParam(i)) cur[i] = val[i];  // tuning applies now; the look waits for the landing
        }
        morphing = false;
        temp = -1;
        playSequence(kReveal, SEQ_N(kReveal));
        plan = &kRollPlan;
        revealOneIn = std::max(oneIn, 1.f);
        bootStart = t;
        bootBurst[0] = bootBurst[1] = bootBurst[2] = false;
        revealOn = true;
        lookSwapped = false;  // still wearing the old look until it's melted into the ball
        lastActivity = t;
    }

    // Switch to its own look (val) in one go. Called while the ball is lit up, so the jump can't be seen.
    void wearOwnLook() {
        lookSwapped = true;
        morphing = false;
        for (int i = 0; i < P_COUNT; i++)
            if (isLookParam(i)) cur[i] = val[i];
        fullDirty = true;
    }

    // A sparkle at `at` (face units). It takes whichever slot finishes soonest, so a big burst never fails,
    // it just cuts the oldest sparkles short.
    void spawnSparkle(V2 at, float size, float life, float delay = 0.f) {
        Sparkle* best = &sparkles[0];
        for (Sparkle& sp : sparkles)
            if (sp.born + sp.life < best->born + best->life) best = &sp;
        best->p = at;
        best->born = t + delay;
        best->life = life;
        best->size = size;
    }

    // n sparkles in a ring round the eyes, r0..r1 out, evenly spread with a little jitter.
    void sparkleBurst(float r0, float r1, int n, float size, float delay = 0.f) {
        const float a0 = rng.range(0.f, kTau);
        for (int i = 0; i < n; i++) {
            const float a = a0 + kTau * (float)i / (float)n + rng.range(-0.25f, 0.25f), r = rng.range(r0, r1);
            spawnSparkle(V2{std::cos(a) * r, P()[P_LAYOUT_Y] + std::sin(a) * r}, size * rng.range(0.8f, 1.25f),
                         rng.range(0.35f, 0.55f), delay);
        }
    }

    // The split, on its own clock s (the kSplit* times): the blob's size, place and shape at this moment.
    // R0 is the speck, R1 the whole ball, R2 a half just after the split, R the eyes' own size (all radii in
    // face units), and xs how far out the halves are when the thread snaps.
    void splitBlob(float s, float R0, float R1, float R2, float R, float xs) {
        blob.on = true;
        blob.merged = s < kSplitSnap;
        blob.k = 1.f;
        blob.light = 1.f;
        blob.pupil = 0.f;
        blob.home = 0.f;
        blob.x = 0.f;
        blob.sq = {1.f, 1.f};
        blob.axis = 0.f;
        blob.shiver = blob.strain = 0.f;
        if (s < kSplitGather) {  // the speck swells into the ball (overshooting a little)
            blob.r = lerpf(R0, R1, std::max(0.f, easeOutBack(s / kSplitGather)));
        } else if (s < kSplitDivide) {  // it gathers itself: squeezed tall a moment (anticipation)
            const float w = std::sin(kPi * (s - kSplitGather) / (kSplitDivide - kSplitGather));
            blob.r = R1;
            blob.sq = {1.f - 0.1f * w, 1.f + 0.12f * w};
        } else if (s < kSplitSnap) {  // divides: stretches, pinches in the middle, thins to a thread
            const float u = (s - kSplitDivide) / (kSplitSnap - kSplitDivide), w = std::sin(kPi * u);
            blob.r = lerpf(R1, R2, u * u * (3.f - 2.f * u));
            blob.x = xs * std::pow(u, 1.5f);
            blob.sq = {1.f + 0.07f * w, 1.f - 0.06f * w};
            blob.strain = smooth01(0.45f, 1.f, u);
            blob.shiver = 0.5f * blob.strain;
        } else {  // snap! the halves fly to their places, becoming eyes
            const float f = (s - kSplitSnap) / kSplitFly;
            blob.x = xs;
            blob.home = f >= 1.f ? 1.f : easeOutBack(f);
            blob.k = 1.f - smooth01(kSplitSnap + 0.07f, kSplitSnap + kSplitFly + 0.05f, s);
            blob.r = lerpf(R2, R, smooth01(kSplitSnap, kSplitSnap + kSplitFly, s));
            blob.light = 1.f - smooth01(kSplitSnap + 0.05f, kSplitFormed, s);  // the colour flows in
            blob.pupil = s < kSplitPupils ? 0.f : std::max(0.f, easeOutBack(std::min(1.f, (s - kSplitPupils) / 0.25f)));
        }
    }

    // The classic boot's halves, s seconds after the last strand snaps. Round and white, from where the
    // slime let go of them, they spring to the eyes' places (overshooting), jiggling, and take on the eyes'
    // own shape as the colour floods in and the pupils pop up.
    static float classicHome(float s) { return s >= 0.5f ? 1.f : easeOutBack(s / 0.5f); }
    void classicHalves(float s) {
        blob = Blob{};
        if (s >= kClassicFormed) return;
        const float* p = P();
        const float R = 0.5f * std::sqrt(p[P_LAYOUT_WIDTH] * p[P_LAYOUT_HEIGHT]), Rb = 0.5f * classicEdge();
        blob.on = true;
        blob.merged = false;
        blob.x = kGooApart * Rb;  // where the slime's halves were pulled to
        blob.home = classicHome(s);
        blob.k = 1.f - smooth01(0.1f, 0.55f, s);
        blob.r = lerpf(0.77f * Rb, R, smooth01(0.f, 0.45f, s));  // growing from the slime halves' size
        blob.light = 1.f - smooth01(0.12f, 0.65f, s);
        blob.pupil = s < 0.38f ? 0.f : std::max(0.f, easeOutBack(std::min(1.f, (s - 0.38f) / 0.22f)));
        const float j = 0.05f * std::exp(-6.f * s) * std::cos(20.f * s);  // a jiggle that dies away: they've just let go
        blob.sq = {1.f + j, 1.f - 0.8f * j};
        if (!bootBurst[1]) {  // snap!
            bootBurst[1] = true;
            buzz(1.f, 0.05f);
            for (int e = 0; e < 2; e++) jel[e].v += 0.7f;  // only a little: blob.sq does most of the recoil
            for (int i = 0; i < 5; i++)
                spawnSparkle(V2{rng.range(-0.08f, 0.08f), p[P_LAYOUT_Y] + rng.range(-0.2f, 0.2f)}, rng.range(0.05f, 0.08f),
                             rng.range(0.3f, 0.45f), 0.02f * (float)i);
        }
        if (s >= 0.42f && !bootBurst[2]) {  // landed: a twinkle all round
            bootBurst[2] = true;
            sparkleBurst(0.62f, 0.92f, 7, 0.09f);
        }
        seqExpr = XP_POP;
        seqSpeed = 6.f;
    }

    // The reveal, run every frame while it's on: the merge (new eyes only), the swirl, the split, and the
    // sparkles. It sets `blob`, which buildEye and mergeEyes draw.
    void revealStep(float dt) {
        const RevealPlan& rp = *plan;
        const float b = bt() - rp.intro;  // the activation (boot) comes first: see buildUi
        if (b < 0.f) {
            bootTuck = 0.f;
            blob = Blob{};
            if (plan != &kClassicPlan) {  // the classic boot's eyes arrive shut, as its sequence says
                seqExpr = XP_POP;
                seqSpeed = 12.f;
            }
            return;
        }
        bootTuck = 1.f;
        if (plan == &kClassicPlan) return classicHalves(b);
        if (plan == &kPowerPlan) return powerOnHalves(b);
        const float* p = P();
        const float rare = smooth01(30.f, 2000.f, revealOneIn);  // 0 common .. 1 very rare
        // Sizes come from the look it's wearing: for new eyes, the old look until the swirl, then the new one.
        const float R = 0.5f * std::sqrt(p[P_LAYOUT_WIDTH] * p[P_LAYOUT_HEIGHT]);  // the eyes' own size
        const float R2 = 0.66f * R, R1 = 1.35f * R2;  // a half, just split; the whole ball
        const float xs = std::min(1.25f * R2, 0.45f * p[P_LAYOUT_SPACING]);
        const float s = b - rp.merge - rp.swirl + rp.from;  // the split's clock
        if (b < rp.merge) {  // new eyes: a wind-up, they rush together, a neck catches them and pulls them into one
            const float u = b / rp.merge;
            constexpr float kMeet = 0.55f;  // from here they're near enough for the neck to reach across
            const float wind = std::sin(kPi * smooth01(0.f, 0.25f, u));  // the wind-up: pulled apart a hair first
            const float q = clampf((u - 0.15f) / (kMeet - 0.15f), 0.f, 1.f), m = clampf((u - kMeet) / (1.f - kMeet), 0.f, 1.f);
            blob = Blob{};
            blob.on = true;
            blob.merged = u >= kMeet;
            blob.home = (1.f + 0.07f * wind) * (1.f - q * q);  // gathering speed as they come
            blob.x = xs * (1.f - m) * (1.f - m);
            blob.k = smooth01(0.1f, 0.5f, u);
            blob.light = smooth01(0.2f, 0.6f, u);
            blob.pupil = 1.f - smooth01(0.f, 0.35f, u);
            blob.r = m > 0.f ? lerpf(R2, R1, m * m * (3.f - 2.f * m)) : lerpf(R, R2, q);
            blob.sq = {1.f - 0.08f * wind, 1.f + 0.08f * wind};
            if (u >= kMeet && !bootBurst[0]) {  // they touch
                bootBurst[0] = true;
                buzz(0.5f, 0.04f);
            }
            if (u > 0.93f && !bootBurst[2]) {  // they're one ball
                bootBurst[2] = true;
                buzz(0.7f, 0.05f);
                if (!pixelStyle()) bounce.v -= 1.2f;
            }
        } else if (b < rp.merge + rp.swirl) {  // the ball swirls while the new look settles in
            const float u = (b - rp.merge) / rp.swirl, w = std::sin(kPi * u);
            if (!lookSwapped) wearOwnLook();
            bootBurst[2] = false;  // freed for the landing's burst
            blob = Blob{};
            blob.on = blob.merged = true;
            blob.k = blob.light = 1.f;
            blob.pupil = 0.f;
            blob.home = 0.f;
            blob.r = R1;
            blob.sq = {1.f + 0.13f * w, 1.f - 0.11f * w};  // swirling: a squash whose axis goes round
            blob.axis = kTau * 1.4f * u * u;
            blob.shiver = 0.25f * w;
            blob.strain = 0.35f * w;
            if (rng.f01() < dt * 14.f) {  // motes of light circling
                const float a = rng.range(0.f, kTau), r = R1 * rng.range(1.2f, 1.6f);
                spawnSparkle(V2{std::cos(a) * r, p[P_LAYOUT_Y] + std::sin(a) * r}, rng.range(0.04f, 0.07f), 0.35f);
            }
        } else if (s < kSplitFormed) {
            splitBlob(s, kOrbEndR, R1, R2, R, xs);
            if (s >= kSplitSnap && !bootBurst[1]) {  // snap: it springs back from being pulled, sparkles fly
                bootBurst[1] = true;
                if (!pixelStyle()) {  // the pixel face has its own sound and motion for this (pixBuild)
                    buzz(1.f, 0.06f);
                    sound(SND_BOOP, 0.f, 0.6f);
                    for (int e = 0; e < 2; e++) jel[e].v += 3.2f;  // stretched long, each eye snaps back round and wobbles
                    bounce.v += 0.8f;
                }
                for (int i = 0; i < 4; i++)
                    spawnSparkle(V2{rng.range(-0.06f, 0.06f), p[P_LAYOUT_Y] + rng.range(-0.25f, 0.25f)},
                                 rng.range(0.05f, 0.08f), rng.range(0.3f, 0.45f), 0.03f * (float)i);
            }
            if (s >= kSplitSnap + 0.5f * kSplitFly && !bootBurst[2]) {  // landing: sparkles all round (more if rare)
                bootBurst[2] = true;
                buzz(0.6f, 0.04f);
                sparkleBurst(0.62f, 0.92f, 7 + (int)(5.f * rare), 0.1f + 0.05f * rare);
                if (rare > 0.5f) sparkleBurst(0.4f, 0.95f, 6, 0.1f, 0.35f);  // and again
            }
        } else {
            blob = Blob{};  // formed: they're eyes
        }
        // stray sparkles twinkle in the dark until it's formed
        if (b < rp.merge + rp.swirl + kSplitFormed - rp.from && rng.f01() < dt * (4.f + 6.f * rare)) {
            const float a = rng.range(0.f, kTau), r = rng.range(0.55f, 0.92f);
            spawnSparkle(V2{std::cos(a) * r, std::sin(a) * r}, rng.range(0.04f, 0.08f), rng.range(0.3f, 0.6f));
        }
        if (blob.on) {  // while it's a ball the face holds wide and still; after that the sequence takes over
            seqExpr = XP_POP;
            seqSpeed = 6.f;
        }
    }

    // Show the battery liquid for at least `seconds` more. If it was put away and has drained, it starts
    // from empty and pours in; if it's still draining from last time, it fills back up from where it is.
    void showBattery(float seconds) {
        if (t >= battUntil && battFill < 0.02f) {
            battLvl.reset(0.f);
            battFill = 0.f;
            for (Bubble& b : bubs) b.on = false;
            nextBubAt = t + 0.35;
        }
        battUntil = std::max(battUntil, t + seconds);
    }
    bool battSeq() const {
        return seq == kBattFull || seq == kBattOk || seq == kBattLow || seq == kBattEmpty || seq == kBattCharge ||
               seq == kBattFull2 || seq == kBattOk2 || seq == kBattLow2 || seq == kBattEmpty2 || seq == kBattCharge2;
    }
    // The full battery display (from the PWR button): the liquid for 6.6 s and, if he's free, a little
    // sequence of him looking at it and reacting. Pleased at 70% and up, fine from 35%, worried from 15%,
    // glum below that, and a charging one when plugged in.
    void showBatteryFor() {
        showBattery(6.6f);
        if (asleep || booting() || ringing || dancing || !autoMode) return;
        const bool charging = onPower() && hasBattery() && sn.battPct < 99.5f;
        const float pct = hasBattery() ? sn.battPct : 100.f;
        endSpell();
        // (two ways to feel about each level: whichever it didn't do last time, mostly)
        const bool alt = rng.f01() < 0.8f ? !battAltLast : battAltLast;
        battAltLast = alt;
        if (charging) alt ? playSequence(kBattCharge2, SEQ_N(kBattCharge2)) : playSequence(kBattCharge, SEQ_N(kBattCharge));
        else if (pct >= 70.f) alt ? playSequence(kBattFull2, SEQ_N(kBattFull2)) : playSequence(kBattFull, SEQ_N(kBattFull));
        else if (pct >= 35.f) alt ? playSequence(kBattOk2, SEQ_N(kBattOk2)) : playSequence(kBattOk, SEQ_N(kBattOk));
        else if (pct >= 15.f) alt ? playSequence(kBattLow2, SEQ_N(kBattLow2)) : playSequence(kBattLow, SEQ_N(kBattLow));
        else alt ? playSequence(kBattEmpty2, SEQ_N(kBattEmpty2)) : playSequence(kBattEmpty, SEQ_N(kBattEmpty));
    }
    // Put the battery away now, cutting short his reaction to it if that's still playing.
    void putBatteryAway() {
        battUntil = std::min(battUntil, t);
        if (battSeq()) {
            endSeq();
            wantBlink = true;
        }
    }

    // A quick push to the three feelings (each kept in 0..1); updateFeel then drifts them back.
    void nudge(float dJoy, float dEnergy, float dFocus) {
        feel.joy = clampf(feel.joy + dJoy, 0.f, 1.f);
        feel.energy = clampf(feel.energy + dEnergy, 0.f, 1.f);
        feel.focus = clampf(feel.focus + dFocus, 0.f, 1.f);
    }

    // The three feelings (joy, energy, focus) drift toward targets. Each target is a resting level with a
    // slow wander on top (periods of a minute or two), lowered by a flat battery, sulking or moping, raised
    // by being plugged in and by trust; energy also falls as it gets drowsy and late. How fast they follow:
    // joy 25 s, energy 30 s (6 s asleep), focus 4 s. Bigger numbers make moods slower to change.
    void updateFeel(float dt, float idle, bool attending) {
        const float* ph = feelPh;
        // where each feeling settles: a slow wander around a resting level
        const float joyTo = 0.55f + 0.12f * std::sin(kTau * 0.011f * tw + ph[0]) + 0.06f * std::sin(kTau * 0.029f * tw + ph[1]);
        const float energyTo = (asleep ? 0.05f : 0.68f - 0.35f * smooth01(20.f, drowsyAt(), idle) - 0.5f * nightK()) +
                               0.1f * std::sin(kTau * 0.009f * tw + ph[2]) + 0.05f * std::sin(kTau * 0.023f * tw + ph[3]);
        const float focusTo = (attending || sn.down ? 0.8f : 0.4f + 0.3f * waitW) + 0.12f * std::sin(kTau * 0.017f * tw + ph[4]) +
                              0.06f * std::sin(kTau * 0.041f * tw + ph[5]);
        const float low = batteryLow();
        const bool fed = hasBattery() && sn.plugged;
        const float joyAim = joyTo + (fed ? 0.12f : 0.f) - 0.1f * low - 0.15f * grudgeW - 0.15f * mopeyW +
                             0.08f * smooth01(0.5f, 0.9f, trust());
        const float energyAim = energyTo - 0.5f * low + (fed ? 0.08f : 0.f);
        feel.joy += (clampf(joyAim, 0.f, 1.f) - feel.joy) * (1.f - std::exp(-dt / 25.f));
        feel.energy += (clampf(energyAim, 0.f, 1.f) - feel.energy) * (1.f - std::exp(-dt / (asleep ? 6.f : 30.f)));
        feel.focus += (clampf(focusTo, 0.f, 1.f) - feel.focus) * (1.f - std::exp(-dt / 4.f));
    }

    // A new showing of an expression: pick one of its face variants (not the one it had last time; the
    // resting face is the plain one 40% of the time) and, unless keepSide, which way round it goes.
    // Sequences mirror their own way, so this only flips moods. A hint (hintVar, hintFlip) overrides both.
    void chooseFace(bool keepSide) {
        const int n = customOnlyMine(shown) ? 1 : variantCount(shown);
        int v = 0;
        if (hintVar >= 0) {
            v = std::min(hintVar, n - 1);
        } else if (n > 1 && !(shown == PET_EXPR_NEUTRAL && rng.f01() < 0.4f)) {
            v = std::min((int)(rng.f01() * (float)(n - 1)), n - 2);
            if (v >= lastVar[shown]) v++;
        }
        hintVar = -1;
        lastVar[shown] = (uint8_t)v;
        shownVar = v;
        if (!keepSide) shownFlip = hintFlip >= 0 ? hintFlip > 0 : (shown < PET_EXPR_COUNT && rng.f01() < 0.5f);
        hintFlip = -1;
        buildVariant(shown, v, shownEx);
        if (shownEx.pupilShape != facePupil) {  // a face with its own pupils: they pop into the new shape
            facePupilPrev = facePupil;
            facePupil = shownEx.pupilShape;
            faceSwapAt = t;
        }
        varSince = t;
        varRefresh = faceBeat(shown);
    }
    // A held feeling is acted as a run of its faces, not one face held: how long each lasts. Big, quick
    // feelings change often (scared: wide, shut tight, peeking, wincing...); low, slow ones rarely.
    float faceBeat(int e) {
        switch (e) {
            case PET_EXPR_SCARED: case PET_EXPR_ANXIOUS: case PET_EXPR_EXCITED: case PET_EXPR_LAUGHING:
            case PET_EXPR_SURPRISED: case PET_EXPR_JOY: case PET_EXPR_ANGRY:
                return rng.range(3.f, 5.f);
            case PET_EXPR_SAD: case PET_EXPR_SLEEPY: case PET_EXPR_BORED: case PET_EXPR_POUTY: case XP_DROOP:
                return rng.range(9.f, 15.f);
            case PET_EXPR_ASLEEP: return rng.range(25.f, 50.f);
            default: return rng.range(6.f, 10.f);
        }
    }

    void startPerf() {
        const Perf* pf = perfPending == shown ? perfNext : nullptr;
        perfPending = -1;
        if (!pf) return;
        perf = pf;
        perfExpr = shown;
        {  // the shared arrivals take the speed asked for (a slow crack of the eyes, a lightning startle)
            const float sp = std::max(0.1f, seq ? seqSpeed : gExpr[shown].speed);
            perfScale = pf->expr >= 0 ? 1.f : clampf(1.f / std::sqrt(sp), 0.6f, 2.2f);
        }
        perfT0 = t;
        perfKi = 0;
        perfSide = shownFlip ? -1.f : 1.f;  // (the way this showing of the face leans: its side-looks go with it)
        perfSecond = rng.f01() < 0.5f ? 0 : 1;
        // the pose jumps to the new face; what was showing becomes the take's `from`, faded out by the keys
        for (int e = 0; e < 2; e++)
            for (int c = 0; c < POSE_N; c++) {
                if (c == SHIVER) continue;
                if (c == CHEV && t < chevHoldUntil) {  // (the chevrons are swapped under the blink, not acted)
                    perfFrom[e][c] = 0.f;
                    continue;
                }
                perfFrom[e][c] = pose[e][c].y + perfOff[e][c] - poseTgt[e][c];
                pose[e][c].y = poseGoal[e][c] = poseTgt[e][c];
                pose[e][c].v = 0.f;
            }
        perfStep();
    }
    // stop the take; `keep`: fold where it had got to into the pose, so nothing jumps
    void endPerf(bool keep) {
        if (keep)
            for (int e = 0; e < 2; e++)
                for (int c = 0; c < POSE_N; c++) {
                    pose[e][c].y += perfOff[e][c];
                    poseGoal[e][c] += perfOff[e][c];
                }
        perf = nullptr;
        for (auto& o : perfOff) std::fill(o, o + POSE_N, 0.f);
    }
    float perfVal(const PerfKey& k, int c, int e) const {
        const int eA = perfSide > 0.f ? 1 : 0;  // (the eye on the side it tips to)
        float v = 0.f;
        for (const PerfCh& q : k.c) {
            if (q.ch != c) continue;
            if (q.eye == PF_BOTH || (q.eye == PF_A) == (e == eA)) v += q.v;
        }
        if (c == ROLL || c == HEAD_X || c == LOOK_X) v *= perfSide;
        return v;
    }
    void perfStep(float dt = -1.f) {  // (dt < 0: set it outright, as a take starts)
        if (!perf) return;
        if ((seq && perf->expr >= 0) || classicOn || asleep || shown != perfExpr) {
            endPerf(true);
            return;
        }
        const float tt = (float)(t - perfT0) / perfScale;
        while (perfKi < perf->n && tt >= perf->k[perfKi].at) {  // the take's accents
            const PerfKey& k = perf->k[perfKi++];
            if (k.ev == PV_BLINK) startBlink(k.ea, k.eb);
            else if (k.ev == PV_KICK) {
                head[0].v += perfSide * k.ea;
                head[1].v += k.eb;
            }
        }
        if (tt >= perf->k[perf->n - 1].at + perf->lag) {
            endPerf(true);  // (whatever it ended on is handed to the springs, which ease it home: never a snap)
            return;
        }
        for (int e = 0; e < 2; e++) {
            const float te = tt - (e == perfSecond ? perf->lag : 0.f);  // (one eye a beat behind)
            int i = 1;
            while (i < perf->n - 1 && te >= perf->k[i].at) i++;
            const PerfKey& a = perf->k[i - 1];
            const PerfKey& b = perf->k[i];
            const float u = perfEase(b.ease, clampf((te - a.at) / std::max(b.at - a.at, 1e-3f), 0.f, 1.f));
            const float fromW = te <= 0.f ? 1.f : lerpf(a.from, b.from, u);
            // (followed over a few frames rather than taken outright, so a take's sharpest accent is still quick
            // but never a one-frame jump: on the little screen those read as a flicker)
            const float k = dt < 0.f ? 1.f : 1.f - std::exp(-dt / 0.05f);
            for (int c = 0; c < POSE_N; c++) {
                if (c == SHIVER) continue;
                const float want = fromW * perfFrom[e][c] + lerpf(perfVal(a, c, e), perfVal(b, c, e), u);
                perfOff[e][c] += (want - perfOff[e][c]) * k;
            }
        }
    }

    // How strongly the shown face is showing right now, for eye e: 1 = the face as designed. (See arcExpr.)
    float feelArc(int e) {
        if (shown != arcExpr || shownVar != arcVar) {
            arcExpr = shown;
            arcVar = shownVar;
            if (shown != PET_EXPR_NEUTRAL) arcSince = t;  // (a new face; a new look of the same face keeps its arc going)
        }
        if (shown == PET_EXPR_NEUTRAL || asleep || classicOn) return 1.f;
        const float held = (float)(t - arcSince);
        const float ph = e ? 0.75f : 0.f;
        if (seq) return 1.f;  // (a little story keeps its own timing)
        float over = 0.1f, keep = 0.88f, drift = 0.f, driftT = 4.f, tremble = 0.f;
        switch (gExpr[shown].pub) {
            case PET_EXPR_SURPRISED: over = 0.2f, keep = 0.8f; break;      // a jolt wide, then it comes down
            case PET_EXPR_SCARED: over = 0.14f, keep = 0.96f, tremble = 0.04f; break;
            case PET_EXPR_ANGRY: over = 0.08f, keep = 0.9f, drift = 0.06f, driftT = 5.f; break;   // simmering
            case PET_EXPR_ANNOYED: over = 0.05f, keep = 0.9f, drift = 0.1f, driftT = 5.f; break;
            case PET_EXPR_SAD: case PET_EXPR_POUTY: over = 0.03f, keep = 0.84f, drift = 0.2f, driftT = 6.f; break;  // sinking
            case PET_EXPR_CURIOUS: over = 0.06f, keep = 0.84f, drift = 0.18f, driftT = 4.f; break;  // more and more interested
            case PET_EXPR_SUSPICIOUS: over = 0.04f, keep = 0.9f, drift = 0.12f, driftT = 4.f; break;
            case PET_EXPR_SLEEPY: case PET_EXPR_BORED: over = 0.f, keep = 0.9f, drift = 0.14f, driftT = 8.f; break;  // heavier
            case PET_EXPR_HAPPY: case PET_EXPR_JOY: case PET_EXPR_LAUGHING: case PET_EXPR_EXCITED: case PET_EXPR_LOVE:
                over = 0.14f, keep = 0.86f; break;
            case PET_EXPR_DIZZY: return 1.f;
            default: break;
        }
        if (perf) over = 0.f;  // (an acted face does its own arrival)
        const float burst = over * smooth01(0.f, 0.14f, held) * smooth01(0.7f, 0.22f, held);
        const float settle = lerpf(1.f, keep, smooth01(0.35f, 1.4f, held));
        const float sink = drift * smooth01(0.8f, 0.8f + driftT, held);
        const float shake = tremble * std::sin(kTau * 4.3f * tw + 2.f * ph) * smooth01(0.2f, 0.6f, held);
        return std::max(0.4f, (1.f + burst) * settle + sink + shake + surge.y * (e ? 0.85f : 1.f));
    }

    void updatePoseTargets() {
        const Expr& ex = shownEx;
        const Expr& nz = gExpr[PET_EXPR_NEUTRAL];
        const bool flip = poseFlip();
        for (int e = 0; e < 2; e++) {
            const float* tg = (e == 1) != flip ? ex.r : ex.l;
            const float* nt = e == 1 ? nz.r : nz.l;
            const float arc = feelArc(e), lidArc = 1.f + 0.5f * (arc - 1.f);  // (lids follow half as much)
            for (int c = 0; c < POSE_N; c++) {
                float v = tg[c];
                if (flip && (c == ROLL || c == HEAD_X || c == LOOK_X)) v = -v;
                const bool scalable = c != LID_T && c != LID_B && c != SHIVER && c != CHEV;
                const bool size = c == SCALE_X || c == SCALE_Y;  // (the arc moves the face's shape, never swells the eyes)
                if (scalable) v = nt[c] + (v - nt[c]) * vInt * (size ? 1.f : arc);
                else if (c != SHIVER && v < 0.95f) v = nt[c] + (v - nt[c]) * lidArc;  // (shut is shut: > < and closed arcs stay closed)
                if (c == FLAT_T || c == FLAT_B || c == FLAT_IN) v = clampf(v, 0.f, 1.f);
                poseTgt[e][c] = v;
            }
            poseTgt[e][SCALE_Y] *= 1.f + vAsym[e];
            poseTgt[e][OFF_Y] += vAsymY[e];
            poseTgt[e][TILT] += vAsymT[e];
        }
        // Lids follow the gaze, like real eyes: looking down the upper lids drop,
        // looking up the eyes open a little wider.
        {
            const float gyAvg = 0.5f * (gaze[0][1].y + gaze[1][1].y);
            const float gy = clampf(head[1].y + 0.6f * (gyAvg - head[1].y), -1.f, 1.f);
            for (int e = 0; e < 2; e++) {
                float* pt = poseTgt[e];
                if (asleep || pt[LID_T] > 0.6f || pt[LID_B] > 0.6f || pt[FLAT_B] > 0.5f) continue;  // closed or smiling: smiles stay domes
                if (gy < 0.f) {
                    pt[LID_T] += 0.2f * -gy * (1.f - pt[LID_T]);
                    pt[FLAT_T] = std::min(1.f, pt[FLAT_T] + 0.22f * -gy);
                } else {
                    pt[SCALE_Y] *= 1.f + 0.06f * gy;
                    pt[FLAT_T] = std::max(0.f, pt[FLAT_T] - 0.3f * gy);
                }
            }
        }
        if (dreamK > 0.01f)  // dreaming: a smile in its sleep (closed happy arcs), or a bad dream (scrunched, a shiver)
            for (int e = 0; e < 2; e++) {
                float* pt = poseTgt[e];
                if (remKind == 1) {  // a happy dream: the arch forms first, then the top lid lets go, so they never look open
                    pt[LID_B] = std::max(pt[LID_B], smooth01(0.f, 0.6f, dreamK));
                    pt[LID_T] = lerpf(pt[LID_T], 0.f, smooth01(0.75f, 1.f, dreamK));
                } else {
                    pt[SCALE_X] *= 1.f - 0.1f * dreamK;
                    pt[TILT] += 14.f * dreamK;
                    pt[SHIVER] = std::max(pt[SHIVER], 0.25f * dreamK);
                }
            }
        if (peekK > 0.01f)  // it perks up, eyes open and round, just before they melt into digits
            for (int e = 0; e < 2; e++) {
                float* pt = poseTgt[e];
                pt[SCALE_Y] *= 1.f + 0.08f * peekK;
                pt[SCALE_X] *= 1.f + 0.06f * peekK;
                pt[FLAT_T] *= 1.f - peekK;
                pt[FLAT_B] *= 1.f - peekK;
                pt[LID_T] *= 1.f - peekK;
                pt[LID_B] *= 1.f - peekK;
            }
        if (autoMode && seq && bit >= 0) moodFace(false);  // in a little story its mood still shows through
        if (!autoMode || seq || shown != PET_EXPR_NEUTRAL) {
            clampLids();
            return;
        }
        if (glanceW > 0.01f && glanceMood != GL_PLAIN) {  // what it makes of what it's looking at
            // the face for each reaction (in GL_ order) and how much of it
            static const int kPose[6] = {PET_EXPR_NEUTRAL, PET_EXPR_CURIOUS, XP_PEER, PET_EXPR_HAPPY, PET_EXPR_BORED, XP_DREAMY};
            static const float kAmt[6] = {0.f, 0.65f, 0.6f, 0.5f, 0.55f, 0.7f};
            const Expr& gx = gExpr[kPose[glanceMood]];
            const float w = glanceW * kAmt[glanceMood] * (1.f - chillW) * (1.f - 0.7f * plainW);  // (chilling: a plain face)
            for (int e = 0; e < 2; e++) {
                // a curious look puts its bigger eye on the side it's looking at
                const bool swap = glanceMood == GL_CURIOUS && glanceSide < 0.f;
                const float* gp = (e == 1) != swap ? gx.r : gx.l;
                const float* nt = e == 1 ? nz.r : nz.l;
                for (int c = 0; c < POSE_N; c++)
                    if (c != SHIVER && c != ROLL && c != HEAD_X && c != LOOK_X) poseTgt[e][c] += w * (gp[c] - nt[c]);
            }
        }
        // The resting face leans a little toward how it feels. Each entry is a face and how strongly it
        // shows; these are the numbers to change to make a feeling show more or less.
        struct W {
            int id;
            float w;
        } blend[] = {
            {PET_EXPR_HAPPY, 0.45f * smooth01(0.6f, 0.95f, feel.joy)},
            {PET_EXPR_ANNOYED, 0.4f * smooth01(0.35f, 0.05f, feel.joy)},
            {PET_EXPR_SLEEPY, 0.55f * smooth01(0.45f, 0.08f, feel.energy)},
            {XP_POP, 0.35f * smooth01(0.78f, 1.f, feel.energy) * (1.f - relaxW)},
            {XP_RELAXED, 0.75f * relaxW},
            {PET_EXPR_CURIOUS, 0.3f * smooth01(0.65f, 0.95f, feel.focus)},
            {PET_EXPR_ANNOYED, 0.35f * grudgeW},                             // sulking
            {PET_EXPR_SUSPICIOUS, 0.25f * smooth01(0.35f, 0.12f, trust())},  // not sure about you yet
            {PET_EXPR_SAD, 0.3f * mopeyW},                                   // you didn't come
        };
        float total = 0.f;
        for (const W& b : blend) total += b.w;
        float moodShow = 0.f;
        for (float w : moodW) moodShow += w;
        const float k = (total > 0.8f ? 0.8f / total : 1.f) * (1.f - chillW);  // capped at 0.8 in all; chilling fades it to a plain face
        const float makeWay = 1.f - 0.75f * std::min(moodShow, 1.f);  // the mood face says most of it, but tiredness still shows
        for (const W& b : blend) {
            if (b.w <= 0.f) continue;
            const Expr& bx = gExpr[b.id];
            for (int e = 0; e < 2; e++) {
                const float* bt = e == 1 ? bx.r : bx.l;
                const float* nt = e == 1 ? nz.r : nz.l;
                // (tiredness shows through his mood, and through a chill too: resting tired is heavy-lidded)
                const float kk = b.id == PET_EXPR_SLEEPY ? (total > 0.8f ? 0.8f / total : 1.f) : k;
                const float bw = b.w * kk * (b.id == PET_EXPR_SLEEPY || b.id == XP_POP ? 1.f : makeWay) *
                                 (1.f - (b.id == PET_EXPR_SLEEPY ? 0.6f : 0.85f) * plainW);  // (a plain spell: plain; tired a little)
                for (int c = 0; c < POSE_N; c++)
                    if (c != SHIVER) poseTgt[e][c] += bw * (bt[c] - nt[c]);
            }
        }
        moodFace(true);
    }

    // Its mood of the moment on its face. At rest that's the mood's own resting face (kMoodLook,
    // cross-fading as the mood drifts, mirrored its own way), plus now and then a beat face that comes and
    // goes (beatStep). In a little story it shows through: fully in the story's calm moments, as a tint in
    // its big faces, and the story keeps control of where it looks.
    void moodFace(bool resting) {
        const Expr& nz = gExpr[PET_EXPR_NEUTRAL];
        const float gazeK = resting ? 1.f - chillW : 0.25f;  // chilling: eyes ahead; in a story, the story mostly picks the gaze
        auto addPose = [&](int id, float w) {
            if (w <= 0.001f) return;
            const Expr& bx = gExpr[id];
            const bool fl = moodSide < 0.f;
            for (int e = 0; e < 2; e++) {
                const float* bt = (e == 1) != fl ? bx.r : bx.l;
                const float* nt = e == 1 ? nz.r : nz.l;
                for (int c = 0; c < POSE_N; c++) {
                    if (c == SHIVER) continue;
                    float d = bt[c] - nt[c];
                    if (fl && (c == ROLL || c == HEAD_X || c == LOOK_X)) d = -d;
                    if (c == LOOK_X || c == LOOK_Y || c == HEAD_X || c == HEAD_Y) d *= gazeK;
                    poseTgt[e][c] += w * d;
                }
            }
        };
        const float mk = (resting ? 1.f - 0.4f * chillW : (seqExpr == PET_EXPR_NEUTRAL ? 0.9f : 0.35f)) * (1.f - plainW);
        for (int m = 0; m < IM_COUNT; m++) {
            if (moodW[m] < 0.01f) continue;
            addPose(kMoodLook[m].pose, kMoodLook[m].amt * moodW[m] * mk);
            addPose(kMoodLook[m].pose2, kMoodLook[m].amt2 * moodW[m] * mk);
        }
        if (resting && beatPose >= 0) {
            const float s = (float)(t - beatT0) / beatDur;
            if (s >= 1.f) beatPose = -1;
            else if (s > 0.f) addPose(beatPose, beatAmt * std::sin(kPi * s) * (1.f - 0.8f * plainW));
        }
        customTargets();
        clampLids();
    }
    void clampLids() {  // blends stack up, so keep the lids and flats in 0..1
        for (int e = 0; e < 2; e++)
            for (int c : {LID_T, LID_B, FLAT_T, FLAT_B, CHEV, FLAT_IN}) poseTgt[e][c] = clampf(poseTgt[e][c], 0.f, 1.f);
    }

    // How likely idle bit i is to be picked right now (cur: pers.curious). While relaxing, only the calm
    // ones really get a look in.
    float bitWeight(int i, float cur) const {
        float w = (kBits[i].weight + kBits[i].curious * cur) * bitAffinity(kBits[i].affinity) *
                  (kBits[i].calm ? 1.f : 1.f - 0.85f * relaxW);
        if (kBits[i].silly) w *= lerpf(0.3f, 3.f, playfulness());  // a playful one is sillier
        if (cust && i < cust->nBuiltinIdle) w *= cust->builtinIdle[i];  // (the owner's say)
        if (i == kBitSlowBlinkIdx) w *= lerpf(0.4f, 2.4f, trust());   // the trusting cat blink
        if (i == kBitEyeRollIdx) w *= 1.f + 2.f * grudgeW;
        if (i == kBitSighIdx) w *= 1.f + 2.f * mopeyW;
        if (i == kBitStargazeIdx) w *= smooth01(0.2f, 0.7f, nightK()) * 1.6f;  // (only of an evening)
        if (kBits[i].moods) w *= (kBits[i].moods & moodBit(imood)) ? 2.6f : 0.3f;  // what suits its mood
        if (kBits[i].alone > 0.f && aloneNow < kBits[i].alone) w = 0.f;
        for (int8_t r : recentBits)
            if (r == i) w *= 0.25f;  // done that lately
        return w;
    }

    // How much its feelings favour a bit with this affinity.
    float bitAffinity(int a) const {
        switch (a) {
            case AFF_FOCUS: return 0.6f + 0.8f * feel.focus;
            case AFF_JOY: return 0.4f + 1.4f * feel.joy;
            case AFF_TIRED: return 0.5f + 1.5f * (1.f - feel.energy);
            case AFF_GRUMPY: return 0.3f + 2.f * (1.f - feel.joy);
            default: return 1.f;
        }
    }

    // Play idle bit i (one of kBits' little stories), mirrored at random, and maybe line up a follow-up.
    // autoStart: it started by itself, so moving or touching it can cut it short.
    void playBit(int i, bool autoStart) {
        cutBlink();  // if it's mid-blink, the eyes open first
        playSequence(kBits[i].keys, kBits[i].n);
        bit = lastBit = i;
        bitAuto = autoStart;
        bitKeepsMood = false;
        for (const char* k : kMoodKeepers) bitKeepsMood = bitKeepsMood || std::strcmp(k, kBits[i].name) == 0;
        seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
        seqMirrors = true;
        if (i == kBitAhemIdx) ahemAt = t;
        for (int k = 3; k > 0; k--) recentBits[k] = recentBits[k - 1];
        recentBits[0] = (int8_t)i;
        chainNext = kBits[i].next && rng.f01() < kBits[i].nextChance ? findBit(kBits[i].next) : -1;
        if (chainNext < 0)  // (else, now and then, a check on you after it)
            for (const BitAfter& a : kBitAfter)
                if (std::strcmp(a.from, kBits[i].name) == 0 && rng.f01() < a.chance * lerpf(0.7f, 1.3f, mem.temper.sociable))
                    chainNext = a.to;
    }

    // Every so often, when nobody is playing with it, it does a little something: whatever suits its
    // mood, sometimes one straight after another; a new mood comes in with one of its own; and while
    // you're right there it now and then does one for you.
    void maybeStartBit(float idle, bool attending) {
        const float* p = P();
        const float k = p[P_PERS_IDLE] / 0.6f;  // pers.idle, so the default (0.6) is 1; higher means more bits
        if (k <= 0.f) {
            nextBit = t + 2.f;
            return;
        }
        const bool free = !asleep && !seq && temp < 0 && mood == PET_EXPR_NEUTRAL && idle > 2.f &&
                          idle < drowsyAt() - 6.f && !sn.down && !sn.tiltOn && t >= battUntil && battUi.y < 0.05f &&
                          nMoment == 0 && dizzy < 0.05f && t >= crossUntil && t >= glanceUntil && glanceSteps == 0 &&
                          t - shownSince > (chainBit >= 0 ? 0.25f : 1.5f) && !chill && !chillWant && chillW < 0.3f && !dancing && !classicOn;
        if (!free) {
            nextBit = t + rng.range(0.6f, 1.5f);
            return;
        }
        if (std::max(blink[0], blink[1]) > 0.02f) return;  // mid-blink: wait till its eyes are open
        int pick = -1;
        bool chained = false;
        if (!attending && moodTurn >= 0) {
            pick = moodTurn;
            moodTurn = -1;
        } else if (chainBit >= 0 && (!attending || kBits[chainBit].audience)) {  // (a check on you, even more so)
            pick = chainBit;
            chained = true;
        } else {
            if (attending && rng.f01() < 0.6f) {  // one for you: only now and then
                nextBit = t + rng.range(3.f, 7.f);
                return;
            }
            const float cur = p[P_PERS_CURIOUS];
            float total = 0.f;
            for (int i = 0; i < kBitCount; i++)
                if (i != lastBit && (!attending || kBits[i].audience)) total += bitWeight(i, cur);
            float own = 0.f;  // the owner's own idles (pet_custom.h)
            for (int i = 0; cust && i < cust->nIdles; i++) own += customIdleWeight(i, attending);
            if (own > 0.f && rng.f01() * (total + own) >= total) {
                float r = rng.f01() * own;
                for (int i = 0; i < cust->nIdles; i++) {
                    r -= customIdleWeight(i, attending);
                    if (r <= 0.f) {
                        const float len = cust->clips[cust->idles[i].clip].length;
                        customPlay(cust->idles[i].clip);
                        bit = -1;
                        nextBit = t + len + rng.range(2.f, 6.f) / std::max(0.3f, k) * (attending ? 2.f : 1.f);
                        return;
                    }
                }
            }
            if (total <= 0.f) {
                nextBit = t + 2.f;
                return;
            }
            float r = rng.f01() * total;
            for (int i = 0; i < kBitCount && pick < 0; i++) {
                if (i == lastBit || (attending && !kBits[i].audience)) continue;
                r -= bitWeight(i, cur);
                if (r <= 0.f) pick = i;
            }
            if (pick < 0) return;
        }
        chainBit = -1;
        playBit(pick, !attending);  // one done for you isn't cut short when you move
        // The gap to the next: 2-6 s after this one ends, stretched when relaxed, with you there or with a
        // low pers.idle, shortened when it's playful.
        const float len = kBits[pick].keys[kBits[pick].n - 1].at;
        nextBit = t + len + (chained ? rng.range(0.3f, 0.8f) : 0.f) +
                  rng.range(2.f, 6.f) / std::max(0.3f, k) * (1.f + relaxW) * lerpf(1.3f, 0.75f, playfulness()) *
                      (attending ? 2.f : 1.f) * (plainOn ? 2.2f : 1.f);  // (a plain spell is a quieter stretch)
    }

    // ------------------------------------------------------------ its mood of the moment
    // Left alone a while it drifts from one mood to the next (every minute or so), tipped by how it feels,
    // how it's been treated lately, the time of day, its personality, and how long it's been left alone.
    float aloneK(float idle) const { return smooth01(0.2f, 0.85f, idle / std::max(30.f, drowsyAt())); }

    // A weighted pick of the next idle mood. Each weight is a base amount scaled by the things that suit
    // it; change these to make a mood come up more or less often.
    int pickMood(float idle) {
        const float j = feel.joy, en = feel.energy, fo = feel.focus, pl = playfulness(), cu = P()[P_PERS_CURIOUS];
        const float tr = trust(), nk = nightK(), al = aloneK(idle);
        float w[IM_COUNT];
        w[IM_CHEERFUL] = (0.5f + 1.6f * j) * (0.6f + 0.6f * en) * (1.f - 0.6f * al);
        w[IM_PLAYFUL] = (0.2f + 1.6f * pl) * (0.3f + en) * (1.f + 1.5f * tipPlay) * (1.f - 0.7f * al) * (1.f - 0.7f * nk);
        w[IM_CURIOUS] = (0.3f + 1.4f * cu) * (0.6f + 0.8f * fo) * (1.f - 0.4f * al) * (1.f + 1.5f * std::min(tipCurious, 1.f));
        w[IM_CONTENT] = (0.3f + 1.2f * tr * j) * (1.f + 2.f * tipPet);
        w[IM_DREAMY] = (0.25f + 0.8f * (1.f - fo)) * (1.f + 1.5f * nk) * (0.7f + 0.6f * al);
        w[IM_BORED] = (0.06f + 1.8f * al) * (1.f - 0.4f * j);
        w[IM_SLEEPY] = (stayUp() ? 0.f : 0.04f + 1.8f * (1.f - en) * (1.f - en)) * (1.f + 1.5f * nk);
        w[IM_GRUMPY] = (0.05f + 0.5f * (1.f - j)) * (1.f + 3.f * grudgeW + 2.5f * tipShake);
        w[IM_LONELY] = 0.f;  // only while it's waiting for you (moodStep)
        w[imood] *= 0.12f;   // usually a change, not more of the same
        float total = 0.f;
        for (float x : w) total += x;
        float r = rng.f01() * total;
        for (int m = 0; m < IM_COUNT; m++) {
            r -= w[m];
            if (r <= 0.f) return m;
        }
        return IM_CHEERFUL;
    }

    // Switch to idle mood m for 25-65 s (30% longer for content and dreamy). With turn, it opens with the
    // mood's own little story (kMoodTurn) as soon as it's free.
    void setIdleMood(int m, bool turn) {
        if (m < 0 || m >= IM_COUNT || m == imood) return;
        imood = m;
        moodSide = rng.f01() < 0.5f ? -1.f : 1.f;
        imoodNext = t + rng.range(60.f, 150.f) * (m == IM_CONTENT || m == IM_DREAMY ? 1.3f : 1.f);  // (held a while: between his stories he's back to it)
        moodTurn = turn ? findBit(kMoodTurn[m]) : -1;
        moodTurnUntil = t + 10.0;  // if it can't get to that story within 10 s, it lets it go
        if (turn) nextBit = std::min(nextBit, t + 0.5);
    }

    // Recent goings-on tip its next mood, and bring the next change of mood forward to 6-12 s from now.
    void tipMood(float play, float pet, float shake) {
        tipPlay += play;
        tipPet += pet;
        tipShake += shake;
        imoodNext = std::min(imoodNext, t + (double)rng.range(6.f, 12.f));
    }

    void moodStep(float dt, float idle) {
        aloneNow = aloneK(idle);
        // the tips fade over a couple of minutes; the mood's face fades in and out over 2.5 s (below)
        const float decay = 1.f - std::exp(-dt / 120.f);
        tipPlay -= tipPlay * decay;
        tipPet -= tipPet * decay;
        tipShake -= tipShake * decay;
        tipCurious -= tipCurious * decay;
        if (imoodForced >= 0) {
            if (imood != imoodForced) setIdleMood(imoodForced, true);
            imoodNext = t + 60.0;
        } else if (!asleep && autoMode) {
            if (std::max(waitW, mopeyW) > 0.6f) {
                if (imood != IM_LONELY) setIdleMood(IM_LONELY, true);
            } else if (t >= imoodNext && !seq) {
                setIdleMood(pickMood(idle), true);
            }
        }
        if (t >= moodTurnUntil) moodTurn = -1;
        const float show = autoMode && !asleep ? 1.f : 0.f;
        for (int m = 0; m < IM_COUNT; m++)
            moodW[m] += ((m == imood ? show : 0.f) - moodW[m]) * (1.f - std::exp(-dt / 2.5f));
    }

    // In between its little stories, every few seconds a little something that's just its mood: a hop,
    // a brow going up, a slow blink, a slump, a narrow look... (never while it's chilling)
    void beatStep(bool attending) { calmKicks([&] { beatStepRaw(attending); }, nextBeat, false); }
    void beatStepRaw(bool attending) {
        if (!autoMode || asleep || seq || temp >= 0 || shown != PET_EXPR_NEUTRAL || sn.down || peek != PEEK_NONE ||
            listening || dancing || classicOn || chillW > 0.5f || dizzy > 0.05f || t - shownSince < 1.f) {
            nextBeat = std::max(nextBeat, t + 1.0);
            return;
        }
        if (t < nextBeat) return;
        const MoodLook& ml = kMoodLook[imood];
        const float k = P()[P_PERS_IDLE] / 0.6f;
        if (k <= 0.f) {
            nextBeat = t + 5.0;
            return;
        }
        nextBeat = t + rng.range(0.7f, 1.4f) * ml.beatEvery * (1.f + relaxW) / std::max(0.3f, k);
        const float e = ml.energy * (attending ? 0.7f : 1.f);
        const float side = rng.f01() < 0.5f ? -1.f : 1.f, r = rng.f01();
        auto face = [&](int id, float amt, float dur) {
            beatPose = id;
            beatAmt = amt;
            beatT0 = t;
            beatDur = dur;
        };
        switch (imood) {
            case IM_CHEERFUL:
                if (r < 0.35f) {  // a little hop
                    bounce.v += 0.55f * e;
                    jolt(0.f, 0.f, 0.9f * e, 0.f);
                } else if (r < 0.65f) {  // brightening
                    jel[0].v += 0.35f * e;
                    jel[1].v += 0.35f * e;
                    face(XP_BEAM, 0.5f, 0.9f);
                } else {  // a wiggle
                    jolt(0.f, side * 0.5f * e, 0.f, 0.f);
                    jolt(0.25f, -side * 0.5f * e, 0.f, 0.f);
                }
                break;
            case IM_PLAYFUL:
                if (r < 0.4f) {
                    jel[rng.f01() < 0.5f ? 0 : 1].v += 0.65f * e;  // a brow pop
                } else if (r < 0.7f) {  // a sly side-eye
                    startFidget();
                    fidgetUntil = t + rng.range(0.25f, 0.4f);
                } else {  // a bounce
                    bounce.v += 0.7f * e;
                    jolt(0.f, side * 0.7f * e, 0.6f * e, 0.f);
                }
                break;
            case IM_CURIOUS:
                if (r < 0.45f) {
                    jel[rng.f01() < 0.5f ? 0 : 1].v += 0.5f * e;
                    face(XP_NOTICE, 0.6f, 1.f);
                } else if (r < 0.75f) {
                    nextWander = t;  // look at something else now
                } else {  // a squint at something
                    jolt(0.f, 0.f, 0.f, 0.4f * e);
                    face(XP_PEER, 0.45f, 1.2f);
                }
                break;
            case IM_CONTENT:
                if (r < 0.6f) startBlink(0.2f, 1.5f);
                else jolt(0.f, side * 0.35f, 0.f, 0.f);
                break;
            case IM_DREAMY:
                if (r < 0.5f) startBlink(0.25f, 1.6f);
                else nextWander = t;
                break;
            case IM_BORED:
                if (r < 0.4f) {  // a slump
                    bounce.v -= 0.45f;
                    jolt(0.f, 0.f, -0.8f, 0.f);
                    face(XP_SIGH, 0.5f, 1.6f);
                } else if (r < 0.7f) {
                    startBlink(0.3f, 1.7f);
                } else {
                    jolt(0.f, side * 0.4f, 0.f, 0.f);
                    face(PET_EXPR_ANNOYED, 0.35f, 1.4f);
                }
                break;
            case IM_SLEEPY:
                if (r < 0.55f) {
                    startBlink(0.45f, 2.f);
                } else {  // a nod
                    jolt(0.f, 0.f, -0.9f, 0.f);
                    jolt(0.6f, 0.f, 0.9f, 0.f);
                    face(XP_DROWSY, 0.5f, 1.4f);
                }
                break;
            case IM_GRUMPY:
                if (r < 0.4f) {
                    face(XP_PEER, 0.55f, 1.3f);  // a narrow look
                } else if (r < 0.7f) {  // a huff
                    bounce.v -= 0.5f;
                    jolt(0.f, 0.f, -0.6f, 0.f);
                } else {  // a glare off to the side
                    startFidget();
                    fidgetUntil = t + rng.range(0.4f, 0.6f);
                }
                break;
            case IM_LONELY:
                if (r < 0.5f) {  // a look at the door
                    glanceSteps = 0;
                    glance = {(mem.seed & 1u ? 1.f : -1.f) * rng.range(0.6f, 0.8f), rng.range(-0.05f, 0.1f)};
                    glanceUntil = t + rng.range(1.f, 1.6f);
                } else {
                    bounce.v -= 0.35f;
                    face(XP_SIGH, 0.45f, 1.6f);
                }
                break;
            default: break;
        }
    }

    // How it gets into a new face. Not just a blend: a pop (a squash, then springing up into it, past it
    // and back: happy, joy, excited, surprised, love), a snap (quick and hard, a jolt forward: angry,
    // annoyed, suspicious), a sink (slow and heavy, sagging into it: sad, sleepy, bored, pouty), a jolt
    // (scared, anxious: it flinches back, trembling), or a soft change, sometimes through a blink so the
    // shape changes while the eyes are shut. One eye pops a beat after the other. transSpeed is how quick
    // the change is and transZ the springs' damping (lower overshoots more); both ease back to normal.
    enum { TS_SOFT, TS_POP, TS_SNAP, TS_SINK, TS_JOLT };
    static int transStyle(int to) {
        switch (gExpr[to].pub) {
            case PET_EXPR_HAPPY: case PET_EXPR_JOY: case PET_EXPR_EXCITED: case PET_EXPR_LAUGHING: case PET_EXPR_SURPRISED:
            case PET_EXPR_LOVE: case PET_EXPR_WINK: return TS_POP;
            case PET_EXPR_ANGRY: case PET_EXPR_ANNOYED: case PET_EXPR_SUSPICIOUS: return TS_SNAP;
            case PET_EXPR_SAD: case PET_EXPR_SLEEPY: case PET_EXPR_BORED: case PET_EXPR_POUTY: return TS_SINK;
            case PET_EXPR_SCARED: case PET_EXPR_ANXIOUS: return TS_JOLT;
            default: return TS_SOFT;
        }
    }
    void startTransition(int from, int to) {
        if (to == from || asleep || to == PET_EXPR_ASLEEP || from == PET_EXPR_ASLEEP) return;
        const float k = seq ? 0.f : 1.f;  // inside a little story the story does the moving; only the speed applies
        const int first = rng.f01() < 0.5f ? 0 : 1;
        auto popEyes = [&](float amt, float lag) {  // one eye, then the other
            jel[first].v += amt * k;
            jelEye = 1 - first;
            jelAmt = amt * k;
            jelAt = t + lag;
        };
        switch (transStyle(to)) {
            case TS_POP:
                transSpeed = 1.5f;
                transZ = 0.66f;  // (springing a little past it and back)
                anticAmt = 0.06f;
                bounce.v += 0.9f * k;
                jolt(0.08f, 0.f, 1.2f * k, 0.f);
                popEyes(0.3f, 0.07f);
                break;
            case TS_SNAP:
                transSpeed = 2.1f;
                transZ = 0.85f;  // stiff: it lands and stays
                anticAmt = 0.02f;
                jolt(0.f, 0.f, -1.f * k, -0.35f * k);
                break;
            case TS_SINK:
                transSpeed = 0.6f;
                transZ = 0.8f;
                anticAmt = 0.015f;
                bounce.v -= 0.35f * k;
                jolt(0.15f, 0.f, -0.7f * k, 0.f);
                break;
            case TS_JOLT:
                transSpeed = 2.f;
                transZ = 0.7f;
                anticAmt = 0.f;
                bounce.v += 0.7f * k;
                jolt(0.f, 0.f, 0.9f * k, 0.f);
                if (!seq) {
                    shiverUntil = std::max(shiverUntil, t + 0.45);
                    shiverAmt = std::max(shiverAmt, 0.7f);
                }
                break;
            default:
                transSpeed = 1.1f;
                transZ = 0.7f;
                anticAmt = 0.025f;
                break;
        }
        // now and then a soft change goes through a quick blink (the new face is there when they open)
        const bool soft = transStyle(to) == TS_SOFT || transStyle(to) == TS_SINK;
        if (!seq && gExpr[to].blinkRate > 0.f && std::max(blink[0], blink[1]) < 0.05f && rng.f01() < (soft ? 0.3f : 0.1f))
            startBlink(0.02f, 0.65f);
        holdFor = -1;  // holdStep starts the new face's motion afresh
    }

    // A held face isn't a still picture: each has its own motion while it lasts. Happy bobs, joy hops,
    // laughing shakes, excited bounces, love sways, sad sniffles, a pout quivers, angry huffs, annoyed
    // taps its foot, surprised has aftershocks, scared darts its eyes, suspicious shifts them, curious
    // tilts one way and the other, sleepy nods, bored slumps, proud lifts its chin.
    float lidBLag[2] = {}, lidBLag2[2] = {};  // the lower lid (its face's and a take's), eased: it never jumps up or flickers
    float lbPeak[2] = {};      // (the lower lid's recent high point, falling slowly: see buildEye)
    float lastStepDt = 1.f / 60.f;
    bool plainOn = false;  // a plain spell: his own resting eyes, no mood on them (see moodLayer)
    double plainUntil = 0.0;
    float plainW = 0.f;    // how far into a plain spell he is (eased in and out)
    // Where the lower lid last came to rest and where it's heading: on the way between them it shows no more of
    // the cut (a lid rising from below, LID_B's in-between) than either end does, so going from open eyes to his
    // ∩ arch (or back, as a face or a clip hands back) never flashes a flat slanted lid on the way.
    float lbFrom[2] = {}, lbTo[2] = {};
    float moodLayer = 0.f;     // how much the mood's look shows (eased)
    bool bitKeepsMood = false;  // the story playing is a quiet one, that keeps it (kMoodKeepers)

    // Calm, not twitchy: the little kicks while a face is held, and the mood's own beats in between, used to
    // come every second or so and squash or stretch the eyes for a moment, which read as the lids twitching.
    // Now they're softer and further apart (a held face mostly holds); the lively faces (laughing, joy,
    // excited, scared, anxious) keep all of theirs.
    template <class F> void calmKicks(F&& step, double& nextAt, bool lively) {
        const float b0 = bounce.v, s0 = surge.v, j0 = jel[0].v, j1 = jel[1].v;
        const double n0 = nextAt;
        step();
        if (lively) return;
        constexpr float k = 0.4f;
        bounce.v = b0 + (bounce.v - b0) * k;
        surge.v = s0 + (surge.v - s0) * k;
        jel[0].v = j0 + (jel[0].v - j0) * k;
        jel[1].v = j1 + (jel[1].v - j1) * k;
        if (nextAt != n0 && nextAt > t) nextAt = t + (nextAt - t) * 1.9;
    }
    void holdStep() {
        const int pb = gExpr[shown].pub;
        const bool lively = pb == PET_EXPR_LAUGHING || pb == PET_EXPR_JOY || pb == PET_EXPR_EXCITED || pb == PET_EXPR_SCARED ||
                            pb == PET_EXPR_ANXIOUS;
        calmKicks([&] { holdStepRaw(); }, holdNext, lively);
    }
    void holdStepRaw() {
        if (seq || asleep || shown == PET_EXPR_NEUTRAL || shown == XP_PURR || peek != PEEK_NONE || classicOn) {
            holdFor = -1;
            return;
        }
        if (holdFor != shown) {  // a new face: let the change land first (0.55 s)
            holdFor = shown;
            holdSince = t;
            holdBeat = 0;
            holdNext = t + 0.55;
            return;
        }
        if (t < holdNext) return;
        const float held = (float)(t - holdSince);
        const float side = (holdBeat & 1) ? -1.f : 1.f;
        holdBeat++;
        auto next = [&](float a, float b) { holdNext = t + rng.range(a, b) * (spellOn ? 1.8f : 1.f); };  // calmer during a long spell
        switch (gExpr[shown].pub) {
            case PET_EXPR_HAPPY:  // a little bob, now and then a brow pop
                bounce.v += 0.45f;
                surge.v += rng.range(0.25f, 0.6f);  // (the smile widens with it)
                jolt(0.f, side * 0.3f, 0.7f, 0.f);
                if (rng.f01() < 0.3f) jel[rng.f01() < 0.5f ? 0 : 1].v += 0.4f;
                next(0.9f, 1.5f);
                break;
            case PET_EXPR_JOY:  // hops
                bounce.v += 0.6f;
                surge.v += 0.35f;
                jolt(0.f, side * 0.4f, 1.f, 0.f);
                next(0.45f, 0.6f);
                break;
            case PET_EXPR_LAUGHING:  // ha-ha-ha
                bounce.v += side * 0.4f;
                jolt(0.f, 0.f, side * 0.8f, 0.f);
                next(0.2f, 0.28f);
                break;
            case PET_EXPR_EXCITED:  // can't keep still
                bounce.v += 0.8f;
                surge.v += rng.range(0.3f, 0.6f);
                jolt(0.f, side * 0.3f, 1.3f, 0.f);
                if (rng.f01() < 0.25f) sparkleBurst(0.55f, 0.85f, 2, 0.05f);
                next(0.35f, 0.5f);
                break;
            case PET_EXPR_LOVE:  // a slow sway, a little lift on the beat
                jolt(0.f, side * 0.5f, 0.2f, 0.f);
                bounce.v += 0.15f;
                next(1.1f, 1.5f);
                break;
            case PET_EXPR_SAD:  // a sniffle
                surge.v += 0.35f;
                jolt(0.f, 0.f, -0.35f, 0.f);
                jolt(0.12f, 0.f, 0.35f, 0.f);
                bounce.v -= 0.15f;
                next(2.2f, 3.5f);
                break;
            case PET_EXPR_POUTY:  // the lip wobbles
                shiverUntil = std::max(shiverUntil, t + 0.35);
                shiverAmt = std::max(shiverAmt, 0.25f);
                bounce.v -= 0.15f;
                next(1.6f, 2.6f);
                break;
            case PET_EXPR_ANGRY:  // a huff, a tremble of rage
                bounce.v -= 0.45f;
                surge.v += rng.range(0.4f, 0.8f);  // (the glare tightens)
                jolt(0.f, 0.f, -0.6f, 0.f);
                shiverUntil = std::max(shiverUntil, t + 0.25);
                shiverAmt = std::max(shiverAmt, 0.45f);
                next(1.f, 1.6f);
                break;
            case PET_EXPR_ANNOYED:  // tap, tap, tap
                for (int i = 0; i < 3; i++) jolt(0.3f * (float)i, 0.f, -0.35f, 0.f);
                next(2.4f, 3.4f);
                break;
            case PET_EXPR_SURPRISED:  // aftershocks, then now and then a little re-pop
                if (held < 1.5f) {
                    bounce.v += holdBeat == 1 ? 0.4f : 0.2f;
                    next(0.45f, 0.6f);
                } else {
                    jel[0].v += 0.25f;
                    jel[1].v += 0.25f;
                    surge.v += 0.6f;  // (wide again: a double take)
                    next(2.f, 3.f);
                }
                break;
            case PET_EXPR_SCARED:  // darting looks
                startFidget();
                fidgetUntil = t + rng.range(0.15f, 0.3f);
                next(0.4f, 0.9f);
                break;
            case PET_EXPR_SUSPICIOUS:  // shifty eyes, a narrowing
                surge.v += 0.45f;
                startFidget();
                fidgetUntil = t + rng.range(0.35f, 0.5f);
                jel[0].v -= 0.25f;
                jel[1].v -= 0.25f;
                next(1.6f, 2.6f);
                break;
            case PET_EXPR_CURIOUS:  // tilting one way, then the other
                jolt(0.f, side * 0.6f, 0.f, 0.f);
                surge.v += rng.range(0.2f, 0.5f);  // (ooh, and what's that?)
                if (rng.f01() < 0.4f) jel[rng.f01() < 0.5f ? 0 : 1].v += 0.5f;
                next(1.4f, 2.4f);
                break;
            case PET_EXPR_SLEEPY:  // a heavy blink, or a nod
                if (rng.f01() < 0.5f) {
                    startBlink(0.4f, 1.8f);
                } else {
                    jolt(0.f, 0.f, -0.7f, 0.f);
                    jolt(0.6f, 0.f, 0.7f, 0.f);
                }
                next(2.f, 3.f);
                break;
            case PET_EXPR_BORED:  // a slump, or a slow sway
                if (rng.f01() < 0.5f) {
                    bounce.v -= 0.3f;
                    jolt(0.f, 0.f, -0.5f, 0.f);
                } else {
                    jolt(0.f, side * 0.3f, 0.f, 0.f);
                }
                next(2.5f, 3.5f);
                break;
            case PET_EXPR_PROUD:  // chin up, a glint
                jolt(0.f, 0.f, 0.9f, 0.f);
                surge.v += 0.35f;
                if (rng.f01() < 0.3f) spawnSparkle(eyeC[1] + V2{0.27f, 0.3f}, 0.07f, 0.45f);
                next(1.8f, 2.6f);
                break;
            default:
                holdNext = t + 1.0;
                break;
        }
    }

    // Every minute or two, left to itself, it settles into a whole face for a while (15-40 s), the one its
    // mood brings: cheerful, a big smile; curious, wide-eyed; bored, heavy lids; grumpy, a glare; lonely, a pout.
    // It goes on looking about, blinking and moving in it (holdStep), and lets it go after; a touch ends it.
    static int spellFor(int m, float r) {
        switch (m) {
            case IM_CHEERFUL: return r < 0.85f ? PET_EXPR_HAPPY : PET_EXPR_EXCITED;
            case IM_PLAYFUL: return r < 0.6f ? PET_EXPR_HAPPY : r < 0.85f ? PET_EXPR_PROUD : PET_EXPR_SUSPICIOUS;
            case IM_CURIOUS: return r < 0.85f ? PET_EXPR_CURIOUS : PET_EXPR_SURPRISED;
            case IM_CONTENT: return r < 0.7f ? PET_EXPR_HAPPY : PET_EXPR_PROUD;
            case IM_DREAMY: return r < 0.5f ? PET_EXPR_SLEEPY : PET_EXPR_HAPPY;
            case IM_BORED: return r < 0.75f ? PET_EXPR_BORED : PET_EXPR_ANNOYED;
            case IM_SLEEPY: return PET_EXPR_SLEEPY;
            case IM_GRUMPY: return r < 0.65f ? PET_EXPR_ANNOYED : r < 0.9f ? PET_EXPR_SUSPICIOUS : PET_EXPR_ANGRY;
            case IM_LONELY: return r < 0.55f ? PET_EXPR_POUTY : PET_EXPR_SAD;
            default: return PET_EXPR_HAPPY;
        }
    }
    // Spells come 50-140 s apart; excited, surprised and angry are brief (6-10 s).
    void spellStep(float idle) {
        if (spellOn) {
            if (t >= spellUntil || mood != spellExpr || asleep || seq || idle > drowsyAt()) endSpell();
            return;
        }
        const bool free = autoMode && !asleep && !seq && temp < 0 && mood == PET_EXPR_NEUTRAL && !sn.down &&
                          peek == PEEK_NONE && !listening && !dancing && !classicOn && chillW < 0.3f && dizzy < 0.05f &&
                          idle < drowsyAt() - 15.f && t >= battUntil && !revealing() && chainBit < 0 && moodTurn < 0 &&
                          P()[P_PERS_IDLE] > 0.f;
        if (!free) {
            nextSpell = std::max(nextSpell, t + 2.0);
            return;
        }
        if (t < nextSpell) return;
        nextSpell = t + rng.range(50.f, 140.f);
        if (rng.f01() > 0.7f) return;  // only 70% of the time
        spellExpr = spellFor(imood, rng.f01());
        const bool brief = spellExpr == PET_EXPR_EXCITED || spellExpr == PET_EXPR_SURPRISED || spellExpr == PET_EXPR_ANGRY;
        spellOn = true;
        spellUntil = t + (brief ? rng.range(6.f, 10.f) : rng.range(15.f, 40.f));
        mood = spellExpr;
    }
    void endSpell() {
        if (!spellOn) return;
        spellOn = false;
        if (mood == spellExpr) mood = PET_EXPR_NEUTRAL;
        nextSpell = std::max(nextSpell, t + 40.0);
    }

    // Every 5-10 s or so, left to itself, it pulls a quick face: a flash of whatever its mood brings up
    // (cheerful: happy, joy, a flash of stars; grumpy: annoyed, a suspicious look; lonely: a pout). It lasts
    // a second or two, then it's back to its resting face. Never heart eyes: those are kept for special
    // occasions, like being called a good boy or seeing you after days apart.
    struct Emote {
        int expr;
        float w;
    };
    static const Emote* moodEmotes(int m) {
        // one row per idle mood (IM_ order): five faces and their weights
        static const Emote k[IM_COUNT][5] = {
            {{PET_EXPR_HAPPY, 3.f}, {PET_EXPR_JOY, 2.f}, {PET_EXPR_EXCITED, 1.f}, {PET_EXPR_WINK, 0.5f}, {PET_EXPR_PROUD, 0.5f}},
            {{PET_EXPR_WINK, 2.f}, {PET_EXPR_LAUGHING, 2.f}, {PET_EXPR_EXCITED, 1.5f}, {PET_EXPR_SUSPICIOUS, 1.f}, {PET_EXPR_HAPPY, 1.f}},
            {{PET_EXPR_CURIOUS, 3.f}, {PET_EXPR_SURPRISED, 2.f}, {PET_EXPR_SUSPICIOUS, 1.f}, {PET_EXPR_EXCITED, 0.5f}, {PET_EXPR_HAPPY, 0.5f}},
            {{PET_EXPR_HAPPY, 2.f}, {PET_EXPR_WINK, 0.6f}, {PET_EXPR_PROUD, 1.f}, {PET_EXPR_JOY, 0.5f}, {PET_EXPR_SLEEPY, 0.3f}},
            {{PET_EXPR_JOY, 0.6f}, {PET_EXPR_HAPPY, 1.f}, {PET_EXPR_SLEEPY, 1.f}, {PET_EXPR_CURIOUS, 0.5f}, {PET_EXPR_PROUD, 0.3f}},
            {{PET_EXPR_BORED, 3.f}, {PET_EXPR_ANNOYED, 1.5f}, {PET_EXPR_SLEEPY, 1.f}, {PET_EXPR_POUTY, 0.5f}, {PET_EXPR_SUSPICIOUS, 0.3f}},
            {{PET_EXPR_SLEEPY, 3.f}, {PET_EXPR_BORED, 1.f}, {PET_EXPR_POUTY, 0.3f}, {PET_EXPR_HAPPY, 0.3f}, {PET_EXPR_CURIOUS, 0.2f}},
            {{PET_EXPR_ANNOYED, 3.f}, {PET_EXPR_SUSPICIOUS, 1.5f}, {PET_EXPR_ANGRY, 1.f}, {PET_EXPR_POUTY, 1.f}, {PET_EXPR_BORED, 0.5f}},
            {{PET_EXPR_POUTY, 2.5f}, {PET_EXPR_SAD, 2.f}, {PET_EXPR_BORED, 1.f}, {PET_EXPR_SLEEPY, 0.5f}, {PET_EXPR_CURIOUS, 0.3f}},
        };
        return k[m];
    }
    void emoteStep(float idle, bool attending) {
        const float k = P()[P_PERS_IDLE] / 0.6f;
        const bool free = autoMode && !asleep && !seq && temp < 0 && mood == PET_EXPR_NEUTRAL && !sn.down &&
                          peek == PEEK_NONE && !listening && !dancing && !classicOn && chillW < 0.3f && dizzy < 0.05f &&
                          idle < drowsyAt() - 6.f && t - shownSince > 1.2f && t >= battUntil && !revealing() &&
                          chainBit < 0 && moodTurn < 0;  // a follow-up bit or a mood turn waiting goes first
        if (k <= 0.f || !free) {
            nextEmote = std::max(nextEmote, t + 1.0);
            return;
        }
        if (t < nextEmote) return;
        nextEmote = t + rng.range(5.f, 10.f) / std::max(0.3f, k) * (1.f + relaxW) * (attending ? 1.6f : 1.f);
        const Emote* em = moodEmotes(imood);
        float total = 0.f;
        for (int i = 0; i < 5; i++)
            if (em[i].expr != lastEmote) total += em[i].w;
        float r = rng.f01() * total;
        int pick = em[0].expr;
        for (int i = 0; i < 5; i++) {
            if (em[i].expr == lastEmote) continue;
            r -= em[i].w;
            if (r <= 0.f) {
                pick = em[i].expr;
                break;
            }
        }
        lastEmote = pick;
        setTemp(pick, rng.range(1.2f, 2.2f));
    }

    // You came (after it tried to get your attention): overjoyed.
    void cheerUp() {
        endSeq();
        setTemp(XP_BEAM, 1.8f);
        bounce.v += 1.3f;
        jolt(0.f, 0.f, 2.f, 0.f);
        jel[0].v += 0.5f;
        jel[1].v += 0.5f;
        sparkleBurst(0.55f, 0.85f, 5, 0.06f);
        buzz(0.6f, 0.05f);
        nudge(0.15f, 0.1f, 0.2f);
        ahemAt = -100.0;
        if (imoodForced < 0) setIdleMood(IM_CHEERFUL, false);
    }

    // An idle bit or touch reaction mirrored (seqSide) mirrors its poses too, and a
    // mood can show either way round: the eyes swap, and so do their roll and
    // sideways offsets (a wink can be with either eye).
    bool poseFlip() const { return seq ? seqMirrors && seqSide < 0.f : shownFlip; }
    int poseEye(float which) const { return (which > 0.f) != poseFlip() ? 1 : 0; }  // +1: the pose's right eye

    V2 bitEyes() const {  // the pupil-only offset of the idle bit playing
        if (arcOn && t - arcT0 < arcDur) {
            const float s = clampf((t - arcT0) / arcDur, 0.f, 1.f), e = s * s * (3.f - 2.f * s);
            const float a = (arcA0 + (arcA1 - arcA0) * e) * kDeg;
            return {seqSide * std::cos(a), std::sin(a)};  // all the way round, up under the lid
        }
        if (arcOn || eyesDur <= 0.f) return eyesTo;
        const float s = clampf((t - eyesT0) / eyesDur, 0.f, 1.f), e = s * s * (3.f - 2.f * s);
        return eyesFrom + (eyesTo - eyesFrom) * e;
    }

    // Fire every key of the playing sequence whose time has come.
    void stepSequence() {
        while (seq && seqI < seqN && t - seqStart >= seq[seqI].at) {
            const SeqKey& k = seq[seqI++];
            if (k.expr >= 0) {
                if (k.expr == XP_YAWN && seqExpr != XP_YAWN) sound(SND_YAWN, 0.f, 0.8f);  // a yawn
                seqExpr = k.expr;
                seqSpeed = k.speed;
            }
            switch (k.act) {
                case ACT_BLINK: startBlink(k.a, k.b); break;
                case ACT_BOUNCE: bounce.v += k.a; break;
                case ACT_GLANCE:
                    glanceSteps = (int)k.a;
                    glance = {rng.f01() < 0.5f ? -0.7f : 0.7f, 0.f};
                    glanceUntil = t + 0.5f;
                    break;
                case ACT_SHIVER:
                    shiverUntil = t + k.a;
                    shiverAmt = k.b;
                    break;
                case ACT_SLEEP:
                    endSeq();
                    wakeWhy = "-";
                    asleep = true;
                    break;
                case ACT_END:
                    if (bit >= 0 && chainNext >= 0) {  // a chained bit: the next one starts 0.3-0.8 s from now
                        chainBit = chainNext;
                        nextBit = std::min(nextBit, t + (double)rng.range(0.3f, 0.8f));
                    }
                    chainNext = -1;
                    endSeq();
                    break;
                case ACT_LOOK:  // c > 0: glide there over c seconds
                    seqLook = {seqSide * k.a, k.b};
                    seqLookG.go(seqLookOn ? seqLookG.at(t) : lastTarget, seqLook, t, k.c);
                    seqLookOn = true;
                    break;
                case ACT_EYES:
                    eyesFrom = bitEyes();
                    eyesTo = {seqSide * k.a, k.b};
                    eyesT0 = t;
                    eyesDur = k.c;
                    arcOn = false;
                    break;
                case ACT_ARC:
                    arcOn = true;
                    arcA0 = k.a;
                    arcA1 = k.b;
                    arcT0 = t;
                    arcDur = std::max(k.c, 0.01f);
                    eyesTo = {seqSide * std::cos(k.b * kDeg), std::sin(k.b * kDeg)};
                    break;
                case ACT_HEAD:
                    momRoll = seqSide * k.a;
                    momYaw = seqSide * k.b;
                    break;
                case ACT_LEAN: momLean = k.a; break;
                case ACT_KICK:
                    head[0].v += seqSide * k.a;
                    head[1].v += k.b;
                    break;
                case ACT_CROSS: crossUntil = t + k.a; break;
                case ACT_SPARKLE: sparkleBurst(0.62f, 0.95f, (int)k.a, k.b); break;
                case ACT_TRYON:
                    if (k.a < 0.5f) {  // another pair to try (a look of its own kind: shape, colour, pupils)
                        flickLook();
                        for (int e = 0; e < 2; e++) jel[e].v += 0.6f;
                    } else if (k.a < 1.5f) {
                        finalLook();
                    } else {  // it's them: sparkles all round, more if they're rare
                        const float rare = smooth01(30.f, 2000.f, revealOneIn);
                        sparkleBurst(0.62f, 0.92f, 6 + (int)(6.f * rare), 0.09f + 0.05f * rare);
                        if (rare > 0.5f) sparkleBurst(0.4f, 0.95f, 6, 0.1f, 0.35f);
                        buzz(0.6f, 0.05f);
                        for (int e = 0; e < 2; e++) jel[e].v += 1.2f;
                    }
                    break;
                case ACT_SOUND: sound((int)k.a); break;
                case ACT_BUZZ: buzz(k.a, k.b); break;
                case ACT_JELLY:
                    for (int e = 0; e < 2; e++)
                        if (k.b == 0.f || e == poseEye(k.b)) jel[e].v += k.a;
                    break;
                case ACT_SLIDE: {  // which way: sideways (mirrored like the rest), or up or down
                    const bool vert = k.a > 1.5f || (k.a < 0.5f && rng.f01() < 0.4f);
                    const V2 dir = vert ? V2{0.f, rng.f01() < 0.5f ? 1.f : -1.f} : V2{seqSide, 0.f};
                    startSlide(dir);  // it just slides, without looking where it's going
                    break;
                }
                case ACT_LOVE:
                    loveStart = t;
                    loveEnd = t + k.a;
                    nextHeart = t + 0.1f;
                    break;
                case ACT_GLINT: {  // just past the eye's outer top corner
                    const int e = poseEye(k.a);
                    spawnSparkle(eyeC[e] + V2{(e == 1 ? 1.f : -1.f) * 0.27f, 0.3f}, k.b, 0.45f);
                    break;
                }
                case ACT_WAKEUP:
                    playSequence(kWake, (int)(sizeof(kWake) / sizeof(kWake[0])));
                    break;
                case ACT_LOOK_POKE:
                    seqLook = clampDisk(pokeAt, 1.f) * k.a;
                    seqLookG.go(seqLook, seqLook, t, 0.f);
                    seqLookOn = true;
                    break;
                case ACT_HOME:
                    seqLookOn = arcOn = false;
                    eyesFrom = eyesTo = {0.f, 0.f};
                    eyesDur = 0.f;
                    momRoll = momYaw = 0.f;
                    momLean = 1.f;
                    break;
                default: break;
            }
        }
        if (seq) nextBlink = std::max(nextBlink, t + 1.f);  // the sequence does its own blinking
    }

    void setTemp(int e, float hold) {
        if (bit >= 0) endSeq();  // reactions win over idle bits
        temp = e;
        tempUntil = t + hold;
    }

    // Something happened mid-blink (a poke): open now, from wherever the lids are.
    void cutBlink() {
        const float b = clampf(std::max(blink[0], blink[1]), 0.f, 1.f);
        const float tt = (float)(t - blinkStart) / blinkScale;
        if (b < 0.02f || tt >= kBlinkClose + blinkHold) return;  // not blinking, or already opening
        const float s = blinkOpenAt(b);               // how far into the opening the lids already are
        blinkHold = 0.f;
        blinkStart = t - (kBlinkClose + s * kBlinkOpen) * blinkScale;
    }

    // A blink: 0.2 s closing, `hold` shut, then opening, all stretched by `scale`. hold < 0 picks one.
    void startBlink(float hold = -1.f, float scale = 1.f) {
        // still partly shut from the last blink: keep closing from there, don't pop open first
        const float now = clampf(std::max(blink[0], blink[1]), 0.f, 1.f);
        const float s0 = now <= 0.f ? 0.f : std::sqrt(now);
        blinkStart = t - s0 * kBlinkClose * scale;
        blinkScale = scale;
        const bool mid = now > 0.02f;
        if (hold < 0.f) {  // his three blink lengths: a flick, a short one, a slow one
            const float r = rng.f01();
            hold = r < 0.62f ? 0.f : (r < 0.88f ? 0.1f : 0.32f);
        }
        blinkHold = hold;
        blinkDur = (kBlinkClose + hold + kBlinkOpen) * scale;
        const int lead = rng.f01() < 0.5f ? 0 : 1;  // one eye leads by a few ms, which reads as alive
        blinkLag[lead] = 0.f;
        blinkLag[1 - lead] = rng.range(0.005f, 0.025f);
        if (mid)  // (each eye carries on closing from just where its lids are: a new lag would pop one open for a frame)
            for (int e = 0; e < 2; e++) blinkLag[e] = (s0 - std::sqrt(clampf(blink[e], 0.f, 1.f))) * kBlinkClose * scale;
    }

    void scheduleBlink(float moodRate = 1.f) {
        const float rate = P()[P_PERS_BLINK] * moodRate;
        if (rate <= 0.01f) {
            nextBlink = 1e9f;
            return;
        }
        nextBlink = t + rng.range(2.6f, 5.5f) / rate;  // every 2.5-5.5 s at pers.blink 1; raise it to blink more
        if (moodRate >= 1.f && rng.f01() < 0.11f) nextBlink = t + blinkDur + rng.range(0.06f, 0.12f);  // 16%: a double blink
    }

    V2 randomDir(float m0, float m1) {
        const float a = rng.range(0.f, kTau), m = rng.range(m0, m1);
        return {std::cos(a) * m, std::sin(a) * m * 0.8f};
    }

    // Without anything to look at, he mostly just drifts near centre; a
    // glance now and then is brief, then it comes back home.
    // Left alone it looks around a lot, but slowly: it glides out to the side (or
    // up, or down), lingers, then drifts across to somewhere else or back home.
    // A timer's ring: now and then he glances at where it's got to and quietly follows it (more often near the end)
    bool ringWatch = false;
    float ringWatchM = 0.7f;
    bool ringWatchable() const { return ui.ring && !dialOn && timerOn && !ringing && timerSetFor > 0.f && !asleep; }
    V2 ringTipLook() const {  // (face space, +y up: the ring starts at the top and runs clockwise)
        const float ph = clampf(timerLeft() / std::max(timerSetFor, 1.f), 0.f, 1.f) * kTau;
        return V2{std::sin(ph), 0.85f * std::cos(ph)} * ringWatchM;
    }
    void pickWander() {
        const float curious = P()[P_PERS_CURIOUS];
        const bool wasWatching = ringWatch;
        ringWatch = false;
        const V2 now = wanderG.at(t);
        const bool away = len(wanderG.to) > 0.25f;
        const float r = rng.f01();
        V2 dest;
        float dwell;
        float slow = 1.f;
        const float rest = (1.f - 0.75f * relaxW) * (1.f - chillW);  // relaxing: it mostly stays put; chilling: it does
        const float left = ringWatchable() ? timerLeft() / std::max(timerSetFor, 1.f) : 1.f;
        const float watchP = !ringWatchable() || wasWatching ? 0.f : (left < 0.15f ? 0.25f : 0.1f) * (1.f - chillW);
        if (watchP > 0.f && rng.f01() < watchP) {  // a look at the ring: slow, and he stays on it a while
            ringWatchM = rng.range(0.55f, 0.8f);
            dest = ringTipLook();
            dwell = rng.range(2.5f, 5.f);
            slow = 1.8f;
            ringWatch = true;
            glanceMood = GL_PLAIN;
            glanceOn = true;
            glanceSide = dest.x >= 0.f ? 1.f : -1.f;
        } else if ((!away && r < (0.45f + 0.35f * curious) * rest) || (away && r < (0.4f + 0.2f * curious) * rest)) {
            // somewhere to look: mostly sideways, sometimes up or down
            const float side = (away ? -std::copysign(1.f, wanderG.to.x) : (rng.f01() < 0.5f ? -1.f : 1.f));
            dest = rng.f01() < 0.2f ? V2{rng.range(-0.2f, 0.2f), rng.f01() < 0.5f ? rng.range(0.35f, 0.55f) : -rng.range(0.3f, 0.45f)}
                                    : V2{side * rng.range(0.35f, 0.8f), rng.range(-0.35f, 0.45f)};
            if (lookStrength > 0.f && r < 0.1f) dest = clampDisk(look * lookStrength, 1.f) * 0.7f;  // where you were
            dwell = rng.range(0.7f, 2.f);
            // ...and what it makes of it, depending on how it feels (the six reactions, in GL_ order)
            float w[6] = {0.7f, 1.f + feel.focus, 0.4f + 0.6f * feel.focus, 0.3f + 1.2f * feel.joy,
                                0.2f + 1.2f * (1.f - feel.energy) + 0.5f * (1.f - feel.joy), 0.5f};
            float total = 0.f;
            for (int i = 0; i < 6; i++) {  // its mood favours some: delight when cheerful, meh when bored
                w[i] *= lerpf(1.f, kMoodLook[imood].glance[i], moodW[imood]);
                total += w[i];
            }
            float pick = rng.f01() * total;
            glanceMood = GL_PLAIN;
            for (int i = 0; i < 6; i++) {
                pick -= w[i];
                if (pick <= 0.f) {
                    glanceMood = i;
                    break;
                }
            }
            if (glanceMood == GL_THINK) dest = {side * rng.range(0.3f, 0.6f), rng.range(0.35f, 0.55f)};  // up and away
            if (glanceMood == GL_BORED) {  // a slow, heavy look, often downwards
                dest.y = std::min(dest.y, rng.range(-0.35f, 0.1f));
                slow = 1.4f;
            }
            if (glanceMood == GL_SCRUTINY) dwell += 0.6f;
            if (relaxW > 0.3f) {  // a lazy look
                dest = dest * 0.65f;
                slow *= 1.5f;
                if (glanceMood == GL_CURIOUS || glanceMood == GL_SCRUTINY) glanceMood = GL_PLAIN;
            }
            glanceOn = true;
            glanceSide = dest.x >= 0.f ? 1.f : -1.f;
        } else {  // back home, more or less
            dest = rng.f01() < 0.7f ? randomDir(0.02f, 0.14f) * (1.f - 0.8f * chillW) : V2{0.f, 0.f};
            dwell = rng.range(0.9f, 2.6f) * (1.4f - 0.6f * curious) * (1.f + relaxW) * (1.f + 1.5f * chillW);
            glanceOn = false;
        }
        const float dist = len(dest - now);
        // a look is a dart (most of the way in a few frames) and then a hold, not a slow glide; tired or
        // lazy ones slower. A long one is often a blink-cut: shut looking here, open looking there
        const float dur = (0.14f + 0.32f * dist) * lerpf(1.3f, 0.85f, feel.energy) * slow * (1.f + 0.8f * relaxW);
        glanceArrive = t + 0.65f * dur;
        if (dist > 0.45f && rng.f01() < 0.4f && !ringWatch && canBlinkCut()) {
            blinkCut(wanderG, now, dest);
            glanceArrive = t + kBlinkClose;
        } else {
            wanderG.go(now, dest, t, dur);
            if (dist > 0.4f && rng.f01() < 0.2f) wantBlink = true;
        }
        nextWander = t + dur + dwell + 0.35f;
    }

    // A flick of the eyes to a far corner and straight back (4-6 frames), as if
    // something caught its attention. The head doesn't follow: it's just the eyes.
    void startFidget() {
        nextFidget = t + rng.range(6.f, 14.f) * (1.f + relaxW) * lerpf(1.3f, 0.8f, feel.focus);
        fidget = {(rng.f01() < 0.5f ? -1.f : 1.f) * rng.range(0.7f, 0.95f), rng.range(-0.3f, 0.55f)};
        fidgetUntil = t + rng.range(0.07f, 0.11f);
        if (rng.f01() < 0.4f) wantBlink = true;  // often with a blink
    }

    // A head moment: a little scripted tilt or turn, as keys of roll (degrees), yaw and lean, all scaled
    // by pers.moments. They come every 5-10 s at the default; the shapes below are picked at random.
    void startMoment() {
        const float k = P()[P_PERS_MOMENTS] / 0.6f;  // pers.moments, so the default (0.6) is 1: bigger and more often
        const float sd = rng.f01() < 0.5f ? -1.f : 1.f;
        const float r = rng.f01();
        nMoment = iMoment = 0;
        momentStart = t;
        auto key = [&](float at, float rl, float yw, float ln) {
            if (nMoment < 8) moment[nMoment++] = {at, rl * k, yw * k, 1.f - (1.f - ln) * k};
        };
        if (r < 0.22f) {  // small tilt, then the other way
            key(0.15f, sd * rng.range(2.f, 4.f), 0.f, 1.f);
            key(1.5f, -sd * rng.range(2.5f, 4.f), 0.f, 1.f);
            key(3.3f, 0.f, 0.f, 1.f);
        } else if (r < 0.42f) {  // bigger tilt
            key(0.15f, sd * rng.range(5.f, 7.f), 0.f, 1.f);
            key(1.55f, -sd * rng.range(5.f, 7.f), 0.f, 1.f);
            key(3.35f, 0.f, 0.f, 1.f);
        } else if (r < 0.58f) {  // quick flick, then settle the other way
            key(0.15f, sd * rng.range(4.f, 6.f), 0.f, 1.f);
            key(0.75f, -sd * rng.range(2.f, 3.f), 0.f, 1.f);
            key(2.55f, 0.f, 0.f, 1.f);
        } else if (r < 0.72f) {  // deep tilt that swings through to the other side
            key(0.15f, sd * rng.range(8.f, 11.f), 0.f, 1.f);
            key(1.55f, -sd * rng.range(12.f, 15.f), 0.f, 1.f);
            key(3.3f, 0.f, 0.f, 1.f);
        } else if (r < 0.88f) {  // small head turn
            key(0.15f, 0.f, sd * 0.07f, 1.f);
            key(1.2f, 0.f, -sd * 0.035f, 1.f);
            key(1.6f, 0.f, 0.f, 1.f);
        } else {  // double lean-back
            key(0.05f, 0.f, 0.f, 0.94f);
            key(0.3f, 0.f, 0.f, 1.f);
            key(0.6f, 0.f, 0.f, 0.94f);
            key(0.85f, 0.f, 0.f, 1.f);
        }
        nextMoment = t + rng.range(5.f, 10.f) / std::max(0.3f, k) * (1.f + 1.2f * relaxW);
    }

    // The behaviour step, once a frame. It reacts to you coming back, runs the timers, the sequence and
    // all the idle life (moods, bits, spells, emotes, relaxing), decides which face to show, and works out
    // where the head and each eye should aim. The springs then chase those targets elsewhere.
    void behave(float dt) {
        const float* p = P();
        if (lookStrength > 0.f && len(look - lastLook) > 0.012f) {
            lastLook = look;
            // someone's back after a quiet spell: it lights up and engages
            const bool back = autoMode && !asleep && seq == nullptr && temp < 0 && mood == PET_EXPR_NEUTRAL &&
                              t - lastActivity > 6.f;
            const float away = seen();
            activity();
            if (back && t - ahemAt < 9.0) {
                cheerUp();
            } else if (back && away < 180.f) {  // away under 3 min: a quick hello (longer gets a proper greeting)
                nudge(0.06f, 0.05f, 0.3f);
                setTemp(XP_NOTICE, 0.6f);
                bounce.v -= 0.6f;
                wantBlink = rng.f01() < 0.5f;
            }
        }
        lookSmooth = lookSmooth + (look * lookStrength - lookSmooth) * (1.f - std::exp(-dt / 0.1f));
        const float idle = t - lastActivity;
        if (autoMode && !asleep && !seq && idle > sleepAfter()) {
            fallAsleep();
            dozedAlone = true;
        }
        if (temp >= 0 && t >= tempUntil) {
            const int was = temp;
            temp = -1;
            // a big feeling over: pfft, anyway (unless it's sulking: then that face carries on)
            const bool big = was == PET_EXPR_ANGRY || was == PET_EXPR_ANNOYED || was == PET_EXPR_SCARED || was == PET_EXPR_SAD;
            if (big && autoMode && !asleep && !seq && !sn.down && !listening && mood == PET_EXPR_NEUTRAL && !classicOn &&
                dizzy < 0.05f && rng.f01() < 0.7f)
                playBit(kBitShakeOffIdx, false);
        }
        if (annoyAfter > 0.f && t >= annoyAfter) {
            annoyAfter = -1.f;
            setTemp(PET_EXPR_ANNOYED, 2.5f);
            sound(SND_HMPH);  // hmph
        }
        if (happyAfter > 0.f && t >= happyAfter) {
            happyAfter = -1.f;
            setTemp(XP_DELIGHT, 1.8f);
        }
        if (delightAfter > 0.f && t >= delightAfter) {  // let go after petting: blissful, a sigh, a slow happy blink
            delightAfter = -1.f;
            if ((temp == XP_PURR || temp < 0) && !seq && !asleep) {
                temp = -1;
                playSequence(kPetAfter, SEQ_N(kPetAfter));
                seqSide = sn.last.x < 0.f ? -1.f : 1.f;  // nuzzling toward where your finger was
                seqMirrors = true;
            }
        }
        if (blinkAt > 0.f && t >= blinkAt) {
            blinkAt = -1.f;
            if (!asleep && !seq && gExpr[shown].blinkRate > 0.f) startBlink();  // not if its face doesn't blink by now (dizzy, say)
        }

        // how long it keeps watching you after you stop moving: 1.5-8.5 s, by pers.attention
        const float span = 1.5f + 7.f * p[P_PERS_ATTENTION];
        const bool attending = lookStrength > 0.f && (!autoMode || idle < span);
        memStep(dt, attending);
        listenStep(dt);
        if (autoMode && t >= nextBit && focusing() && rng.f01() < 0.7f) nextBit = t + rng.range(8.f, 20.f);  // (calmer)
        if (autoMode && t >= nextBit) maybeStartBit(idle, attending);

        clockStep(dt);
        mazeStep(dt);
        stepSequence();  // first: a sequence may just have put it to sleep
        if (bootPick && seq != kPowerOn) {  // the first boot: the little Saturn's done, now it picks its eyes
            bootPick = false;
            if (!seq && !asleep) {
                temp = -1;
                playSequence(kBootPick, SEQ_N(kBootPick));
            } else {
                finalLook();  // (interrupted somehow: its own eyes, at least)
            }
        }
        holidayStep();
        weatherStep();
        classicStep(dt);
        fireworksStep();
        friendStep(dt);
        loveStep();
        danceStep();
        dreamStep(dt);
        if (revealing()) {
            revealStep(dt);
        } else if (revealOn) {  // over, or cut short: its own look, and no more blob
            revealOn = false;
            blob = Blob{};
            if (!lookSwapped) wearOwnLook();
        }
        if (shown == PET_EXPR_LOVE && !seq && t >= loveEnd - 0.3) {  // in love: heart pupils for as long as it lasts
            if (t > loveEnd + kSwap) {
                loveStart = t;
                nextHeart = t + 0.1f;
            }
            loveEnd = t + 0.6;
        }
        int base = mood;
        if (asleep) base = PET_EXPR_ASLEEP;
        else if (autoMode && idle > drowsyAt()) base = PET_EXPR_SLEEPY;
        shown = seq ? seqExpr : (temp >= 0 ? temp : base);
        if (shown != lastShown) {  // a tiny squash as the mood changes: anticipation
            anticAt = t;
            const int lastShownWas = lastShown;
            lastShown = shown;
            const double since = t - shownSince;
            shownSince = t;
            // every showing is a little different: stronger or softer, and not quite symmetric
            const bool rest = shown == PET_EXPR_NEUTRAL;
            vInt = rest ? 1.f : rng.range(0.85f, 1.15f);
            {  // One eye leads the change and the other follows a beat after (overlapping action).
               // Less so the quicker the change, and not at all in a flurry of changes, where one eye
               // would get left behind, open while the other's shut.
                const int second = rng.f01() < 0.5f ? 0 : 1;
                const float speed = seq ? seqSpeed : gExpr[shown].speed;
                exprLag[second] = since < 0.3 ? 0.f : rng.range(0.03f, 0.065f) / std::sqrt(std::max(1.f, speed));
                exprLag[1 - second] = 0.f;
            }
            for (int e = 0; e < 2; e++) {
                vAsym[e] = rest ? 0.f : rng.range(-0.06f, 0.06f);
                vAsymY[e] = rest ? 0.f : rng.range(-0.008f, 0.008f);
                vAsymT[e] = rest ? 0.f : rng.range(-2.f, 2.f);
            }
            chooseFace(false);
            if (perf) endPerf(true);  // (a new face mid-take: carry on from wherever the take had got to)
            // every face arrives acted: its own take (kPerfs, not inside a story: the story has the timing),
            // else a short arrival in its character (kAccs); not while it's waking up from the dark
            const bool canAct = !classicOn && !asleep && !revealing() && lastShownWas != PET_EXPR_ASLEEP;
            const Perf* pf = !canAct ? nullptr : (!seq && perfFor(shown)) ? perfFor(shown) : accentFor(shown);
            perfNext = pf;
            if (false && (gExpr[lastShownWas].r[CHEV] > 0.5f) != (gExpr[shown].r[CHEV] > 0.5f) && !asleep) {  // (now morphs via the arch)
                // into > < or back open: a mid-way chevron is all slivers, so a quick blink hides the swap
                startBlink(0.f, 0.7f);
                chevHoldUntil = t + kBlinkClose * 0.7f;
            }
            if (pf) perfPending = shown;  // (it starts once the face's pose is worked out, below)
            if (pf && pf->expr >= 0) {
                anticAt = -10.0;
            } else {
                startTransition(lastShownWas, shown);
            }
        } else if (!seq && (temp < 0 || tempUntil - t > 1.2) && shown != PET_EXPR_NEUTRAL && t - varSince > varRefresh &&
                   peekK < 0.05f && variantCount(shown) > 1) {
            // a feeling held a while goes on through its faces, each acted on the way in (asleep, it rolls over)
            const bool sleeping = shown == PET_EXPR_ASLEEP;
            const bool cut = !sleeping && rng.f01() < 0.25f && canBlinkCut();  // (some through a blink)
            chooseFace(!sleeping);
            anticAt = t;
            if (!sleeping && !classicOn && !revealing()) {
                if (perf) endPerf(true);
                perfNext = cut ? nullptr : accentFor(shown);
                if (perfNext) perfPending = shown;
                if (cut) {
                    startBlink(0.f, 0.85f);
                    scheduleBlink(gExpr[shown].blinkRate);
                }
            }
            if (sleeping) {
                varRefresh = rng.range(25.f, 50.f);
                jolt(0.f, 0.f, -0.6f, -0.4f);  // a little resettle as it rolls over
            }
        }
        updateFeel(dt, idle, attending);
        moodStep(dt, idle);
        beatStep(attending);
        spellStep(idle);
        emoteStep(idle, attending);
        holdStep();
        lastStepDt = dt;
        for (int e = 0; e < 2; e++) {  // (~0.18 s: a face or a take can snap the eye, but the lower lid always glides;
                                       // a wink's or joy's full arch still comes quickly)
            const float want = pose[e][LID_B].y + perfOff[e][LID_B];
            // (it comes up promptly but always eases back down, so a quick squint never flickers up and off;
            // two stages, so it starts and stops gently too)
            const float tau = want > lidBLag2[e] ? (want > 0.55f ? 0.05f : 0.09f) : 0.24f;
            lidBLag2[e] += (want - lidBLag2[e]) * (1.f - std::exp(-dt / tau));
            lidBLag[e] += (lidBLag2[e] - lidBLag[e]) * (1.f - std::exp(-dt / 0.035f));
            lbTo[e] = poseTgt[e][LID_B] + perfOff[e][LID_B] + custAdd[e][LID_B];
            if (std::fabs(lidBLag[e] - lbTo[e]) < 0.02f && std::fabs(want - lbTo[e]) < 0.02f) lbFrom[e] = lbTo[e];
        }
        {  // the mood's look: at rest and through the quiet stories; off for the rest, and asleep, dizzy, dancing
            const bool quiet = seq == nullptr || (bit >= 0 && bitKeepsMood);
            const bool on = autoMode && !asleep && !classicOn && !revealing() && dizzy < 0.05f && !dancing && temp < 0 &&
                            shown != PET_EXPR_ASLEEP && listening == 0 && quiet;
            moodLayer += ((on ? 1.f - chillW : 0.f) - moodLayer) * (1.f - std::exp(-dt / 0.3f));
            // plain spells: now and then his mood's face eases away for a while and he just has his own
            // plain eyes, still looking about and blinking (moods drift back in after)
            if (t >= plainUntil) {
                plainOn = !plainOn;
                plainUntil = t + (plainOn ? rng.range(7.f, 18.f) : rng.range(8.f, 20.f));
            }
            plainW += ((plainOn ? 1.f : 0.f) - plainW) * (1.f - std::exp(-dt / 1.4f));
        }
        if (autoMode) {
            const bool calmNow = !asleep && temp < 0 && mood == PET_EXPR_NEUTRAL && !attending && !sn.down &&
                                 (seq == nullptr || bit >= 0) && dizzy < 0.05f;
            if (!relaxed && calmNow && t > activeUntil) {
                relaxed = true;
                chillWant = rng.f01() < 0.3f;  // just chilling (once nothing's going on), or a soft rest
                chill = false;
                relaxUntil = t + rng.range(5.f, 12.f) * lerpf(1.4f, 0.75f, feel.energy);  // tired: longer
                wantBlink = true;  // settling in
            } else if (chill && shown != PET_EXPR_NEUTRAL) {
                chill = chillWant = false;  // getting drowsy, say: that's not chilling any more
            } else if (relaxed && (t > relaxUntil || !calmNow)) {
                relaxed = chill = chillWant = false;
                activeUntil = t + rng.range(14.f, 32.f) * lerpf(0.75f, 1.25f, feel.energy);  // tired: rests sooner
            }
        } else {
            relaxed = chill = chillWant = false;
        }
        if (relaxed && chillWant && !chill && seq == nullptr && shown == PET_EXPR_NEUTRAL) {
            chill = true;  // the idle bit's over: now it just chills (for the rest of the spell, and a bit more)
            relaxUntil = std::max(relaxUntil, t + rng.range(4.f, 8.f));
        }
        relaxW += ((relaxed ? 1.f : 0.f) - relaxW) * (1.f - std::exp(-dt / (relaxed ? 1.8f : 0.35f)));
        chillW += ((chill ? 1.f : 0.f) - chillW) * (1.f - std::exp(-dt / (chill ? 1.5f : 0.3f)));
        breathPh = std::fmod(breathPh + kTau * (0.21f - 0.04f * relaxW) * dt, kTau);
        updatePoseTargets();
        if (perfPending >= 0) startPerf();

        // Where to look, highest priority first. If it's a glide, lg is kept too: the eyes get to where
        // it's headed before the head does.
        V2 target;
        const Glide* lg = nullptr;
        if (shown == PET_EXPR_ASLEEP) {
            target = {0.f, -0.2f + 0.05f * std::sin(breathPh)};  // rising and falling with its breath
        } else if (peek != PEEK_NONE && !ringing) {  // showing you the time: looks right at you (after a quick check)
            target = (peek == PEEK_CLOCK && t - peekStart < 0.35f) ? V2{0.3f * peekSide, 0.45f} : V2{0.f, -0.05f};
        } else if (listening && !seq) {  // all ears: looking at you
            target = {0.f, 0.08f};
        } else if (shown == PET_EXPR_ANXIOUS && !seq) {  // nervous: quick looks about, for whatever that was
            if (t >= anxNext) {
                anxNext = t + rng.range(0.35f, 0.85f);
                anxLook = {(anxLook.x > 0.f ? -1.f : 1.f) * rng.range(0.3f, 0.7f), rng.range(-0.12f, 0.22f)};
                glanceG.go(lastTarget, anxLook, t, rng.range(0.12f, 0.2f));
            }
            target = glanceG.at(t);
            lg = &glanceG;
        } else if (seq && seqLookOn) {
            target = seqLookG.at(t);
            lg = &seqLookG;
        } else if (t < glanceUntil || glanceSteps > 0) {
            if (glanceG.to.x != glance.x || glanceG.to.y != glance.y) glanceG.go(lastTarget, glance, t, 0.45f);
            if (t >= glanceUntil && glanceSteps > 0) {
                glanceSteps--;
                glance = {glance.x > 0.f ? -rng.range(0.6f, 0.9f) : rng.range(0.6f, 0.9f), rng.range(-0.3f, 0.3f)};
                glanceUntil = t + rng.range(0.9f, 1.4f);
                if (glanceSteps == 0) glance = {0.f, 0.f};
                glanceG.go(lastTarget, glance, t, glanceSteps == 0 ? 0.7f : 0.6f);  // a look round the room, not a jolt
            }
            target = glanceG.at(t);
            lg = &glanceG;
        } else if (sn.down) {
            target = clampDisk(sn.pos, 1.f);  // a finger on the glass gets full attention
        } else if (attending) {
            // Following something real: small moves it just tracks; a jump to somewhere new is a look, like
            // its own glances: the eyes dart there first and the head follows (lg), each look its own length,
            // and a big one sometimes with a blink
            // (the raw spot, not lookSmooth: smoothed, a jump never looks like one)
            // Hold, then hop: even following something that moves smoothly, it doesn't slide after it. It
            // holds the look a beat, then hops to where the thing is now (most of the way in a few frames);
            // a jump somewhere new goes at once, and a big one is sometimes a blink-cut (it shuts its eyes
            // looking one way and opens them already looking the other)
            const V2 want = clampDisk(look * lookStrength, 1.f);
            const float jump = len(want - attG.to);
            const bool moving = t - attG.t0 < attG.dur;
            if ((jump > 0.1f && !moving && t >= attHoldUntil) || (jump > 0.38f && len(want - lastTarget) > 0.3f)) {
                const float j = std::min(jump, 1.f);
                const float dur = (0.08f + 0.26f * j) * lerpf(1.3f, 0.8f, feel.energy);
                if (jump > 0.5f && rng.f01() < 0.4f && canBlinkCut()) {
                    blinkCut(attG, lastTarget, want);
                } else {
                    attG.go(lastTarget, want, t, dur);
                }
                attHoldUntil = t + dur + rng.range(0.7f, 1.6f) * lerpf(1.3f, 0.75f, feel.energy);
            }
            target = attG.at(t);
            if (t - attG.t0 < attG.dur) lg = &attG;
        } else if (autoMode) {
            if (!wanderLast) {  // back to its own devices: carry on from wherever it was looking
                wanderG.go(lastTarget, lastTarget, t, 0.f);
                nextWander = std::min(nextWander, t + rng.range(0.6f, 1.5f));
            }
            if (t >= nextWander) pickWander();
            if (ringWatch && !ringWatchable()) {  // (it went: back to his own looking)
                ringWatch = false;
                nextWander = std::min(nextWander, t + 0.3);
            } else if (ringWatch && t - wanderG.t0 > wanderG.dur) {
                wanderG.to = ringTipLook();  // (there: his eyes creep along with it)
            }
            target = wander = wanderG.at(t);
            lg = &wanderG;
            target = target * (1.f - chillW);  // chilling: it settles to looking straight ahead
            wander = target;
        }
        wanderLast = autoMode && target.x == wander.x && target.y == wander.y && !(seq && seqLookOn) && !sn.down;
        if (!(seq && seqLookOn) && !autoMode) wanderG.go(target, target, t, 0.f);  // (restart from here later)
        if (len(target - lastTarget) > 0.004f) lookMovedAt = t;  // (a look under way: the pupils' own drift waits)
        lastTarget = target;
        {  // the reaction eases in once it arrives, and out on the way back
            const bool on = glanceOn && wanderLast && t >= glanceArrive && shown == PET_EXPR_NEUTRAL && !seq;
            glanceW += ((on ? 1.f : 0.f) - glanceW) * (1.f - std::exp(-dt / (on ? 0.3f : 0.4f)));
            static const float kRoll[6] = {0.f, 9.f, 3.f, 4.f, -3.f, 6.f};  // degrees of tilt toward what it's looking at, per reaction
            glanceRollNow = glanceW * kRoll[glanceMood] * glanceSide;
        }
        // Idle life, layered on top: a slow gaze drift, the pupils' little moves, a gentle pupil pulse and
        // the head moments.
        V2 drift;
        if (autoMode) {
            const float dA = p[P_MOTION_DRIFT];  // smooth, never-still gaze wander (mostly vertical)
            const float* ph = driftPhase;
            drift = {dA * 0.07f * (0.6f * std::sin(kTau * 0.19f * tw + ph[0]) + 0.4f * std::sin(kTau * 0.43f * tw + ph[1])),
                     dA * 0.17f *
                         (0.55f * std::sin(kTau * 0.31f * tw + ph[2]) + 0.3f * std::sin(kTau * 0.53f * tw + ph[3]) +
                          0.15f * std::sin(kTau * 0.97f * tw + ph[4]))};
            drift = drift * (1.f - 0.6f * chillW);
            if (t >= pwNext && t - lookMovedAt > 0.4) {  // the pupils' next little move (a look just landed: hold it first)
                const float a = p[P_MOTION_SACCADE] / 0.6f * lerpf(0.75f, 1.25f, feel.energy) * (1.f - 0.45f * relaxW) *
                                (1.f - 0.6f * chillW);
                pwFrom = pwBase;
                // (slow, small glides and long holds: quick little hops read as jitter on the screen)
                pwTo = rng.f01() < 0.2f ? V2{0.f, 0.f}
                                        : V2{clampf(rng.normal() * 0.07f, -0.16f, 0.16f),
                                             clampf(rng.normal() * 0.075f - 0.01f, -0.18f, 0.16f)} * a;
                pwT0 = t;
                pwDur = rng.range(0.55f, 1.1f) * (1.f + 0.5f * relaxW);
                pwNext = t + pwDur + rng.range(1.6f, 3.6f);
            }
            if (t >= nextPulse) {  // pupils gently stretch taller and back
                pulseTarget = pulseTarget > 0.5f ? 0.f : 1.f;
                nextPulse = t + rng.range(1.6f, 2.4f);
            }
            if (chillW > 0.3f) nextMoment = std::max(nextMoment, t + 2.0);  // no head tilts while chilling
            if (!asleep && dizzy < 0.05f && p[P_PERS_MOMENTS] > 0.f && nMoment == 0 && !seq && t >= nextMoment)
                startMoment();
        } else {
            if (pwTo.x != 0.f || pwTo.y != 0.f) {  // settle home
                pwFrom = pwBase;
                pwTo = {0.f, 0.f};
                pwT0 = t;
                pwDur = 0.09f;
            }
            pulseTarget = 0.f;
        }
        {  // ease along the current move; calmer while it's watching you
            const float s01 = clampf((t - pwT0) / std::max(pwDur, 1e-3f), 0.f, 1.f);
            const float pwTarget = (attending || sn.down) ? 0.35f : 1.f;
            pwScale += (pwTarget - pwScale) * (1.f - std::exp(-dt / 0.3f));
            // ...and even holding a spot they creep slowly, about 0.07 half-widths a second
            const float da = autoMode ? p[P_MOTION_SACCADE] / 0.6f : 0.f;
            const V2 creep{0.03f * da * std::sin(kTau * 0.37f * tw + driftPhase[1]),
                           0.035f * da * std::sin(kTau * 0.29f * tw + driftPhase[4])};
            pwBase = pwFrom + (pwTo - pwFrom) * (s01 * s01 * (3.f - 2.f * s01));
            pwNow = pwBase + creep;
        }
        if (nMoment) {
            const float mt = t - momentStart;
            while (iMoment < nMoment && mt >= moment[iMoment].at) {
                momRoll = moment[iMoment].roll;
                momYaw = moment[iMoment].yaw;
                momLean = moment[iMoment].lean;
                iMoment++;
            }
            if (iMoment >= nMoment) nMoment = 0;
        }
        extraRoll = 0.f;

        // The head aims at the target; the pupils lead it and settle home once
        // the head arrives. Expression LOOK_X/Y biases move only the pupils.
        // A mood's head and pupil offsets come from the eased pose, so a mood
        // change glides there instead of the pupils darting on the first frame.
        const Spring* pz = pose[1];
        // Pupils first: an everyday look is mostly the pupils, sliding over toward the rim, with the head
        // turning only a little after them; the further it looks, the more the head goes too, and a big
        // look (or a story's) turns it all the way
        float headShare = 1.f;
        if (!(seq && seqLookOn) && shown != PET_EXPR_ASLEEP && dizzy < 0.05f && t >= crossUntil)
            headShare = lerpf(0.32f, 0.9f, smooth01(0.5f, 1.05f, len(target)));
        const V2 fullT = target, lookOnly = target * (1.f - headShare);  // (the part the pupils do on their own)
        target = target * headShare;
        if (!(seq && seqLookOn)) target = clampDisk(target + sn.tilt * 0.75f, 1.2f);  // tipped: the head turns downhill, 3D (below)
        const V2 tiltEyes = (seq && seqLookOn) ? V2{} : sn.tilt * 0.7f;  // ...and the pupils roll further, to the low rim
        const V2 aim = target + drift + V2{pz[HEAD_X].y + perfOff[1][HEAD_X] + momYaw, pz[HEAD_Y].y + perfOff[1][HEAD_Y]};
        headTarget = clampDisk(aim, 1.2f);
        // Eyes lead the head: on a look, the eyes dart most of the way there at once
        // and the head turns after them (an alert pet more so; a lazy, slow look
        // hardly at all). Then, while it holds a look, every second or two a
        // micro-saccade (a pixel or two), and now and then a flick of the eyes to a
        // far corner and straight back, as if something caught its attention.
        V2 lead{};
        if (lg && lg->dur > 0.f && t >= lg->t0 && shown != PET_EXPR_ASLEEP) {  // (not before a blink-cut's jump)
            const float k = lerpf(0.45f, 0.85f, feel.energy) * (1.f - 0.5f * relaxW) * smooth01(1.8f, 0.6f, lg->dur);
            lead = (lg->to - fullT) * k;
        }
        if (autoMode && !asleep && t >= nextMicro) {
            nextMicro = t + rng.range(1.4f, 3.f) * lerpf(1.3f, 0.8f, feel.focus) * (1.f + 0.6f * relaxW) * (1.f + 1.5f * chillW);
            micro = {0.f, 0.f};  // (no micro-flicks of the eyes: they read as jitter; the slow drift keeps him alive)
        }
        if (!autoMode || asleep) micro = {0.f, 0.f};
        const bool fidgety = autoMode && !asleep && !seq && !sn.down && !attending && peek == PEEK_NONE && !listening &&
                             shown == PET_EXPR_NEUTRAL && relaxW < 0.5f;
        if (fidgety && t >= nextFidget) startFidget();
        if (!fidgety) nextFidget = std::max(nextFidget, t + 4.0);
        gazeTarget[0] = gazeTarget[1] =
            clampDisk(aim + lookOnly * 1.5f + tiltEyes + V2{pz[LOOK_X].y + perfOff[1][LOOK_X], pz[LOOK_Y].y + perfOff[1][LOOK_Y]} +
                          bitEyes() + lead + micro,
                      1.4f);
        if (t < fidgetUntil) gazeTarget[0] = gazeTarget[1] = fidget;  // (the eyes only: the head stays put)
        {  // two eyes, not a copy: on a quick sideways move the far eye follows a frame
           // behind and stops a hair short of the edge
            const V2 want[2] = {gazeTarget[0], gazeTarget[1]};
            const float dx = want[0].x - 0.5f * (gaze[0][0].y + gaze[1][0].y);
            if (std::fabs(dx) > 0.12f) {
                const int trail = dx > 0.f ? 0 : 1;  // looking right: the left eye trails
                gazeTarget[trail] = gazePrev[trail];
                if (std::fabs(gazeTarget[trail].x) > 0.35f) gazeTarget[trail].x *= 0.96f;
            }
            gazePrev[0] = want[0];
            gazePrev[1] = want[1];
        }
        if (listenBob > 0.001f)  // hearing you: the pupils bob along with your voice
            for (int e = 0; e < 2; e++) gazeTarget[e].y += 0.16f * listenBob * (0.65f + 0.35f * std::sin(tw * 17.f));
        if (autoMode)
            for (int e = 0; e < 2; e++)
                gazeTarget[e] = gazeTarget[e] + V2{0.035f * std::sin(kTau * 0.21f * tw + driftPhase[e] * 2.f),
                                                   0.03f * std::sin(kTau * 0.16f * tw + driftPhase[e + 2] * 2.f)};

        // Dizzy: the pupils circle in opposite directions and the head wobbles. It
        // spirals in over about 0.5 s and, when it wears off, winds down (smaller,
        // slower circles) over about 1.5 s, with a blink as he comes round, rather
        // than snapping straight back.
        const bool spinning = shown == PET_EXPR_DIZZY;
        if (spinning) dizzyBlinked = false;
        if (spinning && !wasSpinning && dizzy < 0.3f) {  // the moment it hits: a stretch up, the two eyes wobbling out of step
            bounce.v += 1.f;
            jel[0].v += 0.9f;
            jel[1].v -= 0.9f;
        }
        wasSpinning = spinning;
        // dizzy eases toward 1 while spinning (time constant 0.22 s) and back to 0 after (0.6 s).
        // The second is what sets how long the wind-down lasts.
        dizzy += ((spinning ? 1.f : 0.f) - dizzy) * (1.f - std::exp(-dt / (spinning ? 0.22f : 0.6f)));
        if (dizzy > 0.002f) {
            const float d = dizzy * dizzy * (3.f - 2.f * dizzy);
            const float speed = 0.3f + 0.7f * d;
            spinPh += dt * kTau * 1.4f * speed;
            wobblePh += dt * kTau * 0.7f * speed;
            swayPh += dt * kTau * 0.6f * speed;
            const V2 spinR = V2{std::cos(spinPh), std::sin(spinPh)} * 0.75f;
            const V2 spinL = V2{-std::cos(spinPh), std::sin(spinPh)} * 0.75f;
            gazeTarget[1] = gazeTarget[1] + (spinR - gazeTarget[1]) * d;
            gazeTarget[0] = gazeTarget[0] + (spinL - gazeTarget[0]) * d;
            headTarget = headTarget + (V2{std::cos(wobblePh), std::sin(wobblePh)} * 0.3f - headTarget) * d;
            extraRoll = 9.f * d * std::sin(swayPh);
        } else {
            dizzy = 0.f;
        }
        if (!spinning && !dizzyBlinked && dizzy < 0.45f) {  // coming round: one slow blink, then a shake of the head
            dizzyBlinked = true;
            if (!asleep && !seq && gExpr[shown].blinkRate > 0.f) {
                startBlink(0.08f, 1.25f);
                scheduleBlink(gExpr[shown].blinkRate);
            }
            if (!asleep && !seq) {
                const float sd = rng.f01() < 0.5f ? -1.f : 1.f;
                jolt(0.05f, 2.2f * sd, 0.f, -0.7f);
                jolt(0.18f, -3.f * sd, 0.f, 0.f);
                jolt(0.31f, 2.f * sd, 0.f, -0.4f);
                jolt(0.44f, -0.8f * sd, 0.f, 0.f);
                shiverUntil = t + 0.4f;  // and a little shiver to finish
                shiverAmt = 0.5f;
            }
        }
        joltStep();
        if (t < crossUntil) {  // poked on the nose: cross-eyed
            gazeTarget[1] = {-0.6f, -0.08f};
            gazeTarget[0] = {0.6f, -0.08f};
            headTarget = {0.f, -0.05f};
        }

        // A blink someone asked for (wantBlink) only happens when it won't look wrong: not just
        // after a face change, not within a second of the last one, not while the clock is showing.
        if (wantBlink) {
            wantBlink = false;
            if (autoMode && !seq && !asleep && gExpr[shown].blinkRate > 0.f && t - shownSince > 0.45f &&
                t - blinkStart > 1.f && peekK < 0.05f) {
                startBlink(0.f, 1.f);
                scheduleBlink(gExpr[shown].blinkRate);
            }
        }
        // The automatic blinks. Each face has its own rate and blink length (gExpr); tiredness makes
        // them slower and more frequent, relaxing makes them slower and rarer.
        if (autoMode && !seq && !asleep && !classicOn && t >= nextBlink) {
            const Expr& bx = gExpr[shown];
            if (bx.blinkRate <= 0.f || t - shownSince < 0.45f || peekK > 0.05f) {
                nextBlink = t + 0.3f;  // not now; check again shortly
            } else {
                const float tired = smooth01(0.55f, 0.1f, feel.energy);
                const bool rest = shown == PET_EXPR_NEUTRAL;  // at rest, the current mood flavours them (heavy when bored, say)
                const float mw = rest ? moodW[imood] : 0.f;
                startBlink(-1.f, bx.blinkSlow * (1.f + 0.45f * tired + 0.25f * relaxW) * lerpf(1.f, kMoodLook[imood].blinkSlow, mw));
                scheduleBlink(bx.blinkRate * lerpf(1.2f, 0.9f, feel.energy) * (1.f - 0.15f * relaxW) *
                              lerpf(1.f, kMoodLook[imood].blink, mw));
            }
        }
    }

    // The slide (the face swiped off one side and back in from the other). First a wind-up, a
    // small move the opposite way while squashed along the direction of travel. Then it
    // accelerates off the screen, smeared by its own velocity, stays gone for a beat, and comes
    // back in from the far side on a spring that overshoots a little and squashes as it lands.
    // Timings, in seconds: the wind-up, the trip out, and the pause off screen.
    static constexpr float kSlideWind = 0.22f, kSlideOut = 0.34f, kSlideGap = 0.3f;
    float slideFar() const { return 1.04f + std::max(slideReach, 0.6f); }  // the screen's edge plus the eyes' reach
    bool sliding() const { return reelOn || slideIn || (t - slideT0 >= 0.0 && t - slideT0 < kSlideWind + kSlideOut + kSlideGap); }
    void startSlide(V2 dir) {
        slideT0 = t;
        slideDir = dir;
        slideIn = false;
    }
    void slideBackNow() {  // cut the slide short: come straight back without the pause off screen
        if (!sliding() || slideIn) return;
        if (t - slideT0 < kSlideWind) {  // still on the screen: just settle back
            slideIn = true;
            slideX.reset(slideOff.x);
            slideY.reset(slideOff.y);
        } else {
            slideT0 = t - (kSlideWind + kSlideOut + kSlideGap);
        }
    }
    void slideStep(float dt) {
        const V2 prev = slideOff;
        float sqTo = 0.f;
        if (reelOn) {  // the boot's slot-machine reel drives the offset directly
            (void)prev;
            slideOff = {reelPos, reelY};
            slideVel = {reelVel, 0.f};
            slideSq.step(dt, 0.f, 3.4f, 0.3f);
            return;
        }
        if (!slideIn) {
            const float s = (float)(t - slideT0);
            if (s < 0.f || s > kSlideWind + kSlideOut + kSlideGap + 1.f) {
                slideOff = {0.f, 0.f};
            } else if (s < kSlideWind) {
                const float u = s / kSlideWind;
                slideOff = slideDir * (-0.07f * u * u * (3.f - 2.f * u));
                sqTo = 0.14f;
            } else if (s < kSlideWind + kSlideOut) {
                const float u = (s - kSlideWind) / kSlideOut;
                slideOff = slideDir * (-0.07f + (slideFar() + 0.07f) * u * u * u);  // cubic, so it accelerates away
            } else if (s < kSlideWind + kSlideOut + kSlideGap) {
                slideOff = slideDir * slideFar();
            } else {  // back in from the other side, already looking ahead
                slideIn = true;
                slideX.reset(-slideDir.x * slideFar());
                slideY.reset(-slideDir.y * slideFar());
                slideX.v = slideDir.x * 2.2f * slideFar();
                slideY.v = slideDir.y * 2.2f * slideFar();
            }
        }
        if (slideIn) {  // 1.7 Hz, damping 0.68: one small overshoot. Lower the damping for more bounce.
            slideX.step(dt, 0.f, 1.7f, 0.68f);
            slideY.step(dt, 0.f, 1.7f, 0.68f);
            slideOff = {slideX.y, slideY.y};
            if (dot(prev, slideDir) < 0.f && dot(slideOff, slideDir) >= 0.f) slideSq.v += 2.6f;  // the landing
            if (len(slideOff) < 0.002f && std::fabs(slideX.v) + std::fabs(slideY.v) < 0.02f) {
                slideIn = false;
                slideT0 = -100.0;
                slideOff = {0.f, 0.f};
            }
        }
        slideSq.step(dt, sqTo, 3.4f, 0.3f);
        slideVel = dt > 0.f ? (slideOff - prev) * (1.f / dt) : V2{0.f, 0.f};
    }

    void physics(float dt) {
        const float* p = P();
        slideStep(dt);
        // All the springs, once a frame. The gaze is quick and a little springy, so a new target
        // reads as a dart (most of it in a frame or two) that overshoots a hair and settles.
        // Alert eyes are crisp, tired ones slower and softer (the energy blend below).
        const float eyeF = p[P_MOTION_EYE] * lerpf(0.75f, 1.55f, feel.energy) * (1.f - 0.3f * relaxW);
        const float eyeZ = lerpf(0.8f, 0.6f, feel.energy);
        for (int e = 0; e < 2; e++) {
            gaze[e][0].step(dt, gazeTarget[e].x, eyeF, eyeZ);
            gaze[e][1].step(dt, gazeTarget[e].y, eyeF, eyeZ);
            // The pupils' inertia: they follow the eye they sit in a touch late and swing past a
            // little when it stops (5.5 Hz, damping 0.42).
            inert[e][0].step(dt, eyeC[e].x, 5.5f, 0.42f);
            inert[e][1].step(dt, eyeC[e].y, 5.5f, 0.42f);
        }
        head[0].step(dt, headTarget.x, p[P_MOTION_HEAD], p[P_MOTION_DAMPING]);
        head[1].step(dt, headTarget.y, p[P_MOTION_HEAD], p[P_MOTION_DAMPING]);
        const Expr& ex = gExpr[shown];
        // Expression changes take about 0.35 s at the default speed. Each pose channel's target is
        // eased first and then sprung, which gives an S-curve that starts and ends gently (a bare
        // spring jumps off the mark and then crawls in). The 1.3 keeps the overall timing the same
        // as before the easing was added; raise P_MOTION_EXPR to make every change quicker.
        const float tempo = autoMode ? lerpf(0.85f, 1.15f, feel.energy) : 1.f;
        const float fx = 1.6f * p[P_MOTION_EXPR] * std::sqrt(seq ? seqSpeed : ex.speed) * tempo * transSpeed;
        {  // (the change's own quickness and springiness wear off over about half a second)
            const float k = 1.f - std::exp(-dt / 0.45f);
            transSpeed += (1.f - transSpeed) * k;
            transZ += (0.72f - transZ) * k;
        }
        const float shiver = t < shiverUntil ? shiverAmt : 0.f;
        // Staggered rates read as organic: the lids lead, the shape follows, the pupils trail. There
        // are five rates in all (kRate, relative to fx), so their easing and spring constants are
        // worked out once each here rather than per channel.
        static constexpr float kRate[5] = {1.f, 0.5f, 1.15f, 0.75f, 2.f};
        float ease[5];
        SpringK sk[5][2];  // [rate][0: smooth, 1: the shape's springier one]
        for (int r = 0; r < 5; r++) {
            ease[r] = 1.f - std::exp(-dt * kTau * fx * kRate[r]);
            sk[r][0] = SpringK(fx * kRate[r], 0.95f);
            sk[r][1] = SpringK(fx * kRate[r], transZ);
        }
        for (int e = 0; e < 2; e++) {
            const float* tg = poseTgt[e];
            for (int c = 0; c < POSE_N; c++) {
                const float target = c == SHIVER ? std::max(tg[c], shiver) : tg[c];
                int r = 0;
                if (c == ROLL || c == HEAD_X) r = 1;  // big head moves, at half speed: about 1 s
                else if (c == LID_T || c == LID_B || c == LID_T_ANG || c == CHEV) r = 2;
                else if (c == PUPIL_SZ || c == LOOK_X || c == LOOK_Y) r = 3;
                else if (c == SHIVER) r = 4;
                float& goal = poseGoal[e][c];
                if (c == CHEV && chevHoldUntil > 0.0) {
                    if (t < chevHoldUntil) continue;  // (held as > < till the eyes are shut...)
                    pose[e][c].y = goal = target;  // (...then swapped in one go)
                    pose[e][c].v = 0.f;
                    if (e == 1) chevHoldUntil = -1.0;
                    continue;
                }
                if (t - shownSince >= exprLag[e] || c == SHIVER)  // (one eye a beat behind the other)
                    goal += (target - goal) * ease[r];
                // the eye's shape overshoots a little into a new mood and settles; the lids stay smooth
                const bool shape = c == SCALE_X || c == SCALE_Y || c == TILT || c == OFF_Y;
                pose[e][c].step(dt, goal, sk[r][shape ? 1 : 0]);
            }
        }
        perfStep(dt);
        floatK += ((sn.airborne && sn.flown ? 1.f : 0.f) - floatK) * (1.f - std::exp(-dt / 0.12f));
        bounce.step(dt, 1.f + 0.07f * floatK, 3.2f, 0.36f);
        surge.step(dt, 0.f, 2.2f, 0.55f);  // (a fresh surge of the feeling dies away in about half a second)  // (weightless in the air: a little stretched)
        remS.step(dt, remX, 7.f, 0.55f);
        if (jelAt >= 0.0 && t >= jelAt) {  // the second eye's pop, delivered a beat after the first
            jel[jelEye].v += jelAmt;
            jelAt = -1.0;
        }
        for (Spring& j : jel) j.step(dt, 1.f, 3.8f, 0.42f);  // (a little quicker: one eye is lighter)
        for (int e = 0; e < 2; e++) {  // each eye its own jelly: slightly different wobble
            slosh[e][0].step(dt, sloshDrive.x, e ? 3.7f : 4.1f, e ? 0.4f : 0.44f);
            slosh[e][1].step(dt, sloshDrive.y, e ? 4.1f : 3.7f, e ? 0.44f : 0.4f);
            V2 q{slosh[e][0].y, slosh[e][1].y};
            const float r = len(q), lim = 0.34f;
            if (r > lim) {  // past 0.34 face units: it bonks off the edge and bounces back
                const V2 n = q * (1.f / r);
                q = n * lim;
                const float vn = slosh[e][0].v * n.x + slosh[e][1].v * n.y;
                if (vn > 0.f) {
                    slosh[e][0].v -= 1.6f * vn * n.x;
                    slosh[e][1].v -= 1.6f * vn * n.y;
                }
                slosh[e][0].y = q.x;
                slosh[e][1].y = q.y;
            }
        }
        sloshZ.step(dt, sloshZDrive, 4.5f, 0.3f);
        sloshRoll.step(dt, sloshRollDrive, 2.4f, 0.32f);
        level.step(dt, sn.levelRoll, 1.3f, 0.6f);  // swings back level like a pendulum
        goo[0].step(dt, sn.googly.x, 3.5f, 0.35f);  // wobbly, like a googly eye
        goo[1].step(dt, sn.googly.y, 3.5f, 0.35f);
        pulse.step(dt, pulseTarget, 4.f, 1.f);
        purrK += ((shown == XP_PURR ? 1.f : 0.f) - purrK) * (1.f - std::exp(-dt / 0.35f));
        // Petted while purring: he tilts his head toward your finger (up to 9 degrees).
        const float nuzzleRoll = sn.down ? -9.f * purrK * clampf(sn.pos.x * 1.6f, -1.f, 1.f) : 0.f;
        roll.step(dt, momRoll + extraRoll + glanceRollNow + nuzzleRoll + (dancing ? danceRoll : 0.f), 1.6f, 0.9f);  // tilts take about 0.35 s
        const float nuzzle = sn.down && !asleep ? 1.f + 0.06f * smooth01(0.5f, 0.95f, trust()) * (1.f - grudgeW) : 1.f;
        lean.step(dt, momLean * nuzzle, 5.f, 0.75f);  // a trusting pet leans in (up to 6% bigger) under your finger
        battUi.step(dt, t < battUntil ? 1.f : 0.f, 2.6f, 0.72f);
        const float level = hasBattery() ? sn.battPct / 100.f : 1.f;
        // The battery liquid pours in (past its level and back, a slosh or two), stays while the
        // display is up, then drains away. It fills to the charge, with a sliver showing even at 0%.
        if (t < battUntil) battLvl.step(dt, std::max(clampf(level, 0.f, 1.f), 0.035f), 0.7f, 0.45f);
        else battLvl.step(dt, -0.1f, 0.8f, 1.f);
        if (battLvl.y < 0.f) battLvl.y = 0.f, battLvl.v = std::max(battLvl.v, 0.f);
        battFill = clampf(battLvl.y, 0.f, 1.f);
        stepBubbles(dt);
    }

    // A smooth little squash, 0.26 s long, as a mood change starts. It's a shape, not a velocity
    // kick, so it can't set the springs ringing. anticAmt is bigger before a pop.
    float anticipation() const {
        const float s = (t - anticAt) / 0.26f;
        if (s <= 0.f || s >= 1.f) return 0.f;
        const float q = std::sin(kPi * s);
        return anticAmt * q * q;
    }

    void updateBlink() {
        const float was = std::max(blink[0], blink[1]);
        for (int e = 0; e < 2; e++) blink[e] = blinkValue((t - blinkStart - blinkLag[e]) / blinkScale, blinkHold);
        if (was < 0.9f && std::max(blink[0], blink[1]) >= 0.9f) bounce.v -= 0.35f;  // the lids meet: a little squash
    }

    // --------------------------------------------------------------- style

    // Easing from one look to another (a style set with a transition time). Numbers glide
    // exponentially (morphRate is 4.6 / seconds, so they're 99% there on time), colours step
    // per channel and always move at least one level a frame so they can't stall, and shapes
    // and on/off toggles can't be blended, so they swap while the eyes are shut in a blink.
    void morph(float dt) {
        if (!morphing) return;
        const float k = 1.f - std::exp(-dt * morphRate);
        const bool swapNow = std::max(blink[0], blink[1]) > 0.85f || t > morphBlinkAt + blinkDur;
        bool done = true;
        for (int i = 0; i < P_COUNT; i++) {
            if (cur[i] == val[i]) continue;
            switch (kParams[i].type) {
                case PET_PARAM_FLOAT: {
                    cur[i] += (val[i] - cur[i]) * k;
                    const float eps = 1e-4f * std::max(1e-3f, kParams[i].max - kParams[i].min);
                    if (std::fabs(val[i] - cur[i]) < eps) cur[i] = val[i];
                    else done = false;
                    break;
                }
                case PET_PARAM_COLOR: {
                    const uint32_t a = (uint32_t)cur[i], b = (uint32_t)val[i];
                    uint32_t out = 0;
                    for (int sh = 0; sh <= 16; sh += 8) {
                        const int ca = (int)((a >> sh) & 255), cb = (int)((b >> sh) & 255);
                        int c = (int)std::lround(ca + (cb - ca) * k);
                        if (c == ca && ca != cb) c += cb > ca ? 1 : -1;
                        out |= (uint32_t)c << sh;
                    }
                    cur[i] = (float)out;
                    if (out != b) done = false;
                    break;
                }
                default:  // shapes and toggles: swapped mid-blink, or once the blink is over anyway
                    if (swapNow) cur[i] = val[i];
                    else done = false;
                    break;
            }
        }
        fullDirty = true;
        if (done) morphing = false;
    }

    // --------------------------------------------------------------- scene
    //
    // Once a frame buildScene turns the springs and poses into outlines in screen pixels: each
    // eye's body, lids, pupil and digits (buildEye), the fireworks (buildSky) and the
    // overlays (buildUi, buildLiquid). It also works out which boxes changed, so render only has
    // to redraw those.

    // While the ball of light is splitting into two eyes (or new eyes are melting together),
    // they're still joined. The left eye then draws the whole thing as one shape: its own
    // outline, the right eye's, and a neck between them, so there's no seam.
    void mergeEyes() {
        EyeScene &A = eye[0], &B = eye[1];
        auto area = [](const V2* q, int n) {
            float a = 0.f;
            for (int i = 0; i < n; i++) a += q[i].x * q[(i + 1) % n].y - q[(i + 1) % n].x * q[i].y;
            return a;
        };
        V2 ca{}, cb{};
        for (int i = 0; i < N_BODY; i++) ca = ca + A.body[i], cb = cb + B.body[i];
        ca = ca * (1.f / N_BODY);
        cb = cb * (1.f / N_BODY);
        float ra = 0.f, rb = 0.f;
        for (int i = 0; i < N_BODY; i++) ra += len(A.body[i] - ca), rb += len(B.body[i] - cb);
        ra /= N_BODY;
        rb /= N_BODY;
        const float wA = area(A.body, N_BODY);
        const bool flip = wA * area(B.body, N_BODY) < 0.f;  // all three must wind the same way, or overlaps cut holes
        for (int i = 0; i < N_BODY; i++) A.twin[i] = B.body[flip ? N_BODY - 1 - i : i];
        A.twinOn = true;
        // Where the neck meets an outline: the outline point in that direction from its centre
        // (the blobs aren't quite round, so a circle's point would miss).
        auto edge = [](const V2* q, V2 c, float ang) {
            const V2 d{std::cos(ang), std::sin(ang)};
            int best = 0;
            float bd = -2.f;
            for (int i = 0; i < N_BODY; i++) {
                const V2 v = q[i] - c;
                const float l = len(v), k = l > 1e-6f ? dot(v, d) / l : -1.f;
                if (k > bd) bd = k, best = i;
            }
            return q[best];
        };
        const float q = len(cb - ca) / std::max(ra + rb, 1e-3f);
        A.nNeck = blobNeck(ca, ra, cb, rb, 0.5f * (1.f - smooth01(0.8f, 1.25f, q)), A.neck, 13,
                           [&](int which, float ang) { return which ? edge(B.body, cb, ang) : edge(A.body, ca, ang); });
        if (A.nNeck && area(A.neck, A.nNeck) * wA < 0.f) std::reverse(A.neck, A.neck + A.nNeck);
        Contour tc{A.twin, N_BODY}, nc{A.neck, A.nNeck};
        Box bb = unite(A.box, contourBounds(&tc, 1));
        if (A.nNeck) bb = unite(bb, contourBounds(&nc, 1));
        A.box = intersect(Box{bb.x0 - 1, bb.y0 - 1, bb.x1 + 1, bb.y1 + 1}, Box{0, 0, W, H});
        A.on = !A.box.empty();
        B.on = false;
    }

    void buildScene() {
        bumpShapeGeneration();  // any bounds cached for last frame's shapes are stale now
        const float* p = P();
        Projector pr;
        const float yawMax = p[P_D3_YAW] * kDeg, pitchMax = p[P_D3_PITCH] * kDeg;
        const float yaw = clampf(head[0].y, -1.3f, 1.3f) * yawMax;
        const float pitch = clampf(head[1].y, -1.3f, 1.3f) * pitchMax;
        pr.R = p[P_D3_RADIUS];
        pr.F = 1.6f / std::max(p[P_D3_PERSPECTIVE], 0.02f);
        pr.travel = p[P_D3_TRAVEL];
        pr.cyw = std::cos(yaw);
        pr.syw = std::sin(yaw);
        pr.cpt = std::cos(pitch);
        pr.spt = std::sin(pitch);
        pr.shift = pr.raw(0.f, 0.f, 0.f, true) - pr.raw(0.f, 0.f, 0.f, false);
        pr.cx = (float)W * 0.5f;
        pr.cy = (float)H * 0.5f;
        pr.turn = turn;
        pr.sw = (float)W;
        pr.sh = (float)H;
        const float sk = std::max(stageKk, 0.05f);  // the stage shrinks when sharing the screen with a friend, or visiting one
        pr.scale = (float)std::min(W, H) * 0.5f * sk;
        pr.post = slideOff + stageP * (1.f / sk);

        // Squash and stretch, all in one matrix S: along the head's motion first, then the extras.
        const V2 hv{head[0].v * yawMax * pr.R * pr.travel, head[1].v * pitchMax * pr.R * pr.travel};
        Mat2 S = velocityStretch(hv, 0.1f * p[P_MOTION_STRETCH], 0.22f);
        if (len(stageVel) > 0.05f)  // leaping about with a friend: stretched along the way it's going
            S = mul(velocityStretch(stageVel, 0.045f * p[P_MOTION_STRETCH], 0.35f), S);
        if (std::fabs(pressSq.y) > 1e-4f)  // pressed up against a friend: squished narrow, bulging tall
            S = mul(axisScale(V2{1.f, 0.f}, 1.f - pressSq.y, 1.f + 0.7f * pressSq.y), S);
        if (slideIn || len(slideOff) > 1e-4f || std::fabs(slideSq.y) > 1e-4f)  // sliding: a smear, and squash on the wind-up and landing
            S = mul(mul(velocityStretch(slideVel, 0.03f * p[P_MOTION_STRETCH], reelOn ? 0.2f : 0.4f),  // less on the boot reel, or the eyes overlap
                        axisScale(slideDir, 1.f - slideSq.y, 1.f + 0.5f * slideSq.y)),
                    S);
        const float breath = std::sin(breathPh) * p[P_MOTION_BREATH] * (1.f + 0.35f * relaxW);  // relaxed: slower, deeper
        const float ek = custQuietK();  // (a made pose or clip: only its own roll and lean, none of his)
        const float rollRad = ((roll.y + level.y + sloshRoll.y) * (1.f - ek) + pose[1][ROLL].y + perfOff[1][ROLL] + custAdd[1][ROLL]) * kDeg;
        const float leanK = lerpf(lean.y, 1.f, ek) * (pose[1][LEAN].y + perfOff[1][LEAN] + custAdd[1][LEAN]);

        Box all;
        for (int e = 0; e < 2; e++) {
            buildEye(e, pr, S, breath, rollRad, leanK);
            if (!(revealing() && bootTuck <= 0.f)) all = unite(all, eye[e].box);  // tucked away in the boot: not drawn, so nothing to redraw
        }
        if (blob.on && blob.merged) mergeEyes();
        if (sliding()) {  // how far the eyes reach along the slide direction, either side (face units), for slideFar
            float reach = 0.f;
            for (int e = 0; e < 2; e++)
                for (int i = 0; i < N_BODY; i++) {
                    const V2 b = pr.upright(eye[e].body[i]);
                    const V2 q = V2{(b.x - pr.cx) / pr.scale, (pr.cy - b.y) / pr.scale} - slideOff;
                    reach = std::max(reach, std::fabs(dot(q, slideDir)));
                }
            slideReach = reach;
        }
        if (guest)
            for (int e = 0; e < 2; e++) all = unite(all, guest->eye[e].box);  // a visiting friend's eyes
        buildSky(pr);
        if (ui.nFw) all = unite(all, ui.skyBox);
        wxPr = pr;
        buildUi(pr);
        buildRing(pr);  // (on its own: only what it changed)
        if (!ringDirty.empty()) dirty = unite(dirty, ringDirty);
        if (ui.on) {
            // (just the stopwatch up, running: only its changed figures; anything else about, all of it)
            const bool tight = ui.swTight && !ui.nSparkle && !ui.nHeart && !ui.liq && !ui.nWx && ui.orbA <= 0.f && !slime.on &&
                               !ui.nFw;
            all = unite(all, tight ? intersect(ui.swTightBox, ui.box) : ui.box);
            // (and the first frame it's not: all of where it was, as it may move off that now)
            if (!tight) all = unite(all, ui.swHeldBox);
            ui.swHeldBox = tight ? ui.box : Box{};
        } else {
            all = unite(all, ui.swHeldBox);
            ui.swHeldBox = Box{};
        }
        if (!pixelStyle()) {  // (pixels: buildPixel says what changed)
            dirty = unite(dirty, unite(all, prevBox));
            dirtyLiq = unite(dirtyLiq, unite(ui.liqBox, prevLiq));
            for (int i = 0; i < kBubN; i++) dirtyBub[i] = unite(dirtyBub[i], unite(ui.bubBox[i], prevBub[i]));
        }
        prevBox = all;
        prevLiq = ui.liqBox;
        for (int i = 0; i < kBubN; i++) prevBub[i] = ui.bubBox[i];
    }

    // The fireworks. Each rocket is a spark with a tail, climbing and slowing to a stop. Each burst
    // is a ring of streaks flying out, slowing, drooping and fading, with a flash in the middle as
    // it bangs. The willow kind (f.kind) has fewer sparks that droop further, linger longer and
    // glitter as they go. Rocket and burst timings are the life, tau (how quickly the sparks slow)
    // and g (how hard they droop) below.
    void buildSky(const Projector& pr) {
        ui.nFw = 0;
        Box box;
        auto toPx = [&](V2 f) { return pr.turned(V2{pr.cx + f.x * pr.scale, pr.cy - f.y * pr.scale}); };
        auto comet = [&](V2* out, V2 p, V2 d, float r, float tail) {  // a hexagonal dot with a tail back along -d
            const V2 n{-d.y, d.x};
            out[0] = toPx(p + d * r);
            out[1] = toPx(p + d * (0.5f * r) + n * (0.87f * r));
            out[2] = toPx(p - d * (0.5f * r) + n * (0.87f * r));
            out[3] = toPx(p - d * (r + tail));
            out[4] = toPx(p - d * (0.5f * r) - n * (0.87f * r));
            out[5] = toPx(p + d * (0.5f * r) - n * (0.87f * r));
        };
        auto perp = [](V2 a, V2 b) {  // the unit normal to the way from b to a
            const V2 d = a - b;
            const float l = len(d);
            return l > 1e-5f ? V2{-d.y / l, d.x / l} : V2{0.f, 0.f};
        };
        for (const Firework& f : fireworks) {
            const float age = (float)(t - f.born), life = f.kind ? 2.1f : 1.5f;
            if (age < 0.f || age >= f.rise + life || ui.nFw >= UiScene::kFwLive) continue;
            const int s = ui.nFw++;
            V2* out = ui.fw[s];
            ui.fwFlashA[s] = 0.f;
            if (age < f.rise) {  // the rocket
                const float u = age / f.rise, e = 1.f - (1.f - u) * (1.f - u);
                const V2 dv = f.at - f.from, d = dv * (1.f / std::max(len(dv), 1e-4f));
                comet(out, f.from + dv * e, d, 0.016f, 0.03f + 0.15f * (1.f - u));
                ui.fwN[s] = 1;
                ui.fwA[s] = std::min(1.f, age / 0.1f);
                ui.fwCol[s] = -1;
            } else {  // the burst: each spark a streak along the path it has come, curving as it droops
                const float a = age - f.rise, k = a / life;
                const int n = f.kind ? 16 : UiScene::kFwSparks;
                const float tau = f.kind ? 0.42f : 0.34f, g = f.kind ? 0.2f : 0.08f, trail = f.kind ? 0.45f : 0.2f;
                const float r = 0.016f * (1.f - 0.5f * k) * (f.size > 0.5f ? 1.15f : 1.f);
                for (int j = 0; j < n; j++) {
                    // two random numbers per spark, hashed from the seed so every frame agrees
                    uint32_t h = (f.seed + (uint32_t)j * 0x9E3779B9u) * 2654435761u;
                    const float j1 = (float)(h >> 8) / 16777216.f;
                    h = h * 1664525u + 1013904223u;
                    const float j2 = (float)(h >> 8) / 16777216.f;
                    const float an = f.spin + kTau * ((float)j + 0.35f * (j1 - 0.5f)) / (float)n, sp = f.size * (0.8f + 0.2f * j2);
                    const V2 dir{std::cos(an), std::sin(an)};
                    auto at = [&](float tt) {
                        tt = std::max(tt, 0.f);
                        return f.at + dir * (sp * (1.f - std::exp(-tt / tau))) - V2{0.f, g * tt * tt};
                    };
                    const V2 p = at(a), m = at(a - 0.5f * trail), q = at(a - trail), ahead = at(a + 0.02f);
                    V2 nh = perp(ahead, p), nm = perp(p, q);
                    if (nh.x == 0.f && nh.y == 0.f) nh = V2{-dir.y, dir.x};
                    if (nm.x == 0.f && nm.y == 0.f) nm = nh;
                    const V2 d{nh.y, -nh.x};
                    V2* o = out + 6 * j;  // the head round at the front, then back along its path to a point
                    o[0] = toPx(p + d * r);
                    o[1] = toPx(p + nh * r);
                    o[2] = toPx(m + nm * (0.45f * r));
                    o[3] = toPx(q);
                    o[4] = toPx(m - nm * (0.45f * r));
                    o[5] = toPx(p - nh * r);
                }
                ui.fwN[s] = n;
                // fades over the second half of its life; a willow glitters once it's 40% through
                ui.fwA[s] = (1.f - smooth01(0.5f, 1.f, k)) * (f.kind && k > 0.4f ? 0.7f + 0.3f * std::sin(55.f * a) : 1.f);
                ui.fwCol[s] = f.col;
                if (a < 0.1f) {  // the flash: 0.1 s, a 12-sided disc swelling as it fades
                    const float fr = (0.02f + 0.045f * std::sqrt(a / 0.1f)) * f.size / 0.4f;
                    for (int c = 0; c < 12; c++) {
                        const float qa = kTau * (float)c / 12.f;
                        ui.fwFlash[s][c] = toPx(f.at + V2{std::cos(qa), std::sin(qa)} * fr);
                    }
                    ui.fwFlashA[s] = 1.f - a / 0.1f;
                    const Contour fc{ui.fwFlash[s], 12};
                    box = unite(box, contourBounds(&fc, 1));
                }
            }
            const Contour cs{out, 6 * ui.fwN[s]};  // all its sparks as one contour, just for the bounds
            box = unite(box, contourBounds(&cs, 1));
        }
        ui.skyBox = intersect(Box{box.x0 - 2, box.y0 - 2, box.x1 + 2, box.y1 + 2}, Box{0, 0, W, H});
    }

    // The power-on's flat shapes, until the ring's ends have gathered and the eyes take over (kPowerOn):
    // the speck, the pop, the little Saturn and the snap. (The prototype's timings and sizes, in face
    // units: 233 of its pixels to one.) The ring is a band along a tilted ellipse, worked out along its
    // length, not per pixel: a disc at each sample and a quad between neighbours (filled each on its own and
    // united, so they can overlap any which way), the back half before the planet and the front half
    // after it. They're drawn on the ball like the eyes (through the head's turn), so the ring's ends are
    // just where the eyes take over from them.
    // The pictures (the time, the timer, the stopwatch, muted, the little tools) are flat shapes in
    // buildPowerOn's layers: the eyes blink shut and vanish, and it pops out of the middle
    bool pictureShowing() const { return picture != PEEK_NONE && clockMorph > 0.f && !pixelStyle(); }
    static constexpr float kToolPop = 0.3f;  // (how far the eyes have gone, blinking shut, when it pops out)

    // Flat shapes in layers (see UiScene): the power-on's speck, pop and little Saturn, and the little tools
    // (a die, a coin, a tick, a cross). The tools stand level in the middle, still while the head moves.
    void buildPowerOn(const Projector& pr, Box& box) {
        ui.nPwrPts = ui.nPwrCs = ui.nPwrLayers = 0;
        const bool hadSw = ui.swPrevN >= 0;
        ui.swTight = false;
        ui.swTightBox = Box{};
        if (!hadSw || picture != PEEK_STOPWATCH) ui.swPrevN = -1;
        const float ti = bt();
        const bool pwr = seq == kPowerOn && plan == &kPowerPlan && ti >= kPwrSpeck && ti < kPwrGathered;
        const bool tool = !pwr && pictureShowing();  // (a picture: flat, level, still)
        if (!pwr && !tool) return;
        const float pxPer = pr.scale;  // (pixels to a face unit: how many points a round shape needs)
        auto toPx = [&](V2 f) {  // (the tools: flat, no 3D or head roll)
            return tool ? pr.turned(V2{pr.cx + f.x * pr.scale, pr.cy - f.y * pr.scale}) : pr.toPixel(f, 0.f);
        };
        const float* p = P();
        const V2 o{0.f, p[P_LAYOUT_Y]};  // the middle, between the eyes
        const RGB white{0.96f, 0.97f, 1.f}, ecol = unpack(p[P_EYE_COLOR]), bg = unpack(p[P_BG_COLOR]);
        // his second colour, the pupils', for the little parts (colons, dots, a switch's knob): two-tone like his
        // eyes. Lifted toward the eyes' if it's too close to the screen to see
        const RGB acc = [&] {
            const RGB pc = unpack(p[P_PUPIL_COLOR]);
            auto lum = [](RGB c) { return 0.2126f * c.r + 0.7152f * c.g + 0.0722f * c.b; };
            for (int i = 0; i <= 10; i++) {
                const float m = 0.1f * (float)i;
                const RGB c{lerpf(pc.r, ecol.r, m), lerpf(pc.g, ecol.g, m), lerpf(pc.b, ecol.b, m)};
                if (std::fabs(lum(c) - lum(bg)) >= 0.16f || i == 10) return c;
            }
            return ecol;
        }();
        constexpr float kU = 1.f / 233.f;  // (one of the prototype's pixels)
        // A shape's centre goes through the projection; its outline is laid round it flat, by how a step in face
        // units moves on screen here (it's all small and near the middle: the same to a hair, for far less work)
        const V2 p0 = toPx(o), jx = (toPx(o + V2{0.01f, 0.f}) - p0) * 100.f, jy = (toPx(o + V2{0.f, 0.01f}) - p0) * 100.f;
        auto off = [&](V2 v) { return jx * v.x + jy * v.y; };
        static const struct Circle64 {  // a disc's outline uses every 8th, 4th or 2nd of these, or all of them
            V2 v[64];
            Circle64() {
                for (int i = 0; i < 64; i++) v[i] = {std::cos(kTau * (float)i / 64.f), std::sin(kTau * (float)i / 64.f)};
            }
        } kC64;
        auto mixc = [](RGB a, RGB b, float m) { return RGB{lerpf(a.r, b.r, m), lerpf(a.g, b.g, m), lerpf(a.b, b.b, m)}; };
        auto ease = [](float u, float k) { return 1.f - std::pow(1.f - clampf(u, 0.f, 1.f), k); };
        auto settle = [](float x, float k, float w) { return x < 0.f ? 1.f : std::exp(-k * x) * std::cos(w * x); };  // a damped spring, from 1 to 0
        // Starts a new layer; the parts added after this belong to it. False if it wouldn't show.
        auto layer = [&](RGB col, float a, bool uni) {
            if (a <= 0.003f || ui.nPwrLayers >= UiScene::kPwrLayers) return false;
            ui.pwrLayer[ui.nPwrLayers++] = {ui.nPwrCs, 0, col, std::min(a, 1.f), uni ? UiScene::kPwrUnion : UiScene::kPwrFill,
                                            Box{}, 0.f, 0.f, 0.f, 0.f};
            return true;
        };
        // A layer that's a plain disc (r0 = 0) or ring, drawn row by row (kPwrRound).
        auto roundShape = [&](V2 c, float r0, float r1, RGB col, float a) {
            if (a <= 0.003f || r1 <= 0.f || ui.nPwrLayers >= UiScene::kPwrLayers) return;
            const V2 at = toPx(c);
            const float R0 = r0 * pxPer, R1 = r1 * pxPer;
            const Box b{(int)std::floor(at.x - R1) - 1, (int)std::floor(at.y - R1) - 1, (int)std::ceil(at.x + R1) + 2,
                        (int)std::ceil(at.y + R1) + 2};
            ui.pwrLayer[ui.nPwrLayers++] = {ui.nPwrCs, 0, col, std::min(a, 1.f), UiScene::kPwrRound, b, at.x, at.y, R0, R1};
        };
        auto part = [&](int n) -> V2* {  // room for an n-point outline in the newest layer (nullptr if full)
            if (!ui.nPwrLayers || ui.nPwrCs >= UiScene::kPwrParts || ui.nPwrPts + n > UiScene::kPwrPts) return nullptr;
            V2* out = ui.pwrPts + ui.nPwrPts;
            ui.pwrCs[ui.nPwrCs++] = {out, n};
            ui.nPwrPts += n;
            ui.pwrLayer[ui.nPwrLayers - 1].nc++;
            return out;
        };
        // an oval round `at` (pixels), its two radii ux, uy (pixels); rp: how big it is, for how many points
        auto oval = [&](V2 at, V2 ux, V2 uy, float rp) {
            const int step = rp < 5.f ? 8 : rp < 14.f ? 4 : (rp < 40.f && !tool) ? 2 : 1, n = 64 / step;
            V2* out = part(n);
            if (!out) return;
            for (int i = 0; i < n; i++) out[i] = at + ux * kC64.v[i * step].x + uy * kC64.v[i * step].y;
        };
        auto disc = [&](V2 c, float r) {
            if (r > 0.f) oval(toPx(c), jx * r, jy * r, r * pxPer);
        };
        auto quad = [&](V2 a, V2 na, float ra, V2 b, V2 nb, float rb) {  // a stretch of band, a to b (normals, half widths)
            V2* out = part(4);
            if (!out) return;
            const V2 pa = toPx(a), pb = toPx(b), da = off(na * ra), db = off(nb * rb);
            out[0] = pa + da;
            out[1] = pb + db;
            out[2] = pb - db;
            out[3] = pa - da;
        };

        // ---- the little Saturn: its ring's back half, the planet, the dark gap where the front half crosses
        // it, the front half. Laid out round pc, S times its size and squashed to sy tall (a coin, turning).
        // The ring is two arcs (each ah either side of spin, spin + pi; ah pi/2 and it's whole), wBase wide
        // and fat in the middle (the power-on's blobs, gathering).
        struct Sat {
            V2 pc;
            float S, sy, rad, q, tilt, spin, ah, wBase, fat, pr, ringA, planetA;
            RGB pcol, rc, gapCol;
        };
        auto saturn = [&](const Sat& A) {
            const V2 P0 = toPx(A.pc);
            auto at = [&](V2 l) { return P0 + off(V2{l.x * A.S, l.y * A.S * A.sy}); };  // (round pc, face units, to pixels)
            auto sdisc = [&](V2 l, float r) {
                if (r > 0.f) oval(at(l), jx * (r * A.S), jy * (r * A.S * A.sy), r * A.S * pxPer);
            };
            auto squad = [&](V2 a, V2 na, float ra, V2 b, V2 nb, float rb) {
                V2* out = part(4);
                if (!out) return;
                out[0] = at(a + na * ra);
                out[1] = at(b + nb * rb);
                out[2] = at(b - nb * rb);
                out[3] = at(a - na * ra);
            };
            const float ct = std::cos(A.tilt), st = std::sin(A.tilt);
            // where the ring is at angle th (in its own plane; sin th > 0: the near half, in front), and across it
            auto ringAt = [&](float th, V2* rp, V2* nrm) {
                const float ex = A.rad * std::cos(th), ey = A.rad * A.q * std::sin(th);
                *rp = V2{ct * ex - st * ey, -(st * ex + ct * ey)};  // (its plane's y runs down the screen)
                const float dx = -A.rad * std::sin(th), dy = A.rad * A.q * std::cos(th);
                const float tx = ct * dx - st * dy, ty = -(st * dx + ct * dy), l = std::sqrt(tx * tx + ty * ty);
                *nrm = l > 1e-6f ? V2{-ty / l, tx / l} : V2{0.f, 1.f};
            };
            auto width = [&](float u) {  // (fat in the middle as it gathers: the blob)
                return A.wBase + A.fat * (1.f - 0.75f * u * u * clampf(A.ah / 0.7f, 0.f, 1.f));
            };
            struct Sample {
                V2 at, n;
                float th, r;
                bool front;
            };
            constexpr int kSam = 17;
            Sample sam[2][kSam];
            int ns[2] = {0, 0};
            const bool showRing = A.ringA > 0.003f;
            for (int a = 0; showRing && a < 2; a++) {
                const float c = A.spin + kPi * (float)a;
                const int n = A.ah > 1e-4f ? std::min(kSam, 1 + std::max(1, (int)std::ceil(2.f * A.ah / (kPi / 16.f)))) : 1;
                for (int i = 0; i < n; i++) {
                    Sample& s = sam[a][i];
                    s.th = n > 1 ? c - A.ah + 2.f * A.ah * (float)i / (float)(n - 1) : c;
                    ringAt(s.th, &s.at, &s.n);
                    s.r = 0.5f * width(A.ah > 1e-4f ? (s.th - c) / A.ah : 0.f);
                    s.front = n == 1 || std::sin(s.th) > 0.f;  // (a gathered blob is in front)
                }
                ns[a] = n;
            }
            auto band = [&](bool front) {  // one half of the ring: a disc at each sample, quads between them
                for (int a = 0; a < 2; a++)
                    for (int i = 0; i < ns[a]; i++) {
                        const Sample& s = sam[a][i];
                        if (s.front == front) sdisc(s.at, s.r);
                        if (i + 1 < ns[a] && (std::sin(0.5f * (s.th + sam[a][i + 1].th)) > 0.f) == front)
                            squad(s.at, s.n, s.r, sam[a][i + 1].at, sam[a][i + 1].n, sam[a][i + 1].r);
                    }
            };
            if (showRing && layer(A.rc, A.ringA, true)) band(false);
            const bool planet = A.pr * A.S > 0.3f * kU;
            if (planet) {
                if (A.sy > 0.999f) roundShape(A.pc, 0.f, A.pr * A.S, A.pcol, A.planetA);  // (worked out exactly)
                else if (layer(A.pcol, A.planetA, false)) sdisc(V2{0.f, 0.f}, A.pr);
            }
            if (showRing && planet && layer(A.gapCol, A.ringA, true)) {
                // the thin dark gap where the front half crosses the planet: the front band a little wider,
                // along the stretch over the planet (finer samples there, so it reaches the planet's edge)
                const float gapR = 2.5f * kU;
                for (int a = 0; a < 2; a++) {
                    if (ns[a] < 2) continue;
                    const float th0 = sam[a][0].th, th1 = sam[a][ns[a] - 1].th, c = A.spin + kPi * (float)a;
                    constexpr int kG = 40;
                    bool had = false;
                    V2 pAt, pN;
                    float pR = 0.f;
                    for (int i = 0; i <= kG; i++) {
                        const float th = th0 + (th1 - th0) * (float)i / (float)kG;
                        V2 rp, nrm;
                        ringAt(th, &rp, &nrm);
                        const float r = 0.5f * width(A.ah > 1e-4f ? (th - c) / A.ah : 0.f) + gapR;
                        const bool in = std::sin(th) > 0.f && len(rp) < A.pr + 0.5f * r;
                        if (in) {
                            sdisc(rp, r);
                            if (had) squad(pAt, pN, pR, rp, nrm, r);
                        }
                        had = in;
                        pAt = rp;
                        pN = nrm;
                        pR = r;
                    }
                }
            }
            if (showRing && layer(A.rc, A.ringA, true)) band(true);
        };

        if (tool) {
            // ---- the little tools. They spring out of the middle as the eyes blink shut and vanish (from
            // toolPopT), overshooting a little; and going, swell a hair and shrink away before the eyes are back
            const float tp = (float)(t - toolPopT), tt = (float)(t - peekStart);
            // it springs out of the middle as the eyes go, overshooting a little (and fading in quickly);
            // going, it swells a hair and shrinks away before the eyes are back
            float K = tp > 0.9f ? 1.f : 1.f - settle(tp, 9.f, 16.f), A = smooth01(0.f, 0.12f, tp);
            if (toolLeaving) {
                const float u = clampf((1.f - clockMorph) / 0.55f, 0.f, 1.f);
                K *= (1.f - u) * (1.f - u) * (1.f + 3.2f * u);
                A *= 1.f - smooth01(0.6f, 1.f, u);
            }
            const bool figs = picture == PEEK_STOPWATCH || digitPicture(picture) || picture == PEEK_ALARMS || picture == PEEK_MAZE;
            if (figs) {  // (the figures are drawn on one at a time instead; only a last fade for them all)
                K = 1.f, A = toolLeaving ? 1.f - smooth01(0.85f, 1.f, clampf((1.f - clockMorph) / 0.55f, 0.f, 1.f)) : 1.f;
            }
            const bool introDone = tp > 1.4f;
            const RGB dark = mixc(ecol, bg, 0.6f), seam = mixc(ecol, bg, 0.8f);
            auto popK = [](float, float) { return 1.f; };
            auto toP = [&](V2 f) { return toPx(f); };
            // a round-ended stroke a to b, w either side (face units)
            constexpr int kCap = 10;
            auto capsule = [&](V2 a, V2 b, float w) {
                const V2 dv = b - a;
                const float l = len(dv);
                const V2 d = l > 1e-6f ? dv * (1.f / l) : V2{1.f, 0.f}, n{-d.y, d.x};
                V2* out = part(2 * kCap);
                if (!out) return;
                for (int j = 0; j < kCap; j++) {
                    const float an = -0.5f * kPi + kPi * (float)j / (float)(kCap - 1), ca = std::cos(an), sa = std::sin(an);
                    out[j] = toP(b + (d * ca + n * sa) * w);
                    out[kCap + j] = toP(a - (d * ca + n * sa) * w);
                }
            };
            // a band along an arc of an oval (centre c, radii rx ry, a0 to a1 degrees), w either side; round ends
            auto arcBand = [&](V2 c, float rx, float ry, float a0, float a1, float w, bool caps) {
                const int n = std::max(4, (int)std::ceil(std::fabs(a1 - a0) / 9.f) + 1);
                const int nc = caps ? kCap - 2 : 0;
                V2* out = part(2 * n + 2 * nc);
                if (!out) return;
                const float sg = a1 >= a0 ? 1.f : -1.f;
                auto at = [&](int i, V2* P, V2* T, V2* N) {
                    const float an = (a0 + (a1 - a0) * (float)i / (float)(n - 1)) * kDeg;
                    *P = c + V2{rx * std::cos(an), ry * std::sin(an)};
                    V2 tg{-rx * std::sin(an) * sg, ry * std::cos(an) * sg};
                    const float tl = std::max(len(tg), 1e-6f);
                    *T = tg * (1.f / tl);
                    *N = V2{T->y, -T->x};
                };
                int m = 0;
                V2 P, T, N;
                for (int i = 0; i < n; i++) {
                    at(i, &P, &T, &N);
                    out[m++] = toP(P + N * w);
                }
                for (int j = 1; j <= nc; j++) {  // (round the end)
                    const float ph = kPi * (float)j / (float)(nc + 1);
                    out[m++] = toP(P + (N * std::cos(ph) + T * std::sin(ph)) * w);
                }
                for (int i = n - 1; i >= 0; i--) {
                    at(i, &P, &T, &N);
                    out[m++] = toP(P - N * w);
                }
                for (int j = 1; j <= nc; j++) {  // (and the start)
                    const float ph = kPi * (float)j / (float)(nc + 1);
                    out[m++] = toP(P - (N * std::cos(ph) + T * std::sin(ph)) * w);
                }
            };
            // one of the clock's chunky digits, sz tall, its middle at `at`
            auto strokeLen = [](const GlyphStroke& g) {
                return g.arc ? std::fabs(g.f - g.e) * kDeg * 0.5f * (g.c + g.d) : len(V2{g.c - g.a, g.d - g.b});
            };
            auto glyph = [&](int d, V2 at, float sz, float drawn = 1.f) {
                if (d < 0 || d > 10 || sz <= 1e-4f || drawn <= 0.f) return;
                const float w = glyphR(d) * sz;
                float total = 0.f, acc = 0.f;
                for (int s2 = 0; s2 < kGlyphN[d]; s2++) total += strokeLen(kGlyph[d][s2]);
                const float D = drawn * total;
                for (int s2 = 0; s2 < kGlyphN[d]; s2++) {
                    const GlyphStroke& g = kGlyph[d][s2];
                    const float L = strokeLen(g), fr = drawn >= 1.f ? 1.f : clampf((D - acc) / std::max(L, 1e-6f), 0.f, 1.f);
                    acc += L;
                    if (fr <= 0.f) break;
                    if (!g.arc) {
                        const V2 a = at + V2{g.a, g.b} * sz, b = at + V2{g.c, g.d} * sz;
                        capsule(a, a + (b - a) * fr, w);
                        continue;
                    }
                    const V2 c = at + V2{g.a, g.b} * sz;
                    if (fr >= 1.f && std::fabs(g.f - g.e) >= 359.f) {  // a whole loop: two halves, overlapping a little
                        arcBand(c, g.c * sz, g.d * sz, g.e - 5.f, g.e + 185.f, w, false);
                        arcBand(c, g.c * sz, g.d * sz, g.e + 175.f, g.e + 365.f, w, false);
                    } else {
                        arcBand(c, g.c * sz, g.d * sz, g.e, g.e + (g.f - g.e) * fr, w, true);
                    }
                }
            };
            // how figure i of n comes in (and goes): drawn on like a fat pen stroke, one after another, as it glides
            // out of where its eye was (m 0 there, 1 in its place); going, it un-draws, drifting back to the eye
            struct FigIn { float m, drawn; };
            auto figIn = [&](int i, int n) {
                const float s = tp - 0.07f * (float)i;
                FigIn f{1.f, s <= 0.f ? 0.f : ease(s / 0.42f, 2.4f)};  // (just drawn on, in its place)
                if (toolLeaving) {  // (last in, first out)
                    const float q = 0.12f, ul = clampf((1.f - clockMorph) / 0.55f * (1.f + q * (float)(n - 1)) - q * (float)(n - 1 - i), 0.f, 1.f);
                    f.drawn *= 1.f - ease(ul, 1.6f);
                }
                return f;
            };
            auto figK = [](const FigIn& f) { (void)f; return 1.f; };
            const float eyeX = 0.5f * p[P_LAYOUT_SPACING];  // (where its eyes were)
            if (picture == PEEK_MAZE) {
                // the round maze: its walls in his eye colour, the goal a ring in the middle, the ball his pupil
                // Drawn on like the numbers: ring by ring from the middle out (each wall a pen stroke), then the
                // goal and the ball; going, un-drawn the other way round.
                const float z = K;
                const float ww = kMzWall * z;
                constexpr int kLv = kMzRings + 3;  // (the circles and spokes, ring by ring; the goal; the ball)
                auto lvOf = [&](float r) { return std::min(kMzRings, std::max(0, (int)std::lround((r - kMzR0) / kMzW))); };
                if (layer(mixc(ecol, bg, 0.35f), A, true)) {  // (the walls a shade softer: the ball's the thing)
                    for (int i = 0; i < nMzArc; i++) {
                        const MzArc& R = mzArc[i];
                        const float dr = figIn(lvOf(R.r), kLv).drawn;
                        if (dr < 0.02f) continue;
                        const bool whole = R.a1 - R.a0 > kTau - 1e-3f && dr >= 1.f;
                        arcBand(V2{0.f, 0.f}, R.r * z, R.r * z, R.a0 * 57.2958f, (R.a0 + (R.a1 - R.a0) * dr) * 57.2958f, ww, !whole);
                    }
                    for (int i = 0; i < nMzSeg; i++) {
                        const float dr = figIn(lvOf(len(mzSeg[i].a)), kLv).drawn;
                        if (dr < 0.02f) continue;
                        capsule(mzSeg[i].a * z, (mzSeg[i].a + (mzSeg[i].b - mzSeg[i].a) * dr) * z, ww);
                    }
                }
                const float goalIn = figIn(kMzRings + 1, kLv).drawn, ballIn = figIn(kMzRings + 2, kLv).drawn;
                const float won = mzWonAt >= 0.0 ? clampf((float)(t - mzWonAt) / 0.6f, 0.f, 1.f) : 0.f;
                const float pulse = 0.5f + 0.5f * std::sin(5.f * (float)t);
                // home: a disc in his pupil's colour (the ball drops into it and it swells, glad)
                roundShape(V2{0.f, 0.f}, 0.f, (0.075f + 0.03f * std::sin(kPi * won)) * z * goalIn, acc, A);
                (void)pulse;
                roundShape(mzBall * z, 0.f, kMzBall * z * ballIn, ecol, A);
                {  // up and still: redraw only round the ball (where it was and is) and the goal's pulse
                    const bool steady = A >= 1.f && K == 1.f && introDone && !toolLeaving && clockMorph >= 1.f && mzWonAt < 0.0;
                    auto around = [&](V2 f, float r) {
                        const V2 q = toPx(f);
                        const float R = r * pxPer + 3.f;
                        return Box{(int)std::floor(q.x - R), (int)std::floor(q.y - R), (int)std::ceil(q.x + R) + 1,
                                   (int)std::ceil(q.y + R) + 1};
                    };
                    if (mzBall.x != mzDrawnBall.x || mzBall.y != mzDrawnBall.y) mzPrevBall = mzDrawnBall, mzDrawnBall = mzBall;
                    if (steady && mzDrawnSteady) {
                        ui.swTightBox = unite(ui.swTightBox, around(mzPrevBall, kMzBall));
                        ui.swTightBox = unite(ui.swTightBox, around(mzBall, kMzBall));
                        ui.swTight = true;
                    }
                    if (!steady) mzPrevBall = mzDrawnBall = mzBall;
                    mzDrawnSteady = steady;
                }
            } else if (picture == PEEK_ALARMS) {
                // The alarms: each time (drawn on, one row after another), a loop to its left (bright: every
                // day), a switch to its right (on: filled, its knob to the right); a + below for a new one. Off
                // is dim. Swiped left, a row slides and fades, uncovering a little cross that lights up (and
                // pops) once it's far enough to go.
                const int n = nAlarms, m = menuItems();
                const float gh = 0.2f, xc = -0.06f;
                const RGB dim = mixc(ecol, bg, 0.68f);
                const int sw = menuDel >= 0 ? menuDel : menuSwRow;
                auto timeOf = [&](int i, V2 c, float drawn, int what) {  // (what: 1 the figures, 2 the dots, 3 both)
                    int hh = alarms[i].min / 60;
                    const int mm = alarms[i].min % 60;
                    if (p[P_CLOCK_24H] < 0.5f) {
                        hh %= 12;
                        if (hh == 0) hh = 12;
                    }
                    const int dg[4] = {hh >= 10 || p[P_CLOCK_24H] >= 0.5f ? hh / 10 : -1, hh % 10, mm / 10, mm % 10};
                    if (what & 1)
                        for (int k = 0; k < 4; k++)
                            if (dg[k] >= 0) glyph(dg[k], c + V2{(digitSlotX(k) + xc / gh) * gh, 0.f}, gh, drawn);
                    if ((what & 2) && drawn > 0.6f) {
                        for (int s2 = -1; s2 <= 1; s2 += 2) disc(c + V2{xc, 0.16f * gh * (float)s2}, 0.085f * gh);
                        if (p[P_CLOCK_24H] < 0.5f && alarms[i].min >= 720)  // (afternoon / evening: a dot, as on a bedside clock)
                            disc(c + V2{(digitSlotX(3) + xc / gh) * gh + 0.5f * gh, 0.4f * gh}, 0.07f * gh);
                    }
                };
                auto rowParts = [&](int i, int pass) {  // (pass 0: what's dim of it; 1: what's lit)
                    const FigIn f = figIn(i, m);
                    if (f.drawn <= 0.f) return;
                    const float kp = smooth01(0.f, 1.f, f.drawn * 2.5f);
                    const V2 c{i == sw ? menuDx : 0.f, menuRowY[i]};
                    if ((menuOnK[i] > 0.5f) == (pass == 1)) {
                        timeOf(i, c, f.drawn, pass ? 1 : 3);  // (lit: its dots come with the knob, in the second colour)
                        const V2 q = c + V2{0.42f, 0.f};
                        capsule(q + V2{-0.05f * kp, 0.f}, q + V2{0.05f * kp, 0.f}, 0.05f * kp);  // (its switch)
                    }
                    if ((menuDayK[i] > 0.5f) == (pass == 1))  // (round and round: every day)
                        arcBand(c + V2{-0.5f, 0.f}, 0.042f * kp, 0.042f * kp, 120.f, 410.f, 0.012f * kp, true);
                };
                auto rowKnob = [&](int i, int pass) {  // (the switch's knob: on, his second colour, like a pupil; off, lit)
                    const FigIn f = figIn(i, m);
                    const float kp = smooth01(0.f, 1.f, f.drawn * 2.5f);
                    if (kp <= 0.f || (menuOnK[i] > 0.5f) != (pass == 1)) return;
                    if (pass == 1) timeOf(i, V2{i == sw ? menuDx : 0.f, menuRowY[i]}, f.drawn, 2);  // (and its time's dots)
                    const float u = menuOnK[i], e = u * u * (3.f - 2.f * u);
                    disc(V2{(i == sw ? menuDx : 0.f) + 0.42f + (e - 0.5f) * 0.1f * kp, menuRowY[i]}, (pass ? 0.034f : 0.03f) * kp);
                };
                for (int pass = 0; pass < 2; pass++) {  // the rows (but the one being swiped): dim, then lit
                    if (!layer(pass ? ecol : dim, A, true)) continue;
                    for (int i = 0; i < n; i++)
                        if (i != sw) rowParts(i, pass);
                    if (pass == 0 && n < kAlarms) {  // the +
                        const FigIn f = figIn(n, m);
                        const float kp = smooth01(0.f, 1.f, f.drawn * 2.5f), r = (n ? 0.085f : 0.12f) * kp;
                        if (kp > 0.f) {
                            const V2 c{0.f, menuPlusY};
                            arcBand(c, r, r, -5.f, 185.f, 0.012f * kp, false);
                            arcBand(c, r, r, 175.f, 365.f, 0.012f * kp, false);
                            capsule(c + V2{-0.45f * r, 0.f}, c + V2{0.45f * r, 0.f}, 0.014f * kp);
                            capsule(c + V2{0.f, -0.45f * r}, c + V2{0.f, 0.45f * r}, 0.014f * kp);
                        }
                    }
                }
                for (int pass = 0; pass < 2; pass++)
                    if (layer(pass ? acc : ecol, A, true))
                        for (int i = 0; i < n; i++)
                            if (i != sw) rowKnob(i, pass);
                if (sw >= 0 && sw < n) {
                    // the cross it uncovers, at the right: grows as the row goes, lights up (and pops) once it's far
                    // enough; flung away, it swells a little and fades with it
                    const float go = -menuDx, gone = smooth01(0.5f, 1.5f, go);
                    const float sz = 0.045f * smooth01(0.04f, 0.3f, go) * (1.f + 0.12f * menuPop.y + 0.25f * gone);
                    if (sz > 1e-3f && layer(mixc(dim, ecol, menuCrossK), A * (1.f - gone), true)) {
                        const V2 c{0.5f, menuRowY[sw]};
                        const float w2 = 0.016f * smooth01(0.04f, 0.3f, go);
                        capsule(c + V2{-sz, -sz}, c + V2{sz, sz}, w2);
                        capsule(c + V2{-sz, sz}, c + V2{sz, -sz}, w2);
                    }
                    // the row itself, fading as it slides
                    const float ra = A * (1.f - smooth01(0.12f, 1.1f, go));
                    if (layer(dim, ra, true)) rowParts(sw, 0);
                    if (layer(ecol, ra, true)) rowParts(sw, 1);
                    if (layer(menuOnK[sw] > 0.5f ? acc : ecol, ra, true)) rowKnob(sw, menuOnK[sw] > 0.5f ? 1 : 0);
                }
            } else if (picture == PEEK_STOPWATCH || longTimePicture()) {
                // A real stopwatch: minutes, seconds and (smaller) hundredths, live, just as they are: nothing
                // on the time moves but the time. From an hour: hours, minutes, seconds. A timer (or the dial
                // wound) from an hour up is shown the same way, h:mm:ss, so it can't be read as minutes.
                const bool longT = picture != PEEK_STOPWATCH;
                const double el = longT ? (double)longTimeSecs() : swOn ? std::max(0.0, t - swStart) : (double)swHeld;
                const long long cs = (long long)std::floor(el * 100.0);
                int item[9], n = 0;  // digits 0..9; 20 a colon; 30+d a small digit; 40 the point
                if (cs < 360000 && !longT) {
                    const int m = (int)(cs / 6000), sec = (int)(cs / 100 % 60), c = (int)(cs % 100);
                    if (m >= 10) item[n++] = m / 10;
                    item[n++] = m % 10, item[n++] = 20, item[n++] = sec / 10, item[n++] = sec % 10;
                    item[n++] = 40, item[n++] = 30 + c / 10, item[n++] = 30 + c % 10;
                } else {
                    const int h = (int)std::min<long long>(cs / 360000, 99), m = (int)(cs / 6000 % 60), sec = (int)(cs / 100 % 60);
                    if (h >= 10) item[n++] = h / 10;
                    item[n++] = h % 10, item[n++] = 20, item[n++] = m / 10, item[n++] = m % 10;
                    item[n++] = 20, item[n++] = sec / 10, item[n++] = sec % 10;
                }
                float gh = (cs < 360000 && !longT ? 0.44f : 0.4f) * K, gs = 0.27f * K;
                auto wide = [&](int it) {  // (fixed steps, so the figures stay put as they change)
                    return it < 10 ? 0.66f * gh : it == 20 ? 0.3f * gh : it == 40 ? 0.3f * gs : 0.66f * gs;
                };
                float total = 0.f;
                for (int i = 0; i < n; i++) total += wide(item[i]);
                // (longer times shrink to fit: no wider than a few seconds' worth, well inside the round screen)
                const float maxW = (picture == PEEK_DIAL ? 1.2f : 1.45f) * K;  // (wound: inside the ring)
                if (total > maxW) {
                    gh *= maxW / total, gs *= maxW / total;
                    total = maxW;
                }
                float x = -0.5f * total;
                const float dotR = 0.085f * gh, base = -0.495f * gh;  // (the bottom of the big figures)
                {  // what changed since the last frame (all of it, unless it was all there then too)
                    const bool steady = A >= 1.f && K == 1.f && introDone && !toolLeaving && clockMorph >= 1.f;
                    const bool same = steady && ui.swPrevN == n;
                    float xx = x;
                    for (int i = 0; i < n; i++) {
                        const float w = wide(item[i]);
                        if (!same || item[i] != ui.swPrev[i]) {
                            Box b;
                            for (int c = 0; c < 4; c++) {
                                const V2 q = toPx(o + V2{(c & 1) ? xx + w : xx, (c & 2) ? 0.52f * gh : -0.52f * gh});
                                b = unite(b, Box{(int)std::floor(q.x) - 2, (int)std::floor(q.y) - 2, (int)std::ceil(q.x) + 3,
                                                 (int)std::ceil(q.y) + 3});
                            }
                            ui.swTightBox = unite(ui.swTightBox, b);
                        }
                        xx += w;
                    }
                    ui.swTight = same;
                    ui.swPrevN = steady ? n : -1;
                    for (int i = 0; i < n; i++) ui.swPrev[i] = item[i];
                }
                const float x00 = x;
                for (int pass = 0; pass < 2; pass++) {  // (the big figures in his eye colour; colons, point, hundredths in the second)
                    x = x00;
                    if (!layer(pass ? acc : ecol, A, true)) continue;
                    for (int i = 0; i < n; i++) {
                        const int it = item[i];
                        const float w = wide(it), cx = x + 0.5f * w;
                        x += w;
                        if ((it < 10) == (pass == 1)) continue;
                        const FigIn f = figIn(i, n);
                        if (f.drawn <= 0.f) continue;
                        // where it sits, and where it comes out from (its side's eye)
                        const V2 c0 = o + V2{cx, it < 10 || it == 20 ? 0.f : it == 40 ? base + 0.8f * dotR : base + 0.5f * gs};
                        const V2 from = o + V2{cx < 0.f ? -eyeX : eyeX, c0.y - o.y}, c = from + (c0 - from) * f.m;
                        const float k = it == 20 || it == 40 ? smooth01(0.f, 1.f, f.drawn * 4.f) * figK(f) : figK(f);
                        if (it < 10) glyph(it, c, gh * k, f.drawn);
                        else if (it == 20)
                            for (int s2 = -1; s2 <= 1; s2 += 2) disc(c + V2{0.f, 0.16f * gh * k * (float)s2}, dotR * k);
                        else if (it == 40) disc(c, 0.8f * dotR * k);
                        else glyph(it - 30, c, gs * k, f.drawn);
                    }
                }
            } else if (digitPicture(picture)) {
                // The time (or the timer): chunky soft digits. A digit that changes just changes.
                const float gh = (picture == PEEK_DIAL ? 0.44f : 0.54f) * K;  // (wound: a little smaller, inside the ring)
                int nLit = 0;
                for (int i = 0; i < 4; i++) nLit += digitsShown[i] >= 0;
                if (layer(ecol, A, true))
                    for (int i = 0, j = 0; i < 4; i++) {
                        if (digitsShown[i] < 0) continue;
                        const FigIn f = figIn(j++ + (i >= 2 ? 1 : 0), nLit + 1);  // (the colon comes between)
                        if (f.drawn <= 0.f) continue;
                        const V2 c0 = o + V2{(digitSlotX(i) + clockOffX.y) * gh, 0.f}, from = o + V2{i < 2 ? -eyeX : eyeX, 0.f};
                        glyph(digitsShown[i], from + (c0 - from) * f.m, gh * figK(f), f.drawn);
                    }
                // the colon: steady for the time; ticking over gently while a timer runs
                float ca = 1.f;
                if (picture == PEEK_TIMER && timerOn) {
                    const float v = timerLeft(), ph = v - std::floor(v);
                    ca = 0.6f + 0.4f * (0.5f + 0.5f * std::cos(kTau * ph));
                }
                int before = 0;
                for (int i = 0; i < 2; i++) before += digitsShown[i] >= 0;
                const FigIn fc = figIn(before, nLit + 1);  // (the dots pop in between the hours and the minutes)
                const float kc = smooth01(0.f, 1.f, fc.drawn * 4.f), cr = 0.085f * gh * kc;
                if (kc > 1e-3f)
                    for (int s2 = -1; s2 <= 1; s2 += 2)
                        roundShape(o + V2{clockOffX.y * gh, 0.16f * gh * (float)s2}, 0.f, cr, acc, ca * A);
            } else if (picture == PEEK_MUTE || picture == PEEK_UNMUTE) {
                // a little speaker, and a cross, or two sound waves rippling out once it's back
                const bool unmuted = picture == PEEK_UNMUTE;
                const float z = 1.35f * K, dx = unmuted ? 0.095f : 0.025f, r = 0.023f * z;
                auto at = [&](float x, float y) { return o + V2{(x + dx) * z, y * z}; };
                if (layer(ecol, A, true)) {
                    const V2 magnet[4] = {at(-0.39f, -0.08f), at(-0.33f, -0.08f), at(-0.33f, 0.08f), at(-0.39f, 0.08f)};
                    const V2 cone[4] = {at(-0.33f, -0.08f), at(-0.11f, -0.23f), at(-0.11f, 0.23f), at(-0.33f, 0.08f)};
                    for (const V2* q : {magnet, cone}) {
                        V2 sh[32];
                        roundedPoly(q, 4, r, sh, 32);
                        V2* out = part(32);
                        if (out)
                            for (int j = 0; j < 32; j++) out[j] = toP(sh[j]);
                    }
                    if (!unmuted) {
                        const float k2 = popK(0.08f, 0.5f), k3 = popK(0.14f, 0.8f);
                        const V2 m = at(0.25f, 0.f);
                        capsule(m + (at(0.14f, -0.12f) - m) * k2, m + (at(0.36f, 0.12f) - m) * k2, 1.2f * r);
                        capsule(m + (at(0.14f, 0.12f) - m) * k3, m + (at(0.36f, -0.12f) - m) * k3, 1.2f * r);
                    } else {
                        const float since = (float)(t - pictureLandT);
                        for (int w2 = 0; w2 < 2; w2++) {
                            const float ph = clampf((since - 0.12f - 0.18f * (float)w2) / 0.45f, 0.f, 1.f);
                            const float ripple = clockMorph >= 1.f ? 0.03f * std::sin(kPi * ph) : 0.f;
                            const float kw = popK(0.08f + 0.07f * (float)w2, 0.5f + 0.3f * (float)w2);
                            const float R = ((w2 ? 0.31f : 0.18f) + ripple) * 1.35f * kw, span = w2 ? 48.f : 42.f;
                            if (R > 1e-4f) arcBand(at(-0.08f, 0.f), R, R, -span, span, r, true);
                        }
                    }
                }
            } else if (K > 0.004f && picture == PEEK_DICE) {
                // A die, tumbling: thrown up out of the middle, it bounces three times (the knocks in rollDice),
                // turning over and over, slower and slower, and comes to rest square, a little rock, its face up.
                // A real little cube in perspective: each face a rounded square on it, lit from above, with
                // dark seams between, and its pips.
                constexpr float kT0 = 0.3f, kT1 = 1.45f;
                const float u = clampf((tt - kT0) / (kT1 - kT0), 0.f, 1.f), e = 1.f - (1.f - u) * (1.f - u) * (1.f - u);
                const float sgn = (toolSeed & 1) ? 1.f : -1.f;
                float ax = -(kTau + 0.6f + 0.35f * (float)(toolSeed % 3)) * (1.f - e);
                const float ay = sgn * (kPi + 0.7f + 0.25f * (float)(toolSeed % 2)) * (1.f - e), az = -sgn * 0.9f * (1.f - e);
                const float ls = tt - kT1;
                if (ls > 0.f) ax -= 0.09f * std::exp(-7.f * ls) * std::sin(19.f * ls);  // (settling)
                float hy = 0.f;
                static constexpr float kB[4] = {kT0, 0.75f, 1.15f, 1.42f}, kH[3] = {0.15f, 0.06f, 0.02f};
                for (int i = 0; i < 3; i++)
                    if (tt >= kB[i] && tt < kB[i + 1]) {
                        const float s = (tt - kB[i]) / (kB[i + 1] - kB[i]);
                        hy = kH[i] * 4.f * s * (1.f - s);
                    }
                const V2 c = o + V2{0.f, hy - 0.05f};
                const float h = 0.25f * K, D = 2.f;  // (its half size; how far off the eye is, for the perspective)
                // its turn: Rz Ry Rx
                const float cx = std::cos(ax), sx = std::sin(ax), cy = std::cos(ay), sy = std::sin(ay), cz = std::cos(az), sz = std::sin(az);
                const float M[3][3] = {{cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
                                       {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
                                       {-sy, cy * sx, cy * cx}};
                struct P3 {
                    float x, y, z;
                };
                auto turn = [&](P3 v) {
                    return P3{M[0][0] * v.x + M[0][1] * v.y + M[0][2] * v.z, M[1][0] * v.x + M[1][1] * v.y + M[1][2] * v.z,
                              M[2][0] * v.x + M[2][1] * v.y + M[2][2] * v.z};
                };
                auto see = [&](P3 w) { return toPx(c + V2{w.x, w.y} * (D / (D - w.z))); };  // (turned, cube units * h)
                // the faces (normal, across, up: across x up = normal), and which number each one is
                static constexpr signed char kF[6][3][3] = {{{0, 0, 1}, {1, 0, 0}, {0, 1, 0}},  {{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}},
                                                           {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}}, {{-1, 0, 0}, {0, 0, 1}, {0, 1, 0}},
                                                           {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}}, {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}};
                int val[6];
                {
                    const int r = toolResult, lo = std::min(r, 7 - r);
                    int pairs[2], np = 0;
                    for (int q = 1; q <= 3; q++)
                        if (q != lo) pairs[np++] = q;
                    val[0] = r, val[1] = 7 - r;
                    val[2] = (toolSeed & 2) ? pairs[0] : 7 - pairs[0], val[3] = 7 - val[2];
                    val[4] = (toolSeed & 4) ? pairs[1] : 7 - pairs[1], val[5] = 7 - val[4];
                }
                auto on = [&](int f, float a, float b, float n) {  // a point on face f: across, up, out (cube units)
                    const signed char(*F)[3] = kF[f];
                    return turn(P3{h * (F[0][0] * n + F[1][0] * a + F[2][0] * b), h * (F[0][1] * n + F[1][1] * a + F[2][1] * b),
                                   h * (F[0][2] * n + F[1][2] * a + F[2][2] * b)});
                };
                bool vis[6];
                float lit[6];
                for (int f = 0; f < 6; f++) {
                    const P3 nw = turn(P3{(float)kF[f][0][0], (float)kF[f][0][1], (float)kF[f][0][2]});
                    const P3 cw = on(f, 0.f, 0.f, 1.f);
                    vis[f] = nw.x * -cw.x + nw.y * -cw.y + nw.z * (D - cw.z) > 1e-4f;  // (facing the eye)
                    lit[f] = clampf(0.2f + 0.8f * nw.z + 0.3f * nw.y, 0.f, 1.f);
                }
                auto square = [&](int f, float half, float rr) {  // a rounded square on face f, 32 points
                    V2* out = part(32);
                    if (!out) return;
                    for (int q = 0; q < 4; q++) {
                        const float cu = (q == 0 || q == 3) ? 1.f : -1.f, cv = q < 2 ? 1.f : -1.f;
                        for (int j = 0; j < 8; j++) {
                            const float a = 0.5f * kPi * ((float)q + (float)j / 7.f);
                            out[q * 8 + j] = see(on(f, cu * (half - rr) + rr * std::cos(a), cv * (half - rr) + rr * std::sin(a), 1.f));
                        }
                    }
                };
                if (layer(seam, A, true))
                    for (int f = 0; f < 6; f++)
                        if (vis[f]) square(f, 1.f, 0.26f);
                for (int f = 0; f < 6; f++)
                    if (vis[f] && layer(mixc(dark, ecol, lit[f]), A, false)) square(f, 0.92f, 0.2f);
                static const signed char kPip[7][6][2] = {
                    {}, {{0, 0}}, {{-1, 1}, {1, -1}}, {{-1, 1}, {0, 0}, {1, -1}}, {{-1, 1}, {1, 1}, {-1, -1}, {1, -1}},
                    {{-1, 1}, {1, 1}, {0, 0}, {-1, -1}, {1, -1}}, {{-1, 1}, {1, 1}, {-1, 0}, {1, 0}, {-1, -1}, {1, -1}}};
                if (layer(bg, A, false))
                    for (int f = 0; f < 6; f++) {
                        if (!vis[f]) continue;
                        for (int i = 0; i < val[f]; i++) {
                            const float pu = 0.48f * (float)kPip[val[f]][i][0], pv = 0.48f * (float)kPip[val[f]][i][1], pr2 = 0.16f;
                            V2* out = part(32);
                            if (!out) break;
                            for (int j = 0; j < 32; j++) {
                                const V2 cs = kC64.v[j * 2];
                                out[j] = see(on(f, pu + pr2 * cs.x, pv + pr2 * cs.y, 1.f));
                            }
                        }
                    }
            } else if (K > 0.004f && picture == PEEK_COIN) {
                // A coin with the power-on's own little Saturn on it (heads) or his two eyes (tails). Flicked: up
                // it goes, turning over and over about its middle (seen edge-on between faces, its edge showing),
                // nearer at the top, and lands with a wobble.
                constexpr float kF0 = 0.6f, kF1 = 1.85f;
                const float u = clampf((tt - kF0) / (kF1 - kF0), 0.f, 1.f), e = 1.f - (1.f - u) * (1.f - u);
                float ph = kPi * (float)(6 + toolResult) * e;
                const float land = tt - kF1;
                if (land > 0.f) ph += 0.3f * std::exp(-5.f * land) * std::sin(15.f * land);
                const float arc = 4.f * u * (1.f - u);
                const float dip = -0.025f * std::sin(kPi * clampf((tt - (kF0 - 0.22f)) / 0.3f, 0.f, 1.f));  // (the flick)
                const V2 c = o + V2{0.f, 0.3f * arc + dip};
                const float Z = K * (1.f + 0.15f * arc);
                const float cs = std::cos(ph), sn = std::sin(ph), syk = std::max(std::fabs(cs), 0.f);
                const bool heads = cs > 0.f;
                const float R = 0.36f * Z, T = 0.05f * Z, rim = 0.035f * Z;
                const V2 fc = c + V2{0.f, (heads ? 0.5f : -0.5f) * T * sn}, bc = c + V2{0.f, (heads ? -0.5f : 0.5f) * T * sn};
                const RGB face = mixc(bg, ecol, 0.1f);
                if (std::fabs(sn) > 1e-3f && layer(mixc(ecol, bg, 0.5f), A, true)) {  // its edge
                    oval(toPx(bc), jx * R, jy * (R * syk), R * pxPer);
                    oval(toPx(fc), jx * R, jy * (R * syk), R * pxPer);
                    V2* out = part(4);
                    if (out) {
                        out[0] = toPx(bc + V2{-R, 0.f}), out[1] = toPx(bc + V2{R, 0.f});
                        out[2] = toPx(fc + V2{R, 0.f}), out[3] = toPx(fc + V2{-R, 0.f});
                    }
                }
                if (syk > 0.999f) {  // (face on: worked out exactly)
                    roundShape(fc, R - rim, R, ecol, A);
                    roundShape(fc, 0.f, R - rim + 0.5f / pxPer, face, A);
                } else {
                    if (layer(ecol, A, false)) oval(toPx(fc), jx * R, jy * (R * syk), R * pxPer);
                    if (layer(face, A, false)) oval(toPx(fc), jx * (R - rim), jy * ((R - rim) * syk), R * pxPer);
                }
                if (syk > 0.06f) {
                    if (heads) {  // the power-on's Saturn as it settles: the whole ring, tipped a little
                        saturn(Sat{fc, 0.78f * Z, syk, kPwrRingR, 0.3f, 0.2f, 0.f, 0.5f * kPi, kPwrRingW, 0.f, kPwrPlanetR, A, A,
                                   ecol, mixc(ecol, white, 0.55f), face});
                    } else if (layer(ecol, A, true)) {  // tails: his two eyes
                        for (int s = -1; s <= 1; s += 2) {
                            const float w = 0.05f * Z, ex = 0.085f * Z * (float)s, ey = 0.055f * Z * syk;
                            const V2 a = fc + V2{ex, -ey}, b = fc + V2{ex, ey};
                            oval(toPx(a), jx * w, jy * (w * syk), w * pxPer);
                            oval(toPx(b), jx * w, jy * (w * syk), w * pxPer);
                            quad(a, V2{1.f, 0.f}, w, b, V2{1.f, 0.f}, w);
                        }
                    }
                }
            } else if (K > 0.004f) {
                // yes: a tick, drawn on (the short stroke, then the long); no: a cross, a stroke and then the other.
                // Round ends, the eyes' colour, floating gently
                const V2 c = o + V2{0.f, 0.012f * std::sin(kTau * 0.6f * tt)};
                const float w = 0.055f * K, Zs = 1.3f * K;
                auto stroke = [&](V2 a, V2 b, float g) {  // a round-ended stroke, a to b, drawn on g of the way
                    a = c + a * Zs, b = c + b * Zs;
                    const V2 d = b - a;
                    const float l = len(d);
                    if (l < 1e-6f) return;
                    const V2 e2 = a + d * clampf(g, 0.f, 1.f), n{-d.y / l, d.x / l};
                    disc(a, w);
                    if (g > 0.f) {
                        disc(e2, w);
                        quad(a, n, w, e2, n, w);
                    }
                };
                auto drawn = [&](float at, float dur) { return ease((tp - at) / dur, 2.2f); };
                if (layer(ecol, A, true)) {
                    if (picture == PEEK_YES) {
                        const V2 A{-0.2f, 0.f}, B{-0.07f, -0.13f}, C{0.22f, 0.17f};
                        const float l1 = len(B - A), l2 = len(C - B), g = drawn(0.04f, 0.34f) * (l1 + l2);
                        stroke(A, B, g / l1);
                        if (g > l1) stroke(B, C, (g - l1) / l2);
                    } else {
                        stroke(V2{-0.16f, 0.16f}, V2{0.16f, -0.16f}, drawn(0.04f, 0.22f));
                        if (tp > 0.16f) stroke(V2{0.16f, 0.16f}, V2{-0.16f, -0.16f}, drawn(0.16f, 0.22f));
                    }
                }
            }
        } else if (ti < kPwrPop) {  // ---- the speck: breathing, quicker and quicker, then a quick suck-in before the pop
            const float D = kPwrPop - kPwrSpeck, tt = ti - kPwrSpeck, u = tt / D;
            const float f0 = 1.3f, f1 = 9.f, kk = 3.f;  // (a chirp, 1.3 Hz to ~9)
            const float ph = kTau * (f0 * tt + (f1 - f0) * D / (kk + 1.f) * std::pow(u, kk + 1.f)), sp = std::sin(ph);
            const float amp = 0.10f + 0.22f * smooth01(0.35f, 0.85f, u);
            float rr = kPwrSpeckR * ease(u / 0.3f, 3.f) * (1.f + amp * sp) * (1.f + 0.25f * smooth01(0.5f, 0.9f, u));
            const float suck = smooth01(0.9f, 1.f, u);
            rr *= 1.f - 0.45f * suck;
            V2 j{0.f, 0.f};
            if (u > 0.55f) {  // (trembling with it)
                const float jm = 1.6f * kU * smooth01(0.55f, 0.9f, u) * (1.f - suck);
                j = {jm * std::sin(tt * 97.f), jm * std::cos(tt * 131.f)};
            }
            const float a = smooth01(0.f, 0.25f, u);
            const float hr = rr * (1.9f + 0.5f * sp), ha = 0.16f * smooth01(0.3f, 0.7f, u) * (0.6f + 0.4f * sp);
            roundShape(o + j, 0.f, hr, white, ha * a);  // a faint halo pulsing with it (a plain flat disc)
            roundShape(o + j, 0.f, rr, white, a);
        } else {
            const float tp = ti - kPwrPop;
            // ---- the pop: a flash, and two flat rings rushing out. (Kept round the middle: a frame that
            // redraws the whole screen costs the board more than it has, so the flash is a burst, not the
            // whole glass, and the rings fade out about halfway to the edge.)
            if (tp < 0.22f) roundShape(o, 0.f, (30.f + 60.f * ease(tp / 0.15f, 2.f)) * kU, white, 0.6f * std::exp(-tp * 14.f));
            for (int w = 0; w < 2; w++) {
                const float tw = tp - 0.08f * (float)w, T = 0.6f;
                if (tw < 0.f || tw > T) continue;
                const float rad = (14.f + 110.f * ease(tw / T, 2.4f)) * kU;
                const float th = ((w ? 3.f : 6.f) * (1.f - tw / T) + 0.8f) * kU;
                roundShape(o, std::max(rad - 0.5f * th, 0.f), rad + 0.5f * th, white, (w ? 0.5f : 0.85f) * (1.f - smooth01(0.f, 1.f, tw / T)));
            }
            // ---- the little Saturn. Its arrival runs on tq, quicker than the prototype's, so it holds a while
            const float tq = tp / 0.7f;
            float plr = kPwrPlanetR * (1.f - settle(tq, 5.f, 13.f));  // swells out of the pop, overshooting, and settles
            if (tq < 0.02f) plr = 0.55f * kPwrSpeckR;
            const RGB pcol = mixc(white, ecol, smooth01(0.f, 0.35f, tq));
            const float bob = 3.f * kU * std::sin(kTau * 0.7f * tp) * smooth01(0.f, 0.6f, tq);
            const float ru = smooth01(0.25f, 0.8f, tq);  // the ring sweeps on from edge-on, tilts and rocks
            const float rad = kPwrRingR * (0.55f + 0.45f * ease((tq - 0.25f) / 0.6f, 3.f)) *
                              (1.f + (tq > 0.25f ? 0.06f * settle(tq - 0.25f, 4.f, 10.f) : 0.f));
            float q = 0.06f + 0.24f * ru + 0.04f * std::sin(kTau * 0.45f * tp);
            float tilt = -0.42f + 0.62f * smooth01(0.2f, 1.3f, tq) + 0.06f * std::sin(kTau * 0.6f * tp);
            // It grows round from one point: two arcs opening into a loop, their ends racing round. At the snap
            // they pull back to the ends of the long axis and fatten into blobs (the planet draining into them).
            constexpr float kSpin = 4.3f;  // (radians a second)
            const float DB = kPwrGathered - kPwrSnap, TG = 0.9f * DB;
            const float brk = ti >= kPwrSnap ? (ti - kPwrSnap) / DB : 0.f;
            const float gu = clampf(brk / 0.9f, 0.f, 1.f), gather = gu < 0.5f ? 2.f * gu * gu : 1.f - 2.f * (1.f - gu) * (1.f - gu);
            float spin = kSpin * tp;
            if (ti >= kPwrSnap) {  // (eased to a stop with the ends on the long axis: a Hermite curve)
                const float spinB = kSpin * (kPwrSnap - kPwrPop), targ = kPi * std::ceil((spinB + kSpin * TG * 0.5f) / kPi);
                const float u = clampf((ti - kPwrSnap) / TG, 0.f, 1.f), u2 = u * u, u3 = u2 * u;
                spin = (2.f * u3 - 3.f * u2 + 1.f) * spinB + (u3 - 2.f * u2 + u) * TG * kSpin + (-2.f * u3 + 3.f * u2) * targ;
            }
            const float ah = 0.5f * kPi * ease((tq - 0.22f) / 0.65f, 2.2f) * (1.f - gather);  // each arc's half length
            const float blobR = powerOnBlobR();
            const float wBase = kPwrRingW * (1.f - gather), fat = 2.f * blobR * gather;
            tilt *= 1.f - gather;
            q += (0.30f - q) * gather;
            const V2 pc = o + V2{0.f, -bob * (1.f - gather)};
            const float drain = smooth01(0.05f, 0.85f, brk);
            plr *= 1.f - drain;
            if (drain > 0.f) plr *= 1.f + 0.15f * std::sin(kPi * drain);
            const RGB rc = mixc(mixc(ecol, white, 0.55f), ecol, smooth01(0.3f, 1.f, brk));  // a lighter tint, then theirs
            saturn(Sat{pc, 1.f, 1.f, rad, q, tilt, spin, ah, wBase, fat, plr, tq > 0.22f ? ru : 0.f, 1.f, pcol, rc, bg});
        }
        for (int l = 0; l < ui.nPwrLayers; l++) {  // the bounds of each part, each layer and the whole lot
            UiScene::PwrLayer& L = ui.pwrLayer[l];
            if (L.kind == UiScene::kPwrRound) {
                box = unite(box, L.box);
                continue;
            }
            Box lb;
            for (int c = L.c0; c < L.c0 + L.nc; c++) {
                ui.pwrBox[c] = contourBounds(&ui.pwrCs[c], 1);
                lb = unite(lb, ui.pwrBox[c]);
            }
            L.box = lb;
            box = unite(box, lb);
        }
    }


    // Everything drawn over (or under) the eyes that isn't an eye: the boot's ball of light,
    // sparkles, the floating hearts / snow / notes / bolts, the classic boot's shapes and the
    // battery liquid. All in face units around the face centre, turned to pixels by toPx.
    void buildUi(const Projector& pr) {
        const V2 c{0.f, P()[P_LAYOUT_Y]};
        auto toPx = [&](V2 f) { return pr.turned(V2{pr.cx + f.x * pr.scale, pr.cy - f.y * pr.scale}); };
        Box box;
        auto ellipse = [&](V2* out, int n, V2 at, float rx, float ry, bool rev) {
            for (int i = 0; i < n; i++) {
                const float a = kTau * (float)(rev ? n - 1 - i : i) / (float)n;
                out[i] = toPx(at + V2{std::cos(a) * rx, std::sin(a) * ry});
            }
            Contour cc{out, n};
            box = unite(box, contourBounds(&cc, 1));
        };
        // ---- the boot's ball of light. It fades in, beats twice, grows, hops, charges up (trembling
        // while motes spiral in), then gathers itself before it splits into the eyes. The kOrb*
        // times, in seconds from power-on, sit with the boot plan; move them to retime the intro.
        ui.orbA = ui.haloA[0] = ui.haloA[1] = ui.moteA = 0.f;
        ui.nMotes = 0;
        const float ti = bt();
        if (seq == kBoot && plan == &kBootPlan && ti < kBootPlan.intro) {
            const float I = kBootPlan.intro;
            if (ti >= kOrbIn0 && ti < I) {
                auto beat = [&](float at) { const float d = (ti - at) / 0.06f; return std::exp(-d * d); };
                const float grow = ti < kOrbGrow0 ? 0.f : std::max(0.f, easeOutBack((ti - kOrbGrow0) / (kOrbGrow1 - kOrbGrow0)));
                const float r0 = lerpf(0.016f, 0.026f, smooth01(kOrbBeat2, kOrbBeat2 + 0.3f, ti));  // (each beat leaves it bigger)
                float r = lerpf(r0, 0.09f, grow) + 0.01f * (beat(kOrbBeat1) + beat(kOrbBeat2)) +
                          0.016f * (beat(kOrbBeat3) + beat(kOrbBeat4));
                const float sx = 1.f, sy = 1.f;
                V2 at = c;
                float bright = orbFlicker(ti);
                if (ti >= kOrbCharge0 && ti < kOrbSqueeze) {  // charging: trembles, glows harder, motes spiral in
                    const float u = (ti - kOrbCharge0) / (kOrbSqueeze - kOrbCharge0);
                    at = at + V2{0.007f * u * std::sin(ti * 97.f), 0.006f * u * std::sin(ti * 131.f)};
                    r *= 1.f + 0.12f * u;
                    for (int i = 0; i < 8; i++) {
                        const float s0 = (float)(i % 4) * 0.08f, sm = (ti - kOrbCharge0 - s0) / 0.42f;
                        if (sm <= 0.f || sm >= 1.f) continue;
                        const float a = (float)i * kTau / 8.f + 4.f * sm * (1.f + 0.15f * (float)(i % 3));
                        const float rr = 0.78f * std::pow(1.f - sm, 1.4f) + r * 0.6f;
                        ellipse(ui.motes[ui.nMotes++], 10, c + V2{std::cos(a) * rr, std::sin(a) * rr}, 0.021f, 0.021f, false);
                    }
                    ui.moteA = 1.f;
                }
                if (ti >= kOrbSqueeze) {  // the anticipation before the split: it shrinks by a third and brightens
                    const float u = (ti - kOrbSqueeze) / (I - kOrbSqueeze);
                    r *= 1.f - 0.35f * std::sin(0.5f * kPi * u);
                    bright = 1.f + 0.4f * u;
                }
                ui.orbA = bright;
                ellipse(ui.orb, 40, at, r * sx, r * sy, false);
                const float glow = ti >= kOrbCharge0 ? 1.f + 0.6f * smooth01(kOrbCharge0, kOrbSqueeze, ti) : 1.f;
                ellipse(ui.halo[0], 40, at, r * 1.7f * glow * sx, r * 1.7f * glow * sy, false);
                ellipse(ui.halo[1], 40, at, r * 2.8f * glow, r * 2.8f * glow, false);
                const float gather = 1.f - smooth01(I - 0.16f, I, ti);  // (its glow draws in as it gathers itself to swell)
                const float caught = smooth01(1.45f, kOrbBeat1, ti);  // (no glow until it's caught)
                ui.haloA[0] = 0.3f * bright * gather * caught;
                ui.haloA[1] = 0.13f * bright * gather * caught;
            }
        }
        ui.nSparkle = 0;
        for (const Sparkle& sp : sparkles) {  // four-point twinkles (at most 10): pop in, turn a little, fade out
            const float age = (t - sp.born) / sp.life;
            if (age < 0.f || age >= 1.f || ui.nSparkle >= 10) continue;
            const float r = sp.size * std::pow(std::sin(kPi * age), 0.7f), rot = 0.8f * age;
            if (r < 0.003f) continue;
            V2* out = ui.sparkle[ui.nSparkle++];
            for (int i = 0; i < 16; i++) {
                const float a = kTau * (float)i / 16.f;
                const float rr = (i & 1) ? r * 0.24f : (((i >> 1) & 1) ? r * 0.55f : r);  // long points on the axes
                out[i] = toPx(sp.p + V2{std::cos(a + rot) * rr, std::sin(a + rot) * rr});
            }
            Contour cs{out, 16};
            box = unite(box, contourBounds(&cs, 1));
        }
        ui.nHeart = 0;
        // The floaters (at most 10). Hearts rise from the bottom, snowflakes drift down from the top,
        // and music notes and bolts reuse the hearts' path with their own outlines (kNote, kBolt).
        // They all sway, turn a little with the sway, and fade in and out softly.
        for (const Heart& h : hearts) {
            const float age = (float)(t - h.born), u = age / h.life;
            if (age < 0.f || u >= 1.f || ui.nHeart >= 10) continue;
            const float sw = std::sin(kTau * h.freq * age + h.ph);
            const V2 c{h.x0 + h.amp * sw, h.snow ? 1.15f - h.vy * age : -1.15f + h.vy * age};
            const float r = h.size * std::min(1.f, age / 0.25f) * (h.snow ? 1.f : 1.f - 0.3f * u),
                        rot = h.snow ? 0.6f * age + h.ph : -0.25f * sw;
            ui.heartA[ui.nHeart] = std::min(1.f, age / 0.2f) * clampf((1.f - u) / 0.35f, 0.f, 1.f) * (h.snow ? 0.9f : 1.f);
            ui.heartSnow[ui.nHeart] = h.snow;
            ui.heartNote[ui.nHeart] = h.note;
            ui.heartBolt[ui.nHeart] = h.bolt;
            V2* out = ui.heart[ui.nHeart++];
            const float cr = std::cos(rot), sr = std::sin(rot);
            for (int i = 0; i < 32; i++) {
                const float a = -kTau * (float)i / 32.f, sa = std::sin(a);
                V2 q;
                if (h.note) {  // a music note: a round head, a stem, a flag
                    q = kNote[i];
                } else if (h.bolt) {  // a little lightning bolt
                    q = kBolt[i];
                } else if (h.snow) {  // six soft arms
                    const float rr = 0.35f + 0.65f * std::pow(std::fabs(std::cos(3.f * a)), 6.f);
                    q = {std::cos(a) * rr, std::sin(a) * rr};
                } else {  // the classic parametric heart curve, scaled to about a unit across
                    q = {16.f * sa * sa * sa / 16.f,
                         (13.f * std::cos(a) - 5.f * std::cos(2.f * a) - 2.f * std::cos(3.f * a) - std::cos(4.f * a) + 2.5f) / 16.f};
                }
                out[i] = toPx(c + V2{q.x * cr - q.y * sr, q.x * sr + q.y * cr} * r);
            }
            Contour cs{out, 32};
            box = unite(box, contourBounds(&cs, 1));
        }
        buildWeather(toPx, box);
        buildClassic(toPx, box);
        buildPowerOn(pr, box);
        const float k = battUi.y;
        ui.batt = false;  // the old battery bar is retired: the battery shows as liquid now (buildLiquid)
        buildLiquid(pr, k);
        ui.on = ui.liq || ui.nSparkle || ui.nHeart || ui.orbA > 0.f || ui.nWx || slime.on || ui.nPwrLayers;  // (the slime: its box, to redraw)
        if (!ui.on) return;
        if (!ui.batt) {
            ui.box = box.empty() ? Box{} : intersect(Box{box.x0 - 2, box.y0 - 2, box.x1 + 2, box.y1 + 2}, Box{0, 0, W, H});
            return;
        }
        // The old battery bar, only reached if ui.batt is switched back on: a rounded outline with a
        // nub, filled to the charge (red-tinged when low), with a bolt cut out of the fill while
        // plugged in. It scales in and out with k.
        const float s = clampf(k, 0.f, 1.2f);
        const float hw = 0.42f * s, hh = 0.19f * s, r = 0.09f * s, th = 0.045f * s;
        auto roundRect = [&](V2* out, int n, float w, float h, float rr, float x0, bool rev) {
            // n points around a rounded rectangle spanning x0..x0+2w, centred vertically
            rr = std::min(rr, std::min(w, h));
            const float cxl = x0 + rr, cxr = x0 + 2.f * w - rr;
            for (int i = 0; i < n; i++) {
                const int j = rev ? n - 1 - i : i;
                const float a = kTau * (float)j / (float)n;
                const float ca = std::cos(a), sa = std::sin(a);
                const float ex = (ca >= 0.f ? cxr : cxl) + rr * ca;
                const float ey = (sa >= 0.f ? h - rr : -(h - rr)) + rr * sa;
                out[i] = toPx(c + V2{ex, ey});
            }
        };
        roundRect(ui.outer, 48, hw, hh, r, -hw, false);
        roundRect(ui.inner, 48, hw - th, hh - th, std::max(r - th, 0.01f), -hw + th, true);
        roundRect(ui.nub, 16, 0.025f * s, 0.075f * s, 0.02f * s, hw + 0.012f * s, false);
        const float gap = 0.03f * s, fw = (hw - th - gap) * clampf(battFill, 0.f, 1.f);
        ui.nFill = 0;
        if (fw > 0.004f) {
            roundRect(ui.fill, 48, fw, hh - th - gap, std::max(r - th - gap, 0.008f), -hw + th + gap, false);
            ui.nFill = 48;
        }
        ui.nBolt = 0;
        if (onPower()) {  // a lightning bolt while it's on power
            const V2 b[8] = {{0.03f, 0.14f}, {-0.07f, -0.01f}, {-0.005f, -0.01f}, {-0.03f, -0.14f},
                             {0.07f, 0.01f}, {0.005f, 0.01f}, {0.03f, 0.14f}, {0.03f, 0.14f}};
            for (int i = 0; i < 7; i++) ui.bolt[i] = toPx(c + b[i] * s);
            ui.nBolt = 7;
        }
        ui.low = hasBattery() && !sn.plugged ? smooth01(25.f, 10.f, sn.battPct) : 0.f;
        Contour cc{ui.outer, 48};
        Contour cn{ui.nub, 16};
        Box bb = unite(unite(contourBounds(&cc, 1), contourBounds(&cn, 1)), box);
        ui.box = intersect(Box{bb.x0 - 2, bb.y0 - 2, bb.x1 + 2, bb.y1 + 2}, Box{0, 0, W, H});
    }

    // The battery display: liquid filling the screen from the bottom, behind the eyes, up to the
    // charge. Green when full, yellow, then red when low (liquidColor). Its surface always moves
    // (two waves running across it, choppier as it's carried or shaken) and stays level as the
    // board is tipped. While charging, bubbles rise and pop at the top. It pours in when shown and
    // drains away after. Only what moves gets redrawn (the surface and the bubbles), so it keeps
    // the full frame rate. The surface is stored as one height per upright column (ui.liqS, up to
    // 640 columns).
    void buildLiquid(const Projector& pr, float k) {
        (void)k;
        ui.liq = battFill > 0.002f || (t < battUntil && k > 0.01f);
        ui.nBub = 0;
        ui.liqBox = {};
        for (Box& b : ui.bubBox) b = {};
        if (!ui.liq) return;
        const int Wu = std::min(W, 640);
        const float Hf = (float)H, Wf = (float)Wu;
        const float lvl = battFill;
        const float base = Hf * (1.f - lvl);  // the surface's row in upright pixels, before waves and tilt
        // Two waves: always a gentle swell, choppier as it pours in or when he's excited. a1, a2
        // are their heights (fractions of the screen), k1, k2 their lengths, ph1, ph2 their speeds.
        const float pour = clampf(std::fabs(battLvl.v) * 1.3f, 0.f, 1.f);
        const float jig = std::max(clampf(2.f * sn.energy, 0.f, 1.f) * 0.6f, pour);
        const float a1 = Hf * (0.012f + 0.022f * jig), a2 = Hf * (0.007f + 0.012f * jig);
        const float k1 = kTau / (0.55f * Wf), k2 = kTau / (0.31f * Wf), ph1 = 2.2f * tw, ph2 = -3.4f * tw + 1.3f;
        // level with the world when tipped (up to 35 degrees), and rocking a little as it sloshes in
        const float slosh = 0.12f * clampf(battLvl.v, -1.5f, 1.5f) * std::sin(kTau * 0.9f * tw);
        const float slope = std::tan(clampf(-level.y, -35.f, 35.f) * kDeg) + slosh;
        float sMin = 1e9f, sMax = -1e9f;
        // The waves are stepped a column at a time by rotating each (sin, cos) pair by one column's
        // angle, rather than calling sin twice per column: sin is slow on the ESP32.
        float s1 = std::sin(0.5f * k1 + ph1), c1 = std::cos(0.5f * k1 + ph1), s2 = std::sin(0.5f * k2 + ph2), c2 = std::cos(0.5f * k2 + ph2);
        const float sk1 = std::sin(k1), ck1 = std::cos(k1), sk2 = std::sin(k2), ck2 = std::cos(k2);
        for (int x = 0; x < Wu; x++) {
            const float fx = (float)x + 0.5f;
            const float s = base + a1 * s1 + a2 * s2 + slope * (fx - 0.5f * Wf);
            const float n1 = s1 * ck1 + c1 * sk1, n2 = s2 * ck2 + c2 * sk2;
            c1 = c1 * ck1 - s1 * sk1, c2 = c2 * ck2 - s2 * sk2;
            s1 = n1, s2 = n2;
            ui.liqS[x] = s;
            sMin = std::min(sMin, s);
            sMax = std::max(sMax, s);
        }
        ui.liqW = Wu;
        // The colours: the charge's colour on the bright top edge, and a darker body so the eyes always
        // stand out against it. If the eyes are close to the liquid's colour, the body goes darker
        // still, or lighter for dark eyes.
        const RGB c = liquidColor(), bg = unpack(P()[P_BG_COLOR]), eyeC = unpack(P()[P_EYE_COLOR]);
        auto lum = [](RGB q) { return 0.2126f * q.r + 0.7152f * q.g + 0.0722f * q.b; };
        auto dist = [](RGB a, RGB b) { return std::sqrt((a.r - b.r) * (a.r - b.r) + (a.g - b.g) * (a.g - b.g) + (a.b - b.b) * (a.b - b.b)); };
        const float eL = lum(eyeC), alike = 1.f - smooth01(0.25f, 0.6f, dist(c, eyeC));  // 1: the same colour as the eyes
        RGB body = mixc(c, bg, 0.36f + 0.24f * alike), top = c;
        if (eL < 0.35f) body = mixc(c, RGB{1.f, 1.f, 1.f}, 0.25f * alike);  // dark eyes: a lighter liquid
        else top = mixc(c, bg, 0.3f * alike);                               // and the bright edge a touch less like them
        // under 20% and not charging: it pulses slowly dim (0.8 Hz), like a warning light, and nothing bubbles
        const bool lowNow = hasBattery() && sn.battPct < 20.f && !(onPower() && sn.battPct < 99.5f);
        if (lowNow) {
            const float k = 0.5f + 0.5f * std::sin(kTau * 0.8f * tw);
            body = mixc(body, bg, 0.45f * k);
            top = mixc(top, bg, 0.35f * k);
        }
        ui.liqTop = top;
        ui.liqBody = body;
        ui.liqBub = mixc(body, top, 0.75f);  // the bubbles: a lighter shade of the liquid
        for (int i = 0; i < kBubN; i++) {
            const Bubble& b = bubs[i];
            if (!b.on) continue;
            const int n = ui.nBub++;
            ui.bubX[n] = b.x, ui.bubY[n] = b.y, ui.bubR[n] = b.r, ui.bubA[n] = b.a, ui.bubPop[n] = b.pop;
            const float R = b.r * (b.pop >= 0.f ? 1.f + 0.5f * b.pop : 1.f) + 2.5f;
            const V2 p0 = pr.turned(V2{b.x - R, b.y - R}), p1 = pr.turned(V2{b.x + R, b.y + R});
            ui.bubBox[i] = intersect(Box{(int)std::floor(std::min(p0.x, p1.x)), (int)std::floor(std::min(p0.y, p1.y)),
                                         (int)std::ceil(std::max(p0.x, p1.x)) + 1, (int)std::ceil(std::max(p0.y, p1.y)) + 1},
                                     Box{0, 0, W, H});
        }
        // What to redraw: the band the surface sits in (buildScene adds last frame's band too, so the
        // strip it moved through as it rises or drains is covered) and each bubble's own box. The rest
        // is the same colour as last frame. The bright edge reaches 4.5 px down, hence the +7; while
        // it pulses low, everything below the surface changes, so all of it is redrawn.
        const float y0 = sMin - 3.f, y1 = lowNow ? Hf : sMax + 7.f;
        const V2 a = pr.turned(V2{0.f, y0}), b = pr.turned(V2{Wf, std::min(y1, Hf)});
        const Box lb{(int)std::floor(std::min(a.x, b.x)), (int)std::floor(std::min(a.y, b.y)), (int)std::ceil(std::max(a.x, b.x)),
                     (int)std::ceil(std::max(a.y, b.y))};
        ui.liqBox = intersect(lb, Box{0, 0, W, H});
    }
    // The bubbles: one now and then (a fizz of them while charging, every 0.08-0.22 s instead of
    // 0.22-0.5 s), starting somewhere down in the liquid and drifting up, wobbling side to side,
    // bigger ones quicker. At the surface each pops over 0.2 s (it swells and fades) and is gone.
    void stepBubbles(float dt) {
        const int Wu = std::min(W, 640);
        const float Hf = (float)H, Wf = (float)Wu;
        const bool charging = onPower() && hasBattery() && sn.battPct < 99.5f;
        const float surf = Hf * (1.f - battFill);
        const bool low = hasBattery() && sn.battPct < 20.f && !charging;  // running low: no bubbles
        if (t < battUntil && battFill > 0.06f && t >= nextBubAt && !pixelStyle() && !low) {
            nextBubAt = t + (charging ? rng.range(0.08f, 0.22f) : rng.range(0.22f, 0.5f));
            for (Bubble& b : bubs)
                if (!b.on) {
                    const float big = rng.f01();
                    b.on = true;
                    b.x0 = b.x = Wf * rng.range(0.24f, 0.76f);
                    b.y = std::min(surf + (Hf - surf) * rng.range(0.35f, 0.85f), Hf * 0.95f);  // inside the liquid, and not below the round screen's edge
                    b.r = Hf * (0.01f + 0.016f * big * big);
                    b.v = Hf * (0.07f + 0.05f * big + 0.03f * rng.f01()) * (charging ? 1.5f : 1.f);
                    b.ph = rng.range(0.f, kTau);
                    b.a = 0.f;
                    b.pop = -1.f;
                    break;
                }
        }
        for (Bubble& b : bubs) {
            if (!b.on) continue;
            if (b.pop >= 0.f) {
                b.pop += dt / 0.2f;
                if (b.pop >= 1.f) b.on = false;
                continue;
            }
            b.y -= b.v * dt;
            b.x = b.x0 + b.r * 0.8f * std::sin(b.ph + 5.f * (float)t);
            b.a = std::min(1.f, b.a + dt / 0.35f);
            const int col = std::clamp((int)b.x, 0, std::max(ui.liqW, 1) - 1);
            const float s = ui.liqW > 0 ? ui.liqS[col] : surf;
            if (b.y - b.r <= s + 1.f || battFill < 0.01f) b.pop = 0.f;  // reached the surface (or it drained): pop
        }
    }
    RGB liquidColor() const {  // by the charge: green from 55% up, yellow around 30%, red at 10% and under
        const float pct = hasBattery() ? sn.battPct : 100.f;
        const RGB green{0.5f, 0.9f, 0.34f}, yellow{1.f, 0.82f, 0.26f}, red{1.f, 0.34f, 0.27f};  // the green is a touch yellow on purpose
        return pct >= 30.f ? mixc(yellow, green, smooth01(30.f, 55.f, pct)) : mixc(red, yellow, smooth01(10.f, 25.f, pct));
    }
    __attribute__((noinline)) void compositeLiquid(Px* buf, int rx, int ry, int rw, int rh) const {  // kept out of render(), which is big enough
        if (!ui.liq || ui.liqW <= 0) return;
        const Projector& pr = wxPr;
        // this band's pixels, upright: the turn is a quarter turn or none, so each step is one of the axes
        const V2 o = pr.upright(V2{(float)rx + 0.5f, (float)ry + 0.5f});
        const V2 dx = pr.upright(V2{(float)rx + 1.5f, (float)ry + 0.5f}) - o, dy = pr.upright(V2{(float)rx + 0.5f, (float)ry + 1.5f}) - o;
        Px body[3], top[3];
        storePx(body, ui.liqBody);
        storePx(top, ui.liqTop);
        const int Wu = ui.liqW;
        auto surface = [&](Px* px, float d) {  // a bright edge, softly into the body, its top edge smoothed
            RGB out = loadPx(px);
            const float edge = clampf(d + 0.5f, 0.f, 1.f);
            const RGB c = mixc(ui.liqTop, ui.liqBody, smooth01(1.5f, 4.5f, d));
            mix(out, c, edge);
            storePx(px, out);
        };
        if (std::fabs(dx.x) < 1e-4f && std::fabs(std::fabs(dx.y) - 1.f) < 1e-4f) {
            // The quarter turn (the board's case): each panel row runs down one upright column, so a
            // row needs one surface height, and the body is a plain run of pixels after (or before) a
            // few blended ones. This is the fast path the board actually takes.
            const float sg = dx.y;
            for (int y = 0; y < rh; y++) {
                const V2 u = o + dy * (float)y;
                const float c = u.y - ui.liqS[std::clamp((int)u.x, 0, Wu - 1)];  // depth below the surface at x = 0; at x it's c + sg * x
                Px* row = buf + (size_t)y * rw * 3;
                // the liquid covers d >= -1, and past d > 4.5 it's plain body colour
                int xa = 0, xb = rw, ba = 0, bb = rw;
                if (sg > 0.f) {
                    xa = std::clamp((int)std::ceil(-1.f - c), 0, rw);
                    ba = std::clamp((int)std::floor(4.5f - c) + 1, xa, rw);
                    for (int x = xa; x < ba; x++) surface(row + x * 3, c + (float)x);
                    for (int x = ba; x < rw; x++) row[x * 3] = body[0], row[x * 3 + 1] = body[1], row[x * 3 + 2] = body[2];
                } else {
                    xb = std::clamp((int)std::floor(c + 1.f) + 1, 0, rw);
                    bb = std::clamp((int)std::ceil(c - 4.5f), 0, xb);
                    for (int x = 0; x < bb; x++) row[x * 3] = body[0], row[x * 3 + 1] = body[1], row[x * 3 + 2] = body[2];
                    for (int x = bb; x < xb; x++) surface(row + x * 3, c - (float)x);
                }
            }
        } else  // any other orientation: a surface lookup per pixel
        for (int y = 0; y < rh; y++) {
            V2 u = o + dy * (float)y;
            Px* px = buf + (size_t)y * rw * 3;
            for (int x = 0; x < rw; x++, px += 3, u = u + dx) {
                const int col = std::clamp((int)u.x, 0, Wu - 1);
                const float d = u.y - ui.liqS[col];  // pixels below the surface: > 0
                if (d < -1.f) continue;
                if (d > 4.5f) {  // the body
                    px[0] = body[0], px[1] = body[1], px[2] = body[2];
                    continue;
                }
                surface(px, d);
            }
        }
        for (int i = 0; i < ui.nBub; i++) {  // bubbles: plain lighter circles, swelling as they fade when they pop
            if (ui.bubA[i] <= 0.f) continue;
            const float pk = ui.bubPop[i] >= 0.f ? ui.bubPop[i] : 0.f;
            const float r = ui.bubR[i] * (1.f + 0.5f * pk), A = ui.bubA[i] * (1.f - pk);
            const V2 cp = pr.turned(V2{ui.bubX[i], ui.bubY[i]});
            const int x0 = std::max(rx, (int)(cp.x - r - 1.f)), x1 = std::min(rx + rw, (int)(cp.x + r + 2.f));
            const int y0 = std::max(ry, (int)(cp.y - r - 1.f)), y1 = std::min(ry + rh, (int)(cp.y + r + 2.f));
            for (int y = y0; y < y1; y++)
                for (int x = x0; x < x1; x++) {
                    const float fx = (float)x + 0.5f - cp.x, fy = (float)y + 0.5f - cp.y;
                    const float kk = clampf(r - std::sqrt(fx * fx + fy * fy) + 0.5f, 0.f, 1.f) * A;
                    if (kk <= 0.f) continue;
                    Px* px = buf + ((size_t)(y - ry) * rw + (x - rx)) * 3;
                    RGB out = loadPx(px);
                    mix(out, ui.liqBub, kk);
                    storePx(px, out);
                }
        }
    }

    // One eye's outlines for this frame (e: 0 left, 1 right). In order: its size, the body outline
    // (and how it bends when closing, smiling or squeezed), where it sits on the face, the lids,
    // the pupil, and the clock digits or mute sign it can melt into. Everything is
    // worked out in the eye's own flat coordinates (loc) and only then put on the sphere and into
    // pixels through EyeXform.
    void buildEye(int e, const Projector& pr, const Mat2& S, float breath, float rollRad, float leanK) {
        const float* p = P();
        EyeScene& E = eye[e];
        if (plan == &kPowerPlan && seq == kPowerOn && bootTuck <= 0.f && !pixelStyle()) {
            // the power-on, before they land: there are no eyes yet (and working them out would cost the
            // board a few milliseconds a frame of its little Saturn)
            E.on = false;
            E.box = Box{};
            E.twinOn = E.pupilOn = false;
            E.nNeck = E.nLidT = E.nLidB = E.nPupil = E.nHole = E.nDigit = 0;
            return;
        }
        const bool toolPic = pictureShowing();  // a picture's out: the eyes blink shut and shrink away (and back)
        const float toolHide = toolPic ? smooth01(0.2f, 0.36f, clockMorph) : 0.f;
        if (toolHide >= 1.f) {
            E.on = false;
            E.box = Box{};
            E.twinOn = E.pupilOn = false;
            E.nNeck = E.nLidT = E.nLidB = E.nPupil = E.nHole = E.nDigit = 0;
            return;
        }
        E.twinOn = false;
        E.nNeck = 0;
        E.light = blob.on ? blob.light : 0.f;
        float pv[POSE_N];
        for (int c = 0; c < POSE_N; c++) pv[c] = pose[e][c].y + perfOff[e][c] + (c == ROLL || c == LEAN ? 0.f : custAdd[e][c]);
        const float exactK = custExactK(), quietK = std::max(custQuietK(), quietS);
        pv[LID_B] = lerpf(lidBLag[e], pv[LID_B], quietK);
        float lbBase = pv[LID_B];  // (before the mood's own lower lid, which is meant)
        if (const float moodLayer = this->moodLayer * (1.f - quietK) * (1.f - plainW); moodLayer > 0.001f) {  // the mood's look (moodW: each mood eases in and out over a couple of seconds)
            MoodTint mt{};
            float pup = 0.f, wsum = 0.f;
            for (int m = 0; m < IM_COUNT; m++) {
                const float w = moodW[m] * moodLayer;
                mt.lidB += w * kMoodTint[m].lidB, mt.lidT += w * kMoodTint[m].lidT, mt.lidAng += w * kMoodTint[m].lidAng;
                mt.flatT += w * kMoodTint[m].flatT, mt.point += w * kMoodTint[m].point;
                pup += w * (kMoodTint[m].pupil - 1.f), wsum += w;
            }
            const float side = e == 1 ? 1.08f : 0.92f;  // (not quite the same both sides)
            const bool room = pv[CHEV] < 0.3f && pv[LID_T] < 0.6f;  // (not over > < or eyes shut)
            if (room && pv[LID_B] < 0.5f) pv[LID_B] = std::max(pv[LID_B], mt.lidB * side);  // (not over a smile's arch)
            if (room) {
                if (mt.lidT > pv[LID_T])
                    pv[LID_T_ANG] += (mt.lidAng / std::max(wsum, 1e-3f) - pv[LID_T_ANG]) * clampf((mt.lidT - pv[LID_T]) * 4.f, 0.f, 1.f);
                pv[LID_T] = std::max(pv[LID_T], mt.lidT * side);
                pv[FLAT_T] = std::max(pv[FLAT_T], mt.flatT);
            }
            pv[POINT] = std::max(pv[POINT], mt.point);
            pv[PUPIL_SZ] *= 1.f + pup;
            // in a good mood a top lid coming down (tired, a half-blink, a slow look) reads as sad: there, it
            // stays up and level, and the eye narrows from below instead, a smiling squint
            const float good = clampf((moodW[IM_CHEERFUL] + moodW[IM_PLAYFUL] + moodW[IM_CONTENT] + moodW[IM_DREAMY]) * moodLayer, 0.f, 1.f);
            if (good > 0.001f && room) {
                const float down = clampf(pv[LID_T], 0.f, 0.6f) * good;
                pv[LID_T] -= 0.8f * down;
                pv[FLAT_T] *= 1.f - 0.6f * good;
                pv[LID_T_ANG] *= 1.f - good;
                if (pv[LID_B] < 0.45f) pv[LID_B] = std::min(0.45f, pv[LID_B] + 0.6f * down);
            }
        }
        {  // a lid or flat only a hair from open is drawn open: a sliver of a line that comes and goes reads as a
           // flicker. A soft knee: next to nothing under ~0.03, eased in to 0.1, and from there just as it was (1 is still 1)
            auto knee = [](float x) {
                constexpr float k = 0.05f;
                return x <= 0.f ? x : (x < 2.f * k ? x * x / (4.f * k) : x - k) / (1.f - k);
            };
            for (int c : {LID_T, FLAT_T, FLAT_B}) pv[c] = knee(pv[c]);
            pv[PUPIL_SZ] *= 1.f - smooth01(0.f, 0.3f, clampf(pv[CHEV], 0.f, 1.f));  // (> <: no pupil, none left on the way)
            // The lower lid's corner cut shows even at a few hundredths, and small leftovers (a mood's tint, a lid
            // easing home) made it flicker up by a hair. So it only shows once the lid has lately been up for real:
            // a gate opens as its recent high point passes 0.08..0.2 and closes only as that high point falls slowly
            // (0.5 a second). Resting hairs never open it; a lid coming down glides all the way to 0 (the gate is
            // still open behind it); going up, it eases in over 0.08..0.2.
            lbPeak[e] = std::max(pv[LID_B], lbPeak[e] - 0.5f * lastStepDt);
            const float lbGate = smooth01(0.08f, 0.2f, lbPeak[e]);
            pv[LID_B] *= lbGate;
            lbBase *= lbGate;
        }
        if (perf) {  // (a take pushes past the pose, but not past what the shapes can do)
            for (int c : {LID_T, LID_B, FLAT_T, FLAT_B, FLAT_IN, CHEV, POINT}) pv[c] = clampf(pv[c], 0.f, 1.f);
            pv[PUPIL_SZ] = clampf(pv[PUPIL_SZ], std::min(0.15f, pose[e][PUPIL_SZ].y), std::max(1.5f, pose[e][PUPIL_SZ].y));
        }
        const float b = std::max(clampf(blink[e], -0.2f, 1.f) * (blob.on ? 1.f - blob.k : 1.f),  // (a ball doesn't blink)
                                 toolPic ? smooth01(0.f, 0.28f, clockMorph) : 0.f),
                    bc = std::max(b, 0.f);
        const bool left = e == 0;
        const bool mirror = left && p[P_LAYOUT_MIRROR] > 0.5f;
        const float angSign = (left && !mirror) ? -1.f : 1.f;

        // Size: base * expression * lean * breathing * poke jelly * lids. Closing the top lid also
        // narrows the eye (by up to 17%) and lifts its bottom (9%), so a shut eye is a smaller
        // crescent sitting a little higher, not a full-width line at the bottom.
        const float lidClose = clampf(pv[LID_T] + (1.f - pv[LID_T]) * b, 0.f, 1.f);
        const float breathS = 1.f + 0.f * breath;  // (no breathing in the eye size: no swelling and shrinking)
        // (purring: slow, soft pulses, like a cat's breathing under your hand)
        const float dzW = dizzy * dizzy * (3.f - 2.f * dizzy);
        const float sleepK = shown == PET_EXPR_ASLEEP ? 1.f : 0.f;
        const float jelly = bounce.y + (jel[e].y - 1.f) - anticipation() + 0.03f * purrK * std::sin(kTau * 1.1f * tw) +
                            0.07f * dzW * std::sin(kTau * 1.7f * tw + (float)e * kPi);  // dizzy: wobbly, out of step
        (void)sleepK;  // (asleep: no swelling breaths either)
        const float tuck = (revealing() ? bootTuck : 1.f) *
                           (1.f - 0.9f * resetHold) *  // shrinking away during the factory-reset hold (all but gone at the end)
                           (1.f - toolHide);           // (and blinking shut, for a picture)
        const float halfH0 = 0.5f * p[P_LAYOUT_HEIGHT] * pv[SCALE_Y] * breathS * jelly * leanK * tuck;
        const float halfW0 = 0.5f * p[P_LAYOUT_WIDTH] * pv[SCALE_X] * breathS * (2.f - jelly) * leanK * tuck;
        const float halfW = halfW0 * (1.f - 0.17f * lidClose);
        const float halfH = halfH0 * (1.f - 0.09f * lidClose) * (1.f - 0.5f * std::min(b, 0.f));

        // The body outline in face-aligned eye coordinates. It's tilted and mirrored here, on its
        // own, so the lids below stay level with the screen rather than tilting with the eye.
        const float tilt = (p[P_SHAPE_TILT] + angSign * pv[TILT]) * kDeg * (1.f - lidClose);  // levels out as it closes
        const float ctl = std::cos(tilt), stl = std::sin(tilt), mir = mirror ? -1.f : 1.f;
        V2 loc[N_BODY];
        // a flat (smiling) bottom rounds off as the lids shut, so the closed crescent stays curved
        genOutline(p, loc, N_BODY, clampf(pv[FLAT_T], 0.f, 1.f), clampf(pv[FLAT_B], 0.f, 1.f) * (1.f - lidClose));
        // The eye isn't a rigid hole: when the pupil darts hard to one side, that side
        // bulges out a little and the far side flattens, as if it's pushing.
        const V2 lead0 = clampDisk({gaze[e][0].y - head[0].y, gaze[e][1].y - head[1].y}, 1.05f);
        const float leadL = len(lead0), push = 0.065f * smooth01(0.3f, 1.f, leadL) * (1.f - lidClose);
        const V2 pushDir = leadL > 1e-4f ? lead0 * (1.f / leadL) : V2{0.f, 0.f};
        float x0 = 1e9f, x1 = -1e9f, yMin = 1e9f, yMax = -1e9f, tipL = 0.f, tipR = 0.f;
        float up[N_BODY];  // how far up each point is, 0..1 (the closing bowl keeps the top a little fuller)
        V2 dirN[N_BODY];   // each point's direction from the eye's centre (unit, before the tilt), for the arch
        float yLow = 1e9f, yHigh = -1e9f;
        // a pointed outer corner: the points nearest it draw out and pinch toward its axis (before the
        // tilt, so the point aims wherever the eye's tilt has its corner)
        const float pointK = clampf(pv[POINT], 0.f, 1.f) * (1.f - lidClose), preOuter = (left ? -1.f : 1.f) * mir;
        // the lower lid: a little LID_B is a lid rising from below, cutting across the round eye in a line
        // with a slight upward bow, slanted (lowest by the nose, rising to the outer corner), meeting the
        // eye's sides in crisp corners, not rounded ones; more and it hands over to the full ∩ arch (below)
        const float lbK = clampf(pv[LID_B], 0.f, 1.f);
        float cutK = cheekOf(lbK);
        if (!custHoldOn) {  // (his own lid on the way between two: no more cut than either shows; a clip's own
                            // lids are kept to its poses' just below, so this one steps aside as a clip takes over)
            float cap = std::max(cheekOf(lbFrom[e]), cheekOf(lbTo[e]));
            if (std::fabs(pv[LID_B] - lbBase) > 1e-4f) cap = std::max(cap, cutK);  // (a mood's own lower lid: as it is)
            cutK += (std::min(cutK, cap) - cutK) * (1.f - custExactK());
        }
        if (!custHoldOn && custCut[0] < 9.f) {  // (a clip's in-between: no more cut than its ends show)
            const float cap = custCut[(e == 1) != poseFlip() ? 1 : 0], xk = custExactK();
            cutK += (std::min(cutK, cap) - cutK) * xk;
        }
        // (the cut stays through a blink: the top lid comes down onto it, below)
        const float cheekK = cutK *
                             (1.f - clampf(pv[CHEV], 0.f, 1.f));
        for (int i = 0; i < N_BODY; i++) {
            V2 q{loc[i].x * halfW, loc[i].y * halfH};
            if (pointK > 0.001f) {
                const float a = std::max(loc[i].x * preOuter, 0.f), w = a * a * a * a;
                q.x += preOuter * pointK * 0.2f * w * halfW;
                q.y *= 1.f - pointK * 0.8f * w;
            }
            if (cheekK > 0.001f) {  // (a soft max, so the lid meets the eye's sides with a small rounded corner)
                const float xn = q.x / std::max(halfW, 1e-6f), yn = q.y / std::max(halfH, 1e-6f);
                // (a slight bow and slant; LID_B_ANG tips it further, LID_B_CRV bows it up (+) or scoops it (-))
                const float slB = 0.3f + 0.6f * clampf(pv[LID_B_ANG], -1.f, 1.f);
                const float bwB = 0.2f + 0.5f * clampf(pv[LID_B_CRV], -0.8f, 1.f);
                const float yc = -1.f + cheekK * (1.f + slB * xn * preOuter - bwB * xn * xn);
                // (it comes in soft, like the bottom of the eye easing flat, and only sharpens into crisp corners
                // once it's properly up: no jump from a round bottom to a cut one)
                const float sk = std::max(0.008f, 0.8f * cheekK * (1.f - smooth01(0.1f, 0.45f, cheekK)));  // (grows from nothing)
                const float h = clampf(0.5f + 0.5f * (yn - yc) / sk, 0.f, 1.f);
                q.y = halfH * (yc + (yn - yc) * h + sk * h * (1.f - h));
            }
            const V2 qn{loc[i].x, loc[i].y};  // (the unit outline)
            const float qnl = len(qn);
            dirN[i] = qnl > 1e-6f ? qn * (1.f / qnl) : V2{1.f, 0.f};
            up[i] = clampf(q.y / std::max(halfH, 1e-6f), 0.f, 1.f);
            loc[i] = {mir * (q.x * ctl - q.y * stl), q.x * stl + q.y * ctl};
            if (push > 0.f) {
                const float r = len(loc[i]), sd = r > 1e-6f ? dot(loc[i], pushDir) / r : 0.f;
                loc[i] = loc[i] * (1.f + push * (sd > 0.f ? sd : 0.55f * sd));
            }
            yLow = std::min(yLow, loc[i].y);
            yHigh = std::max(yHigh, loc[i].y);
        }
        const float inner = left ? 1.f : -1.f;  // which way the nose is, in the eye's own coordinates
        if (const float fi = clampf(pv[FLAT_IN], 0.f, 1.f); fi > 0.001f) {
            // pressed toward the other eye: the side nearest the nose flattens into a D, softly, so its corners stay round
            const float lim = halfW * (1.f - 0.5f * fi);
            for (int i = 0; i < N_BODY; i++) {
                const float xi = inner * loc[i].x;
                if (xi > lim) loc[i].x = inner * (lim + (xi - lim) * 0.12f);
            }
        }
        // Closing (a blink, or eyes shut in sleep) has no lid line cutting across. The outline
        // itself morphs, point by point, into a thin bowl resting on its bottom (thin in the
        // middle, fuller toward the corners), so halfway it's a squat, rounded eye with no corners.
        // Happy eyes (joy, purring, a wink) squeeze the same way into a rounded arch (∩): the
        // outline bends and thins point by point, its ends staying round, like cheeks pushing up.
        const float shut = std::max(bc, smooth01(0.6f, 1.f, pv[LID_T]));
        const float smile = smooth01(0.3f, 1.f, clampf(pv[LID_B], 0.f, 1.f));  // (below ~0.45 it's mostly the cheek, above)
        // Into > < (and back): the eye stays one solid shape all the way. It narrows into a tall rounded bar
        // while the bar's middle pushes toward the nose, bending it into the >; every point of the outline keeps
        // its place around the eye, so it never thins to a line or breaks into slivers. Out is the same, reversed.
        const float chevRaw = clampf(pv[CHEV], 0.f, 1.f);
        const float chevShut = 0.f;
        float xw = 0.f;
        for (int i = 0; i < N_BODY; i++) xw = std::max(xw, std::fabs(loc[i].x));
        const float eyeH = yHigh - yLow;
        const float archTh = eyeH * (0.11f + 0.08f * clampf(pv[LID_B_CRV], 0.f, 1.f));  // the arch's thickness; a wink's is fuller
        const float archSlope = 0.5f * stl / std::max(ctl, 0.2f) * mir;  // half the eye's tilt carries into the arch
        // kArchDrop: how far the arch's ends come down, as a share of the eye's height (more is a
        // rounder, happier arch). kCap: where on the outline the band's round end caps start.
        constexpr float kArchDrop = 0.34f, kCap = 0.75f;
        const float r0 = 0.5f * archTh, straight = std::max(0.95f * xw - r0, 0.f), capS = std::sqrt(1.f - kCap * kCap);
        // Squeezed into a chevron (> <, laughing, scrunched): the same band with round ends, bent at its middle
        // into a V whose point is toward the nose, the corner rounded so the band never folds over itself
        const float chev = smooth01(0.f, 0.7f, chevRaw), bend = smooth01(0.25f, 1.f, chevRaw);
        const float yMidE = 0.5f * (yLow + yHigh), armH = 0.36f * eyeH;
        const float cR = 0.135f * eyeH;  // (the band's half thickness)
        const float alF = std::atan2(armH, 0.92f * xw), LF = std::hypot(0.92f * xw, armH);
        const float cAl = lerpf(0.5f * kPi, alF, bend), cL = lerpf(0.9f * std::max(0.5f * eyeH - cR, 0.f), LF, bend);
        const float cCa = std::cos(cAl), cSa = std::sin(cAl);
        const float cTx = lerpf(0.f, -0.04f * xw, bend) + 0.5f * cL * cCa;  // (the point; the whole shape stays centred)
        const float cArc = 0.5f * cR * (kPi - 2.f * alF);                     // (outline length given to the point's round)
        const float cPer = 2.f * cArc + 4.f * cL + 2.f * kPi * cR;
        const float cNotch = cR * cCa / std::max(cSa, 1e-3f);                 // (where the inner edges meet)
        // a point on the >'s outline, u from -cPer/2 to cPer/2 going round it (0 at the point, + over the top arm);
        // in the eye's own frame with x toward the nose
        auto chevAt = [&](float u) {
            float q = std::fabs(u);
            const V2 T{cTx, 0.f}, dA{-cCa, cSa}, nA{cSa, cCa};
            V2 at;
            if (q < cArc) {
                const float th = (q / std::max(cArc, 1e-6f)) * (0.5f * kPi - cAl);
                at = T + V2{std::cos(th), std::sin(th)} * cR;
            } else if ((q -= cArc) < cL) {
                at = T + dA * q + nA * cR;
            } else if ((q -= cL) < kPi * cR) {
                const float th = 0.5f * kPi - cAl + q / cR;
                at = T + dA * cL + V2{std::cos(th), std::sin(th)} * cR;
            } else {
                q -= kPi * cR;
                at = T + dA * std::max(cL - q, cNotch) - nA * cR;
            }
            return V2{at.x, u < 0.f ? -at.y : at.y};
        };
        for (int i = 0; i < N_BODY; i++) {
            if (smile > 0.f && xw > 1e-6f) {
                // the outline laid out as a capsule (a band with round ends)...
                const float c = dirN[i].x, sn = dirN[i].y;
                float bx, by;
                if (std::fabs(c) <= kCap) {
                    bx = straight * c / kCap;
                    by = sn >= 0.f ? r0 : -r0;
                } else {
                    const float psi = std::asin(clampf(sn / capS, -1.f, 1.f));
                    bx = std::copysign(straight + r0 * std::cos(psi), c);
                    by = r0 * std::sin(psi);
                }
                bx *= mir;
                // ...then bent into the arch, its thickness across the curve
                const float u = bx / xw, u2 = u * u;
                const float arch = yHigh - 0.06f * eyeH - r0 - kArchDrop * eyeH * u2 + archSlope * bx;
                const float d = archSlope - 2.f * kArchDrop * eyeH * u / xw, o = by * (1.f - 0.3f * u2) / std::sqrt(1.f + d * d);
                loc[i] = loc[i] + (V2{bx - d * o, arch + o} - loc[i]) * smile;
            }
            if (chev > 0.f && xw > 1e-6f) {
                const float ph = std::atan2(dirN[i].y, inner * mir * dirN[i].x);  // (round the eye, 0 toward the nose)
                const V2 c = chevAt(ph / (2.f * kPi) * cPer);
                loc[i] = loc[i] + (V2{inner * c.x, yMidE + c.y} - loc[i]) * chev;
            }
        }
        // closing: onto a thin bowl at the bottom, or, with the lower lid up (a cheek or a smile's arch), onto the
        // eye's own lower edge as it is now, so the lids meet there and the bottom never flips shape mid-blink
        float lowY[N_BODY];
        for (int i = 0; i < N_BODY; i++) lowY[i] = std::min(loc[i].y, loc[(N_BODY - i) % N_BODY].y);
        const float slBc = 0.3f + 0.6f * clampf(pv[LID_B_ANG], -1.f, 1.f), bwBc = 0.2f + 0.5f * clampf(pv[LID_B_CRV], -0.8f, 1.f);
        const float shutAll = std::max(shut, chevShut) * (1.f - chev);  // (scrunched into > <, there's nothing to blink)
        for (int i = 0; i < N_BODY; i++) {
            if (shutAll > 0.f) {
                const float u = xw > 1e-6f ? loc[i].x / xw : 0.f, u2 = u * u;
                const float thick = up[i] * (0.02f + 0.11f * u2) * eyeH;
                float tgt = yLow + 0.05f * eyeH * u2 + thick;
                if (cheekK > 0.001f) {  // (the cheek's lid line, as it's cut above: the bowl rests on it)
                    const float xn = clampf(mir * loc[i].x / std::max(halfW, 1e-6f), -1.f, 1.f);
                    tgt = std::max(tgt, halfH * (-1.f + cheekK * (1.f + slBc * xn * preOuter - bwBc * xn * xn)) + thick);
                }
                if (smile > 0.f) tgt = lerpf(tgt, lowY[i] + 0.4f * thick, smile);  // (an arch is a band already: thinner)
                loc[i].y = lerpf(loc[i].y, tgt, shutAll);
            }
            if (blob.on && blob.k > 0.f) {  // the ball of light: each point slides out (or in) onto the ball's outline
                // Each point goes by its direction on the eye's unit outline, not where it is now, so a
                // blink or a smile can't bunch the points up.
                const V2 d{mir * (dirN[i].x * ctl - dirN[i].y * stl), dirN[i].x * stl + dirN[i].y * ctl};
                const float ca = std::cos(blob.axis), sa = std::sin(blob.axis);
                const float al = (d.x * ca + d.y * sa) * blob.sq.x, ac = (-d.x * sa + d.y * ca) * blob.sq.y;
                const V2 q{(al * ca - ac * sa) * (2.f - jelly), (al * sa + ac * ca) * jelly};  // the ball still squashes
                loc[i] = loc[i] + (q * (blob.r * tuck) - loc[i]) * blob.k;
            }
            if (loc[i].x < x0) x0 = loc[i].x, tipL = loc[i].y;
            if (loc[i].x > x1) x1 = loc[i].x, tipR = loc[i].y;
            yMin = std::min(yMin, loc[i].y);
            yMax = std::max(yMax, loc[i].y);
        }

        // The face centre: leaning in scales the eyes' spacing about it, and the head roll turns them about it.
        const V2 fc{0.f, p[P_LAYOUT_Y]};
        // a closing eye narrows mostly from the outer side, so its centre drifts inward a little
        const float inward = 0.66f * (halfW0 - halfW);
        V2 rel{((left ? -0.5f : 0.5f) * p[P_LAYOUT_SPACING] + (left ? -1.f : 1.f) * pv[SPREAD]) * leanK + (left ? inward : -inward),
               (pv[OFF_Y] + 0.13f * lidClose * halfH0) * leanK};
        {  // however big they get, the eyes never touch: they make room instead of merging
            constexpr float kGap = 0.055f;
            // How far it reaches toward the nose, measured along the line between the eyes. Rolled, the
            // eyes' line turns with the whole roll but their shapes only by half of it (see cr2 below), so
            // each shape sits turned back by half the roll against that line: a tall eye's corner can
            // swing in. Measured on the outline itself, so they only make room when they'd really touch.
            const float ch = std::cos(0.5f * rollRad), sh = std::sin(0.5f * rollRad);
            float reach = -1e9f;
            for (int i = 0; i < N_BODY; i++) {
                const float xr = loc[i].x * ch + loc[i].y * sh;
                reach = std::max(reach, left ? xr : -xr);
            }
            const float minX = reach + 0.5f * kGap;
            if (std::fabs(rel.x) < minX) rel.x = (left ? -1.f : 1.f) * minX;
        }
        const float crl = std::cos(rollRad), srl = std::sin(rollRad);
        V2 c = fc + V2{rel.x * crl - rel.y * srl, rel.x * srl + rel.y * crl};
        c = c + V2{slosh[e][0].y + remS.y, slosh[e][1].y};  // the jiggle, plus REM sleep's flicks under the lids
        if (dizzy > 0.01f)  // dizzy: the eyes see-saw, one up as the other goes down
            c.y += 0.03f * dizzy * dizzy * std::sin(kTau * 0.9f * tw + (float)e * kPi);
        if (blob.on) {  // during the split: where the ball (or its halves) is, flying home as it becomes an eye
            const V2 bc = fc + V2{(left ? -1.f : 1.f) * blob.x, 0.f};
            c = bc + (c - bc) * blob.home;
            if (blob.shiver > 0.f) {  // straining to split
                const float ph = (float)e * 1.9f;
                c.x += 0.009f * blob.shiver * std::sin(tw * 89.f + ph);
                c.y += 0.007f * blob.shiver * std::sin(tw * 117.f + ph);
            }
        }
        if (pv[SHIVER] > 0.001f) {  // shivering: two fast sines per axis at unrelated rates, so it trembles rather than buzzes
            const float ph = (float)e * 2.3f;
            c.x += 0.013f * pv[SHIVER] * (0.6f * std::sin(tw * 71.f + ph) + 0.4f * std::sin(tw * 113.f + ph * 1.7f));
            c.y += 0.010f * pv[SHIVER] * (0.6f * std::sin(tw * 83.f + ph * 0.6f) + 0.4f * std::sin(tw * 127.f + ph));
        }

        EyeXform X;
        X.pr = &pr;
        X.c = c;
        X.cr = crl;
        X.sr = srl;
        // The second rotation (cr2, sr2) only takes half the roll he does himself, so he keeps
        // looking at you, but all of the stay-level roll, which turns the whole face rigidly with the world.
        X.cr2 = std::cos(0.5f * rollRad + 0.5f * level.y * kDeg);
        X.sr2 = std::sin(0.5f * rollRad + 0.5f * level.y * kDeg);
        {  // jiggling eyes squash along their motion and bob in depth (sloshZ: a push toward you shrinks them a hair)
            const Mat2 J = velocityStretch(V2{slosh[e][0].v, slosh[e][1].v}, 0.07f, 0.28f);
            const float zk = 1.f + sloshZ.y;
            X.S = mul(mul(J, S), Mat2{zk, 0.f, 0.f, zk});
        }

        for (int i = 0; i < N_BODY; i++) E.body[i] = X.local(loc[i]);

        // Lids. A mood's top lid is a line (level, slanted or scooped) that settles onto the bottom
        // contour as it closes, leaving a thin crescent for sleep. A blink isn't a line coming down:
        // the eye itself squashes, its own rounded top edge (or the mood's lid, if lower) pressed
        // down onto the bottom into a thin bowl and back (above). Happy eyes aren't a lid either
        // (the arch, above). Slants pivot about the outer corner.
        const float xExt = std::max(-x0, x1), span = yMax - yMin;
        const float outer = left ? -1.f : 1.f;
        // The look's own lid line (P_SHAPE_LID: hooded or cat eyes) is always there under whatever
        // the expression does, with its own slant and curve. Wide-eyed moods push it up out of the way.
        const float wide = clampf((pv[SCALE_Y] - 1.f) * 4.f, 0.f, 1.f);
        const float cut = p[P_SHAPE_LID] * (1.f - wide) * (1.f - clampf(pv[LID_B], 0.f, 1.f)) * (1.f - clampf(pv[CHEV], 0.f, 1.f)) *
                          (1.f - peekK) * (blob.on ? 1.f - blob.k : 1.f);  // and it gives way to joy arcs, chevrons, the clock and the ball
        const float ltMood = clampf(pv[LID_T], -0.2f, 1.05f);  // the mood's lid only; blinks are the squash above
        const float lt = ltMood >= 1.f ? ltMood : 1.f - (1.f - ltMood) * (1.f - cut);
        const float fade = 1.f - bc;
        const float wE = std::max(pv[LID_T], 0.f), wL = cut;  // the expression's and the look's shares of the slant and curve
        const float wSum = std::max(wE + wL, 1e-4f);
        const float angT = (wE * pv[LID_T_ANG] + wL * p[P_SHAPE_LID_SLANT]) / wSum * fade * outer;
        const float crvT = (wE * pv[LID_T_CRV] + wL * p[P_SHAPE_LID_CURVE]) / wSum * fade;
        const float hOpen = yMax + 0.05f * span;
        const float xr = xExt * 1.12f;

        float edgeT[N_LID_EDGE], xs[N_LID_EDGE];
        float minT = 1e9f, maxT = -1e9f;
        // The lid only follows the bottom contour once it's most of the way down (hug). Finding the
        // contour is a search of the whole outline for every lid point, so it's skipped until then.
        const float hug = smooth01(0.45f, 0.95f, lt), shutK = lt * (1.f - shut) * (1.f - smile) * (1.f - chev);
        for (int k = 0; k < N_LID_EDGE; k++) {
            const float x = -xr + 2.f * xr * (float)k / (float)(N_LID_EDGE - 1);
            const float u = x / xExt, uc = clampf(u, -1.f, 1.f);
            const float open = hOpen + angT * u * 0.5f * span - crvT * (1.f - uc * uc) * 0.5f * span;
            // Closed: a bowl, thin in the middle and a little thicker toward the corners. A lid part
            // way down is a straight line (a hooded, heavy lid); only near shut does it bend onto the
            // bottom contour (sleep's crescent). Bent the whole way down, a shallow lid's ends would
            // curve up and read as a frown or worried brows.
            const float bowl = std::max(span * (0.025f + 0.045f * uc * uc), 2.f / pr.scale);
            const float closed = hug > 0.f && shutK != 0.f
                                     ? lerpf(yMin + bowl, contourY(loc, N_BODY, x, tipL, tipR, x0, x1, false) + bowl, hug)
                                     : yMin + bowl;
            xs[k] = x;
            edgeT[k] = lerpf(open, closed, shutK);  // shutK leaves out shut, smiling and squeezed eyes: the outline does those
            if (std::fabs(u) <= 1.f) minT = std::min(minT, edgeT[k]);
            maxT = std::max(maxT, edgeT[k]);
        }
        E.nLidT = 0;
        if (minT < yMax) {  // only if the lid reaches the eye; its polygon hugs the eye so it rides the sphere with it
            for (int k = 0; k < N_LID_EDGE; k++) E.lidT[k] = X.local({xs[k], edgeT[k]});
            const float far = std::max(yMax, maxT) + 0.1f * span;
            E.lidT[N_LID_EDGE] = X.local({xr, far});
            E.lidT[N_LID_EDGE + 1] = X.local({-xr, far});
            E.nLidT = N_LID;
        }
        if (blob.on && blob.k > 0.9f) E.nLidT = 0;  // the ball has no lids
        E.nLidB = 0;

        // The pupil is painted on the eyeball: it rolls toward the gaze, foreshortening a little as
        // it goes round the curve (P_D3_EYEBALL), and smears for a frame or two when it darts.
        const float rMin = std::min(halfW, halfH);
        const V2 g = clampDisk({gaze[e][0].y - head[0].y, gaze[e][1].y - head[1].y}, 1.05f);  // how far the gaze leads the head
        const float gl = len(g);
        const V2 dir = gl > 1e-4f ? g * (1.f / gl) : V2{1.f, 0.f};
        const float ang = std::min(gl, 1.05f);
        V2 off = V2{(left ? 1.f : -1.f) * p[P_PUPIL_X] * halfW, p[P_PUPIL_Y] * halfH} +
                 dir * (std::sin(ang) / std::sin(1.f) * p[P_D3_RANGE] * rMin) +
                 V2{pwNow.x * pwScale * halfW + goo[0].y * rMin, pwNow.y * pwScale * halfH + goo[1].y * rMin};
        off.y = lerpf(off.y, yLow + 0.22f * eyeH, 0.6f * shut);  // the pupil sinks with the closing eye
        off.y = lerpf(off.y, yLow - 0.1f * eyeH, smile);          // and drops out of a happy arch
        off.x = lerpf(off.x, -inner * 1.7f * xw, chev);           // and slides out of a squeezed chevron
        {  // inertia: where the eye goes, the pupil gets there a moment late and swings past (springs in physics)
            const V2 px = pr.upright(X.local({0.f, 0.f}));
            const V2 now{(px.x - pr.cx) / pr.scale, (pr.cy - px.y) / pr.scale};
            if (!inertInit) {
                for (int a = 0; a < 2; a++) inert[e][a].reset(a ? now.y : now.x);
                if (e == 1) inertInit = true;
            }
            eyeC[e] = now;
            off = off + clampDisk(V2{inert[e][0].y - now.x, inert[e][1].y - now.y} * 0.6f, 0.3f * rMin);
        }
        const float qx = off.x / (0.82f * halfW), qy = off.y / (0.82f * halfH);
        const float ql = std::sqrt(qx * qx + qy * qy);
        if (ql > 1.f) off = off * (1.f / ql);
        Mat2 M = axisScale(dir, lerpf(1.f, std::cos(ang), p[P_D3_EYEBALL]), 1.f);
        const V2 gv{gaze[e][0].v, gaze[e][1].v};
        M = mul(velocityStretch(gv, 0.03f * p[P_MOTION_STRETCH], 0.45f), M);  // a dart smears for a frame or two
        const float dP = p[P_D3_DEPTH];

        E.pupilOn = p[P_PUPIL_ON] > 0.5f;
        E.nPupil = E.nHole = 0;
        // dizzy: the pupils shrink away and come back as spinning spirals
        const float dz = dizzy * dizzy * (3.f - 2.f * dizzy);
        if (E.pupilOn && dz > 0.4f) {
            V2 sp[N_PUPIL];
            const int n = genSpiral(sp, (left ? -1.f : 1.f) * 1.3f * spinPh, left ? -1.f : 1.f);
            const float k = smooth01(0.4f, 0.9f, dz), rs = 0.8f * rMin * k;
            for (int i = 0; i < n; i++) E.pupil[i] = X.face(off * (1.f - k) + sp[i] * rs, dP);
            E.nPupil = n;
        } else if (E.pupilOn) {
            V2 pu[N_PUPIL], ho[N_HOLE];
            int n = 0, nh = 0;
            const bool made = exactK > 0.5f;  // (a made pose: the look's own pupils, not a face's, hearts or a holiday's)
            const bool hearts = !made && heartPupils();
            const int holShape = !made && t - holidaySwapAt >= kSwap ? holidayShape() : -1;  // swaps once the old pupils have shrunk away
            const int faceShape = made ? -1 : t - faceSwapAt >= kSwap ? facePupil : facePupilPrev;
            const bool special = hearts || holShape >= 0;
            const int shape = hearts ? 3 : holShape >= 0 ? holShape : faceShape >= 0 ? faceShape : (int)(p[P_PUPIL_SHAPE] + 0.5f);
            const float aspect = special ? 1.f : faceShape == 1 ? 0.55f : faceShape >= 0 ? 1.f : p[P_PUPIL_ASPECT];
            {  // the outline depends only on shape and aspect, so the last two are cached rather than rebuilt each frame
                PupilCache* pc = nullptr;
                for (PupilCache& c : pupilCache)
                    if (c.shape == shape && c.aspect == aspect) pc = &c;
                if (!pc) {
                    pc = &pupilCache[pupilCacheNext];
                    pupilCacheNext = (pupilCacheNext + 1) % 2;
                    pc->shape = shape;
                    pc->aspect = aspect;
                    genPupil(shape, aspect, pc->pu, pc->n, pc->ho, pc->nh);
                }
                n = pc->n;
                nh = pc->nh;
                std::memcpy(pu, pc->pu, sizeof(V2) * n);
                std::memcpy(ho, pc->ho, sizeof(V2) * nh);
            }
            // the pupils slowly dilate and narrow a little (up to 8% at the default pulse), on two slow sines
            const float dil = autoMode ? 1.f + 0.08f * p[P_MOTION_PULSE] / 0.6f *
                                                   (0.6f * std::sin(kTau * 0.11f * tw + driftPhase[0]) +
                                                    0.4f * std::sin(kTau * 0.27f * tw + driftPhase[3]))
                                       : 1.f;
            const float rp = p[P_PUPIL_SIZE] * rMin * pv[PUPIL_SZ] * dil * (1.f - smooth01(0.f, 0.4f, dz)) *
                             (1.f - peekK) * pupilSwap() * (blob.on ? blob.pupil : 1.f) *  // gone for the digits, shrunk while heart eyes swap in, none on the ball
                             (special || (faceShape >= 0 && faceShape != 1)
                                  ? std::max(1.f, 0.42f / std::max(p[P_PUPIL_SIZE], 0.05f))
                                  : 1.f);  // hearts, stars and rings are never tiny, whatever the pupil size
            const float tall = 1.f + 0.17f * p[P_MOTION_PULSE] * pulse.y;  // the pupil "pulse"
            for (int i = 0; i < n; i++) pu[i].y *= tall;
            for (int i = 0; i < nh; i++) ho[i].y *= tall;
            for (int i = 0; i < n; i++) E.pupil[i] = X.face(off + mul(M, pu[i] * rp), dP);
            for (int i = 0; i < nh; i++) E.hole[i] = X.face(off + mul(M, ho[i] * rp), dP);
            E.nPupil = n;
            E.nHole = nh;
        }

        // Pictures: the clock and timer digits, and the mute / unmute signs. There's no overlay; the
        // eyes themselves melt into them, the left eye into the left half and the right into the
        // right. Every stroke starts as the whole eye and slides out into place, its outline
        // morphing from the eye's into its own, staggered and overshooting a little, and they all
        // flow back afterwards. Pictures sit flat (no 3D) in the middle of the screen, level like
        // the eyes. clockMorph runs 0..1 for the trip there.
        E.nDigit = 0;
        E.bodyK = 1.f;
        E.digitUnion = clockMorph < 1.f || !digitPicture(picture);  // (a sign's strokes overlap)
        Contour bc2{E.body, N_BODY};
        Box bb = contourBounds(&bc2, 1);
        for (int i = 0; i < E.nDigit; i++) {
            Contour dc{E.digit[i], E.digitN[i]};
            bb = unite(bb, contourBounds(&dc, 1));
        }
        bb = {bb.x0 - 1, bb.y0 - 1, bb.x1 + 1, bb.y1 + 1};
        E.box = intersect(bb, Box{0, 0, W, H});
        E.on = !E.box.empty();
    }

    // -------------------------------------------------------------- render
    //
    // Drawing the scene into a band of the screen (rx, ry, rw, rh) in an RGB buffer of 16 bits a
    // channel (Px), back to front: the battery liquid, the fireworks, the eyes, then the overlays
    // (render() further down calls these). They only read the scene, so several threads can
    // render different bands of the same frame at once, each with its own scratch Arena, as long
    // as nothing calls pet_update meanwhile. Each shape is rasterised to a coverage buffer (Cov)
    // and blended in.

    template <bool kDirect = false>
    void compositeEye(const EyeScene& E, Px* buf, int rx, int ry, int rw, int rh, Arena& arena,
                      uint32_t* prof = nullptr, const Direct565* dx = nullptr) const {
        if (!E.on) return;
        uint32_t t0 = PROF_T();
        const Box clip = intersect(E.box, Box{rx, ry, rx + rw, ry + rh});
        if (clip.empty()) return;
        Contour dg[28], body{E.body, N_BODY}, lidT{E.lidT, E.nLidT}, lidB{E.lidB, E.nLidB};
        const Contour whole[3] = {body, {E.twin, N_BODY}, {E.neck, E.nNeck}};  // mid-split: both eyes and the neck, filled as one
        const int nWhole = E.twinOn ? (E.nNeck ? 3 : 2) : 1;
        const Contour pup[2] = {{E.pupil, E.nPupil}, {E.hole, E.nHole}};
        for (int i = 0; i < E.nDigit; i++) dg[i] = {E.digit[i], E.digitN[i]};
        const bool wantBody = E.bodyK > 0.f, wantPupil = E.pupilOn && E.nPupil;
        {  // reserve exactly the memory these layers need here (on the ESP32 it all has to fit in internal RAM)
            auto need = [&](const Contour* cs, int nc) {
                const Box b = intersect(arena.bounds(cs, nc), clip);
                return b.empty() ? (size_t)0 : (size_t)(b.x1 - b.x0 + 2) * (size_t)(b.y1 - b.y0);
            };
            size_t total = 64;
            if (E.nDigit) total += need(dg, E.nDigit) * (E.digitUnion ? 2 : 1);  // a union needs a second buffer
            if (wantBody) {
                total += need(whole, nWhole);
                if (E.nLidT) total += need(&lidT, 1);
                if (E.nLidB) total += need(&lidB, 1);
                if (wantPupil) total += need(pup, E.nHole ? 2 : 1);
            }
            total += (size_t)(clip.x1 - clip.x0);  // and one row of combined coverage, for the blend
            arena.begin(total);
        }

        Cov cB, cLT, cLB, cP, cD;
        if (E.nDigit) {
            if (E.digitUnion) rasterUnion(dg, E.nDigit, clip, arena, cD);
            else rasterFill(dg, E.nDigit, clip, arena, cD);  // landed digits don't overlap, so one plain fill does
        }
        const bool hasBody = wantBody && rasterFill(whole, nWhole, clip, arena, cB);
        if (!hasBody && !cD.data) return;
        if (hasBody && E.nLidT) rasterFill(&lidT, 1, clip, arena, cLT);
        if (hasBody && E.nLidB) rasterFill(&lidB, 1, clip, arena, cLB);
        if (hasBody && wantPupil) rasterFill(pup, E.nHole ? 2 : 1, clip, arena, cP);
        if (prof) PROF(prof[PR_EYE_RASTER], t0);
        t0 = PROF_T();

        const float* p = P();
        RGB eyeCol = unpack(p[P_EYE_COLOR]);
        // odd pupils: the right eye gets the second pupil colour (not while the two are one shape)
        const bool odd = p[P_PUPIL_ODD] >= 0.5f && !E.twinOn && &E == &eye[1];
        RGB pupCol = heartPupils() ? heartColor()
                     : (holidayNow && t - holidaySwapAt >= kSwap) ? holidayColor()
                                                                  : unpack(p[odd ? P_PUPIL_COLOR2 : P_PUPIL_COLOR]);
        if (const float k = swapK(); k > 0.f) {  // borrowing a friend's colours for a while
            const RGB fe = unpack((float)fr.swapEye), fp = unpack((float)fr.swapPupil);
            eyeCol = {lerpf(eyeCol.r, fe.r, k), lerpf(eyeCol.g, fe.g, k), lerpf(eyeCol.b, fe.b, k)};
            pupCol = {lerpf(pupCol.r, fp.r, k), lerpf(pupCol.g, fp.g, k), lerpf(pupCol.b, fp.b, k)};
        }
        if (E.light > 0.f)  // during the split: still the ball's light, with the eye colour flowing in
            eyeCol = {lerpf(eyeCol.r, kOrbLight.r, E.light), lerpf(eyeCol.g, kOrbLight.g, E.light),
                      lerpf(eyeCol.b, kOrbLight.b, E.light)};
        {  // running on fumes: the eyes dim by up to 25% between 12% and 2% battery
            const float dim = 1.f - 0.25f * smooth01(12.f, 2.f, hasBattery() && !sn.plugged ? sn.battPct : 100.f);
            eyeCol = {eyeCol.r * dim, eyeCol.g * dim, eyeCol.b * dim};
        }
        // solid eye and solid pupil are most of the pixels, so those are written straight in, unblended
        Px eyePx[3], pupPx[3];
        storePx(eyePx, eyeCol);
        storePx(pupPx, pupCol);
        uint16_t eyeV[4][4], pupV[4][4];  // (direct: the two packed, by row & 3, column & 3)
        if (kDirect)
            for (int r = 0; r < 4; r++)
                for (int c = 0; c < 4; c++) {
                    eyeV[r][c] = pack565(eyePx[0], eyePx[1], eyePx[2], dx->dq[r][c], dx->swap);
                    pupV[r][c] = pack565(pupPx[0], pupPx[1], pupPx[2], dx->dq[r][c], dx->swap);
                }
        const bool solid = E.bodyK >= 1.f;
        // a layer's row: values at x for x0 <= x < x1, zero elsewhere (Cov::at without the per-pixel checks)
        struct Row {
            const float* d = nullptr;
            int x0 = 0, x1 = 0;
            inline float at(int x) const { return x >= x0 && x < x1 ? d[x] : 0.f; }
        };
        auto row = [](const Cov& c, int y) {
            Row r;
            if (!c.data || y < c.y0 || y >= c.y0 + c.h) return r;
            r.d = c.data + (size_t)(y - c.y0) * c.stride - c.x0;
            r.x0 = c.x0;
            r.x1 = c.x0 + c.w;
            return r;
        };
        // A row at a time, in passes, each a plain loop over just the pixels its layer covers (the
        // ESP32 hasn't the registers to juggle every layer per pixel). First how much of each pixel
        // is eye (the body less the lids, or the digits) into mrow, then the colours.
        const int cx0 = clip.x0, cw = clip.x1 - clip.x0;
        float* mrow = arena.alloc((size_t)cw);
        const float bodyK = E.bodyK;
        // the part of row r inside [cx0, cx0 + cw), as offsets from cx0
        auto span = [&](const Row& r, int& a, int& b) {
            a = std::max(r.x0, cx0) - cx0;
            b = std::min(r.x1, cx0 + cw) - cx0;
            return r.d && a < b;
        };
        for (int y = clip.y0; y < clip.y1 && mrow; y++) {
            const Row rB = row(cB, y), rLT = row(cLT, y), rLB = row(cLB, y), rD = row(cD, y), rP = row(cP, y);
            int a, b;
            const bool body = span(rB, a, b), digits = rD.d != nullptr;
            if (!body && !digits) continue;
            int lo = cw, hi = 0;  // the pixels with any eye
            int la, lb, ma, mb;
            const bool lidT = span(rLT, la, lb), lidB = span(rLB, ma, mb);
            const float* m = mrow;  // how much of each pixel is eye, for lo <= i < hi
            if (body && !digits && !lidT && !lidB && bodyK == 1.f) {  // (the usual: just the body's own row)
                m = rB.d + cx0;
                lo = a, hi = b;
            } else {
                if (digits) std::memset(mrow, 0, sizeof(float) * (size_t)cw);  // (else only [a, b) is read)
                if (body) {
                    const float* d = rB.d + cx0;
                    for (int i = a; i < b; i++) mrow[i] = d[i] * bodyK;
                    lo = a, hi = b;
                    if (lidT) {  // (m * (1 - lid top) * (1 - lid bottom), in that order)
                        const float* l = rLT.d + cx0;
                        for (int i = std::max(la, a); i < std::min(lb, b); i++) mrow[i] *= 1.f - l[i];
                    }
                    if (lidB) {
                        const float* l = rLB.d + cx0;
                        for (int i = std::max(ma, a); i < std::min(mb, b); i++) mrow[i] *= 1.f - l[i];
                    }
                }
                if (span(rD, la, lb)) {  // (the digits are the eye, melted)
                    const float* d = rD.d + cx0;
                    if (!body) lo = la, hi = lb;  // (nothing else on the row: all zero but these)
                    for (int i = la; i < lb; i++) mrow[i] = std::max(mrow[i], d[i]);
                    lo = std::min(lo, la), hi = std::max(hi, lb);
                } else if (!body) {
                    continue;
                }
            }
            int pa = 0, pb = 0;
            const bool pupil = span(rP, pa, pb);
            const float* pd = pupil ? rP.d + cx0 : nullptr;
            Px* px0 = kDirect ? nullptr : buf + ((size_t)(y - ry) * rw + (cx0 - rx)) * 3;
            uint16_t* o0 = kDirect ? dx->dst + (size_t)(y - dx->ry) * dx->stride + (cx0 - dx->rx) : nullptr;
            const int ph = cx0 & 3;  // (direct: column cx0 + i's dither is (i + ph) & 3)
            const uint16_t* eV = kDirect ? eyeV[y & 3] : nullptr;
            const uint16_t* pV = kDirect ? pupV[y & 3] : nullptr;
            const uint32_t* dqr = kDirect ? dx->dq[y & 3] : nullptr;
            // a pixel blended in full (an edge, the pupil's rim)
            auto blend = [&](int i, float mm, float cp) {
                if (kDirect) {
                    Px t[3] = {dx->bg[0], dx->bg[1], dx->bg[2]};  // (nothing under the eye but the background)
                    blendEyePx(t, eyeCol, pupCol, mm, cp);
                    o0[i] = pack565(t[0], t[1], t[2], dqr[(i + ph) & 3], dx->swap);
                } else {
                    blendEyePx(px0 + (size_t)i * 3, eyeCol, pupCol, mm, cp);
                }
            };
            if (bodyK == 1.f) {  // the usual: the plain eye and pupil written straight in, in runs
                if (!pupil) pa = pb = lo;
                pa = std::min(std::max(pa, lo), hi), pb = std::min(std::max(pb, pa), hi);
                auto fill = [&](int i0, int i1, bool pup) {
                    if (kDirect) run565(o0, i0, i1, pup ? pV : eV, ph);
                    else fillPx(px0 + (size_t)i0 * 3, i1 - i0, pup ? pupPx : eyePx);
                };
                // either side of the pupil: just the eye
                auto plain = [&](int i, int i1) {
                    while (i < i1) {
                        const int32_t mbits = fbits(m + i);
                        if (mbits >= kCovOne) {
                            const int j = solidUntil(m, i + 1, i1);
                            fill(i, j, false);
                            i = j;
                            continue;
                        }
                        if (mbits > kCovEps) blend(i, m[i], 0.f);  // (m > 0.0005)
                        i++;
                    }
                };
                plain(lo, pa);
                for (int i = pa; i < pb;) {
                    const int32_t mbits = fbits(m + i);
                    if (mbits <= kCovEps) {  // (m <= 0.0005)
                        i++;
                        continue;
                    }
                    const int32_t cb = fbits(pd + i);
                    if (mbits >= kCovOne && (cb <= 0 || cb >= kCovOne)) {
                        const bool pup = cb >= kCovOne;
                        const int j = solidWithUntil(m, pd, pup, i + 1, pb);
                        fill(i, j, pup);
                        i = j;
                        continue;
                    }
                    blend(i, m[i], cb > 0 ? pd[i] : 0.f);
                    i++;
                }
                plain(pb, hi);
                continue;
            }
            for (int i = lo; i < hi; i++) {
                const float mm = m[i];
                if (mm <= 0.0005f) continue;
                const float cp = (pupil && i >= pa && i < pb) ? pd[i] * bodyK : 0.f;
                if (solid && mm >= 1.f && (cp <= 0.f || cp >= 1.f)) {
                    if (kDirect) {
                        o0[i] = (cp >= 1.f ? pV : eV)[(i + ph) & 3];
                    } else {
                        const Px* c = cp >= 1.f ? pupPx : eyePx;
                        Px* px = px0 + (size_t)i * 3;
                        px[0] = c[0], px[1] = c[1], px[2] = c[2];
                    }
                    continue;
                }
                blend(i, mm, cp);
            }
        }
        if (prof) PROF(prof[PR_EYE_BLEND], t0);
    }
    // The fireworks, drawn under the eyes. Each has its own colour and fade, so they're filled one
    // at a time, each within its own box.
    void compositeSky(Px* buf, int rx, int ry, int rw, int rh, Arena& arena) const {
        if (!ui.nFw) return;
        const Box band = intersect(ui.skyBox, Box{rx, ry, rx + rw, ry + rh});
        if (band.empty()) return;
        // Burst colours: gold, rose, sky blue, lime, violet, orange. Rockets are a warm white and the
        // flash whiter still. Add or change colours here (kFwColors is the count).
        static const RGB kCol[kFwColors] = {{1.f, 0.8f, 0.3f},   {1.f, 0.33f, 0.45f}, {0.38f, 0.8f, 1.f},
                                            {0.55f, 1.f, 0.45f}, {0.8f, 0.52f, 1.f},  {1.f, 0.56f, 0.2f}};
        const RGB rocket{1.f, 0.86f, 0.62f}, flash{1.f, 0.97f, 0.9f};
        auto fill = [&](const Contour* cs, int nc, const RGB& col, float alpha) {
            if (alpha <= 0.f) return;
            const Box b = intersect(contourBounds(cs, nc), band);
            if (b.empty()) return;
            arena.begin((size_t)(b.x1 - b.x0 + 2) * (size_t)(b.y1 - b.y0) + 64);
            Cov cv;
            if (!rasterFill(cs, nc, b, arena, cv)) return;
            for (int y = b.y0; y < b.y1; y++) {
                Px* px = buf + ((size_t)(y - ry) * rw + (b.x0 - rx)) * 3;
                for (int x = b.x0; x < b.x1; x++, px += 3) {
                    const float k = cv.at(x, y) * alpha;
                    if (k <= 0.f) continue;
                    RGB out = loadPx(px);
                    mix(out, col, std::min(k, 1.f));
                    storePx(px, out);
                }
            }
        };
        for (int s = 0; s < ui.nFw; s++) {
            Contour cs[UiScene::kFwSparks];
            for (int j = 0; j < ui.fwN[s]; j++) cs[j] = {ui.fw[s] + 6 * j, 6};
            fill(cs, ui.fwN[s], ui.fwCol[s] < 0 ? rocket : kCol[ui.fwCol[s]], ui.fwA[s]);
            if (ui.fwFlashA[s] > 0.f) {
                const Contour fl{ui.fwFlash[s], 12};
                fill(&fl, 1, flash, ui.fwFlashA[s]);
            }
        }
    }
    // The timer's ring round the edge: a faint track, and the arc of what's left (round ends), row by row over
    // just the band's pixels (no angles worked out: which side of the two ends' lines a pixel is)
    void compositeRing(Px* buf, int rx, int ry, int rw, int rh) const {
        if (!ui.ring) return;
        const float cx = ui.ringCx, cy = ui.ringCy, R = ui.ringR, hb = 0.5f * ui.ringW;
        // being wound it swells (inward, off the bezel), most of all where your finger is: a bulge that reaches
        // in for it. The band's middle and half-width by how near (in angle) a point is to the finger
        const float open = ui.ringOpen, reach = ui.ringReach, pull = 2.4f * ui.ringW;
        const V2 F = ui.ringF;
        auto shape = [&](float cosd, float* rc, float* hw) {
            // (cut to exactly nothing past 1 radian from the finger, so redrawing just round it is enough)
            constexpr float kCut = 0.0016f;  // exp((cos(1) - 1) * 14)
            const float g = reach > 0.f ? std::max(0.f, std::exp((cosd - 1.f) * 14.f) - kCut) * (1.f / (1.f - kCut)) : 0.f;
            *hw = hb * (1.f + 1.3f * open) + reach * g * hb * 3.f;
            *rc = R + hb - *hw - reach * g * pull;
        };
        const float hwMax = hb * (1.f + 1.3f * open + 3.f * reach), r1 = R + hb, r0 = R + hb - 2.f * hwMax - reach * pull;
        const Box clip = intersect(Box{(int)std::floor(cx - r1) - 1, (int)std::floor(cy - r1) - 1, (int)std::ceil(cx + r1) + 2,
                                       (int)std::ceil(cy + r1) + 2},
                                   Box{rx, ry, rx + rw, ry + rh});
        if (clip.empty()) return;
        const float ph = ui.ringFrac * kTau, sn = std::sin(ph), cs = std::cos(ph);
        const V2 S = ui.ringS, E{S.x * cs - S.y * sn, S.x * sn + S.y * cs};
        float rcS, hwS, rcE, hwE;
        shape(dot(S, F), &rcS, &hwS);
        shape(dot(E, F), &rcE, &hwE);
        const V2 capS = S * rcS, capE = E * rcE;
        const bool big = ph > kPi, none = ui.ringFrac <= 0.f;
        const float arcA = (0.55f + 0.4f * open) * ui.ringA, trackA = (0.09f + 0.07f * open) * ui.ringA;
        const int32_t cP[3] = {(int32_t)(clampf(ui.ringCol.r, 0.f, 1.f) * kPxOne + 0.5f), (int32_t)(clampf(ui.ringCol.g, 0.f, 1.f) * kPxOne + 0.5f),
                               (int32_t)(clampf(ui.ringCol.b, 0.f, 1.f) * kPxOne + 0.5f)};
        const float o1 = (r1 + 1.f) * (r1 + 1.f), i1 = r0 > 1.f ? (r0 - 1.f) * (r0 - 1.f) : -1.f;
        for (int y = clip.y0; y < clip.y1; y++) {
            const float dy = (float)y + 0.5f - cy, dy2 = dy * dy;
            if (dy2 >= o1) continue;
            const float xo = std::sqrt(o1 - dy2), xi = dy2 < i1 ? std::sqrt(i1 - dy2) : -1.f;
            for (int side = 0; side < (xi >= 0.f ? 2 : 1); side++) {
                const float a = xi >= 0.f ? (side ? cx + xi : cx - xo) : cx - xo;
                const float b = xi >= 0.f ? (side ? cx + xo : cx - xi) : cx + xo;
                const int x0 = std::max(clip.x0, (int)std::floor(a)), x1 = std::min(clip.x1, (int)std::ceil(b) + 1);
                Px* px = buf + ((size_t)(y - ry) * rw + (x0 - rx)) * 3;
                for (int x = x0; x < x1; x++, px += 3) {
                    const V2 P{(float)x + 0.5f - cx, dy};
                    const float d = std::sqrt(P.x * P.x + dy2);
                    float rc = R, hw = hb;
                    if (open > 0.f || reach > 0.f) shape(d > 1e-3f ? dot(P, F) / d : 1.f, &rc, &hw);
                    const float band = clampf(rc + hw - d + 0.5f, 0.f, 1.f) * clampf(d - (rc - hw) + 0.5f, 0.f, 1.f);
                    float k = band * trackA;
                    if (!none) {
                        const float cSP = S.x * P.y - S.y * P.x, cPE = P.x * E.y - P.y * E.x;
                        const bool in = big ? !(cSP < 0.f && cPE < 0.f) : (cSP >= 0.f && cPE >= 0.f);
                        float cov = in ? band : 0.f;
                        for (int e2 = 0; e2 < 2; e2++) {  // (round ends)
                            const V2 v = P - (e2 ? capE : capS);
                            const float hr = e2 ? hwE : hwS, dd = v.x * v.x + v.y * v.y;
                            if (dd < (hr + 1.f) * (hr + 1.f)) cov = std::max(cov, clampf(hr - std::sqrt(dd) + 0.5f, 0.f, 1.f));
                        }
                        k = std::max(k, cov * arcA);
                    }
                    const int32_t K = (int32_t)(k * 4096.f + 0.5f);
                    if (K <= 0) continue;
                    for (int ch = 0; ch < 3; ch++) px[ch] = (Px)((int32_t)px[ch] + (((cP[ch] - (int32_t)px[ch]) * K) >> 12));
                }
            }
        }
    }

    void compositeUi(Px* buf, int rx, int ry, int rw, int rh, Arena& arena) const {
        if (!ui.on) return;
        const Box clip = intersect(ui.box, Box{rx, ry, rx + rw, ry + rh});
        if (clip.empty()) return;
        const int bw = clip.x1 - clip.x0, bh = clip.y1 - clip.y0;
        const size_t layer = (size_t)(bw + 2) * (size_t)bh + 64;
        // one layer at a time, so the memory needed stays at one coverage buffer
        auto paint = [&](const Contour* cs, int nc, const RGB& col, float alpha) {
            if (alpha <= 0.f) return;
            arena.begin(layer);
            Cov cv;
            if (!rasterFill(cs, nc, clip, arena, cv)) return;
            for (int y = clip.y0; y < clip.y1; y++) {
                Px* px = buf + ((size_t)(y - ry) * rw + (clip.x0 - rx)) * 3;
                for (int x = clip.x0; x < clip.x1; x++, px += 3) {
                    const float k = cv.at(x, y) * alpha;
                    if (k <= 0.f) continue;
                    RGB out = loadPx(px);
                    mix(out, col, std::min(k, 1.f));
                    storePx(px, out);
                }
            }
        };
        const RGB light = kOrbLight, glow{0.72f, 0.88f, 1.f}, white{1.f, 1.f, 1.f};
        for (int i = 1; i >= 0; i--) {  // the boot ball's two halos (outer first), its motes, then the ball
            Contour h{ui.halo[i], 40};
            paint(&h, 1, glow, ui.haloA[i]);
        }
        if (ui.nMotes) {
            Contour m[8];
            for (int i = 0; i < ui.nMotes; i++) m[i] = {ui.motes[i], 10};
            paint(m, ui.nMotes, light, ui.moteA);
        }
        if (ui.orbA > 0.f) {
            Contour o{ui.orb, 40};
            paint(&o, 1, light, std::min(ui.orbA, 1.f));
        }
        for (int l = 0; l < ui.nPwrLayers; l++) {  // the power-on's shapes (buildPowerOn), layer by layer
            const UiScene::PwrLayer& L = ui.pwrLayer[l];
            if ((L.nc <= 0 && L.kind != UiScene::kPwrRound) || intersect(L.box, clip).empty()) continue;
            if (L.kind == UiScene::kPwrRound) {
                // A plain disc or ring: row by row, visiting only the pixels it touches, with the coverage
                // from each pixel's distance to the centre. The blend is in whole numbers, and only the
                // pixels on the soft edge need a square root; the ones well inside or outside don't.
                const Box lc = intersect(L.box, clip);
                const float o1 = (L.r1 + 1.f) * (L.r1 + 1.f), i1 = L.r0 > 1.f ? (L.r0 - 1.f) * (L.r0 - 1.f) : -1.f;
                const float outA = (L.r1 + 0.5f) * (L.r1 + 0.5f), inA = L.r1 > 0.5f ? (L.r1 - 0.5f) * (L.r1 - 0.5f) : -1.f;
                const float holeA = L.r0 > 0.5f ? (L.r0 - 0.5f) * (L.r0 - 0.5f) : -1.f, holeB = L.r0 > 0.f ? (L.r0 + 0.5f) * (L.r0 + 0.5f) : 0.f;
                const int32_t A = (int32_t)(L.a * 4096.f + 0.5f);
                const int32_t cP[3] = {(int32_t)(clampf(L.col.r, 0.f, 1.f) * kPxOne + 0.5f), (int32_t)(clampf(L.col.g, 0.f, 1.f) * kPxOne + 0.5f),
                                       (int32_t)(clampf(L.col.b, 0.f, 1.f) * kPxOne + 0.5f)};
                for (int y = lc.y0; y < lc.y1; y++) {
                    const float dy = (float)y + 0.5f - L.cy, dy2 = dy * dy;
                    if (dy2 >= o1) continue;
                    const float xo = std::sqrt(o1 - dy2), xi = dy2 < i1 ? std::sqrt(i1 - dy2) : -1.f;
                    for (int side = 0; side < (xi >= 0.f ? 2 : 1); side++) {  // a row through a ring's hole has a span each side
                        const float a = xi >= 0.f ? (side ? L.cx + xi : L.cx - xo) : L.cx - xo;
                        const float b = xi >= 0.f ? (side ? L.cx + xo : L.cx - xi) : L.cx + xo;
                        const int x0 = std::max(lc.x0, (int)std::floor(a)), x1 = std::min(lc.x1, (int)std::ceil(b) + 1);
                        Px* px = buf + ((size_t)(y - ry) * rw + (x0 - rx)) * 3;
                        for (int x = x0; x < x1; x++, px += 3) {
                            const float dx = (float)x + 0.5f - L.cx, d2 = dx * dx + dy2;
                            if (d2 >= outA || d2 <= holeA) continue;
                            int32_t K = A;
                            if (d2 > inA || d2 < holeB) {  // on the soft edge
                                const float d = std::sqrt(d2);
                                float k = clampf(L.r1 - d + 0.5f, 0.f, 1.f);
                                if (L.r0 > 0.f) k *= clampf(d - L.r0 + 0.5f, 0.f, 1.f);
                                K = (int32_t)(k * L.a * 4096.f + 0.5f);
                                if (K <= 0) continue;
                            }
                            for (int ch = 0; ch < 3; ch++) px[ch] = (Px)((int32_t)px[ch] + (((cP[ch] - (int32_t)px[ch]) * K) >> 12));
                        }
                    }
                }
                continue;
            }
            if (L.kind == UiScene::kPwrFill) {
                paint(ui.pwrCs + L.c0, L.nc, L.col, L.a);
                continue;
            }
            // kPwrUnion: each part filled on its own and united. rasterUnion only reads the parts whose
            // bounds reach this band, and the arena only needs room for the layer's own box, not the band's.
            const Box lc = intersect(L.box, clip);
            arena.begin(2 * ((size_t)(lc.x1 - lc.x0 + 2) * (size_t)(lc.y1 - lc.y0) + 64));
            Cov cv;
            if (!rasterUnion(ui.pwrCs + L.c0, L.nc, lc, arena, cv, ui.pwrBox + L.c0)) continue;
            for (int y = cv.y0; y < cv.y0 + cv.h; y++) {
                Px* px = buf + ((size_t)(y - ry) * rw + (cv.x0 - rx)) * 3;
                for (int x = cv.x0; x < cv.x0 + cv.w; x++, px += 3) {
                    const float k = cv.at(x, y) * L.a;
                    if (k <= 0.f) continue;
                    RGB out = loadPx(px);
                    mix(out, L.col, std::min(k, 1.f));
                    storePx(px, out);
                }
            }
        }
        for (int i = 0; i < ui.nSparkle; i++) {  // each in its own little box, since they're scattered all over
            const Contour sc{ui.sparkle[i], 16};
            const Box sb = intersect(contourBounds(&sc, 1), clip);
            if (sb.empty()) continue;
            arena.begin((size_t)(sb.x1 - sb.x0 + 2) * (size_t)(sb.y1 - sb.y0) + 64);
            Cov cv;
            if (!rasterFill(&sc, 1, sb, arena, cv)) continue;
            for (int y = sb.y0; y < sb.y1; y++) {
                Px* px = buf + ((size_t)(y - ry) * rw + (sb.x0 - rx)) * 3;
                for (int x = sb.x0; x < sb.x1; x++, px += 3) {
                    const float k = cv.at(x, y);
                    if (k <= 0.f) continue;
                    RGB out = loadPx(px);
                    mix(out, white, std::min(k, 1.f));
                    storePx(px, out);
                }
            }
        }
        if (ui.nHeart) {  // each has its own fade, so one at a time, each within its own box
            const RGB hcHeart = heartColor(), hcSnow{0.93f, 0.97f, 1.f}, hcNote = unpack(P()[P_EYE_COLOR]), hcBolt{1.f, 0.86f, 0.25f};
            for (int i = 0; i < ui.nHeart; i++) {
                const Contour hcs{ui.heart[i], 32};
                const Box hb = intersect(contourBounds(&hcs, 1), clip);
                if (hb.empty() || ui.heartA[i] <= 0.f) continue;
                arena.begin((size_t)(hb.x1 - hb.x0 + 2) * (size_t)(hb.y1 - hb.y0) + 64);
                Cov cv;
                if (!rasterFill(&hcs, 1, hb, arena, cv)) continue;
                for (int y = hb.y0; y < hb.y1; y++) {
                    Px* px = buf + ((size_t)(y - ry) * rw + (hb.x0 - rx)) * 3;
                    for (int x = hb.x0; x < hb.x1; x++, px += 3) {
                        const float kk = cv.at(x, y) * ui.heartA[i];
                        if (kk <= 0.f) continue;
                        RGB out = loadPx(px);
                        mix(out, ui.heartBolt[i] ? hcBolt : ui.heartNote[i] ? hcNote : ui.heartSnow[i] ? hcSnow : hcHeart, std::min(kk, 1.f));
                        storePx(px, out);
                    }
                }
            }
        }
        for (int i = 0; i < ui.nWx; i++) {  // the weather: each shape its own colour and fade, its contours as one
            const UiScene::WxShape& sh = ui.wx[i];
            Contour cs[10];
            const int nc = std::min(sh.nc, 10);
            for (int c = 0; c < nc; c++) cs[c] = {ui.wxPts + sh.off + c * sh.n, sh.n};
            const Box wb = intersect(contourBounds(cs, nc), clip);
            if (wb.empty()) continue;
            arena.begin((size_t)(wb.x1 - wb.x0 + 2) * (size_t)(wb.y1 - wb.y0) + 64);
            Cov cv;
            if (!rasterFill(cs, nc, wb, arena, cv)) continue;
            const RGB col = unpack((float)sh.col);
            Px solid[3];
            storePx(solid, col);
            const bool opaque = sh.a >= 0.999f;
            for (int y = wb.y0; y < wb.y1; y++) {
                Px* px = buf + ((size_t)(y - ry) * rw + (wb.x0 - rx)) * 3;
                for (int x = wb.x0; x < wb.x1; x++, px += 3) {
                    const float kk = cv.at(x, y) * sh.a;
                    if (kk <= 0.f) continue;
                    if (opaque && kk >= 0.999f) {  // fully inside: a run of plain colour at once, no blend
                        int n = 1;
                        while (x + n < wb.x1 && cv.at(x + n, y) >= 0.999f) n++;
                        fillPx(px, n, solid);
                        x += n - 1, px += 3 * (n - 1);
                        continue;
                    }
                    RGB out = loadPx(px);
                    mix(out, col, std::min(kk, 1.f));
                    storePx(px, out);
                }
            }
        }
        if (!ui.batt) return;  // the retired battery bar below only draws if ui.batt is turned back on
        const Contour ring[2] = {{ui.outer, 48}, {ui.inner, 48}}, nub{ui.nub, 16}, fill{ui.fill, ui.nFill},
                      bolt{ui.bolt, ui.nBolt};
        {  // reserve exactly what its layers need
            auto need = [&](const Contour* cs, int nc) {
                const Box b = intersect(contourBounds(cs, nc), clip);
                return b.empty() ? (size_t)0 : (size_t)(b.x1 - b.x0 + 2) * (size_t)(b.y1 - b.y0);
            };
            arena.begin(64 + need(ring, 2) + need(&nub, 1) + (ui.nFill ? need(&fill, 1) : 0) +
                        (ui.nBolt ? need(&bolt, 1) : 0));
        }
        Cov cO, cF, cN, cB;
        rasterFill(ring, 2, clip, arena, cO);
        rasterFill(&nub, 1, clip, arena, cN);
        if (ui.nFill) rasterFill(&fill, 1, clip, arena, cF);
        if (ui.nBolt) rasterFill(&bolt, 1, clip, arena, cB);
        const float* p = P();
        const RGB eyeCol = unpack(p[P_EYE_COLOR]), bg = unpack(p[P_BG_COLOR]);
        RGB fillCol = eyeCol;
        mix(fillCol, RGB{1.f, 0.33f, 0.28f}, ui.low);
        for (int y = clip.y0; y < clip.y1; y++) {
            Px* px = buf + ((size_t)(y - ry) * rw + (clip.x0 - rx)) * 3;
            for (int x = clip.x0; x < clip.x1; x++, px += 3) {
                const float o = std::max(cO.at(x, y), cN.at(x, y));
                float f = cF.at(x, y);
                const float bo = cB.at(x, y);
                if (o <= 0.f && f <= 0.f && bo <= 0.f) continue;
                RGB out = loadPx(px);
                if (o > 0.f) mix(out, eyeCol, o);
                if (f > 0.f) mix(out, fillCol, f * (1.f - bo));
                if (bo > 0.f) mix(out, f > 0.5f ? bg : eyeCol, bo);  // the bolt: cut out of the fill, solid over the empty part
                storePx(px, out);
            }
        }
    }

    // ------------------------------------------------- the ASCII face (look.style = ASCII)
    //
    // Hex drawn in characters, as its own design rather than a filter over the vector eyes. His
    // shapes are hand-made sprites (pet_ascii.h) on a grid kPixN big pixels across. Each pixel is
    // two characters wide, since characters are twice as tall as they are wide. pixCharify picks
    // them: edges become / \ | - _ depending on which neighbours are inside, the eye is filled
    // with = (- where shaded), and pupils are @ with a * glint.
    //
    // The brain is shared with the vector face (moods, gaze, blinks, bounces, the sequences); only
    // the drawing differs. It updates on its own tick (kPixHz), so it moves a whole pixel at a
    // time, blinks in three frames, squashes and stretches by whole rows, and its fill flickers
    // now and then like a live terminal. Extras are characters too: , tears, a ' bead of sweat,
    // . o O sleep bubbles, * sparkles, and when dizzy the pupils spin through | / - and back.
    // The boot types his eyes out like a terminal (pixBoot), new eyes scramble into noise and
    // decode (pixRoll), and the clock is big digits made of #.
    enum PixInk : uint8_t {
        PX_BG, PX_EYE, PX_SHADE, PX_PUPIL, PX_HI, PX_TEAR, PX_HEART, PX_SPARK, PX_ANGER, PX_DIM, PX_WHITE,
        PX_LOW, PX_BOLT, PX_GEYE, PX_GSHADE, PX_GPUPIL, PX_LIQ, PX_LIQTOP, PX_N  // the G inks are a visiting friend's own colours
    };
    uint8_t pix[kPixN * kPixN] = {};  // the sprite grid this tick: one PixInk per big pixel
    static constexpr int kTxtW = 2 * kPixN, kTxtH = kPixN;  // character cells: two to a sprite pixel
    char pixCh[kTxtW * kTxtH] = {};                        // a character placed on purpose (0: chosen from the shape)
    uint8_t txtInk[kTxtW * kTxtH] = {}, txtGlyph[kTxtW * kTxtH] = {};  // what's on screen now (glyph 0: blank)
    uint8_t txtPrevInk[kTxtW * kTxtH] = {}, txtPrevGlyph[kTxtW * kTxtH] = {};  // last tick's, to redraw only changed cells
    std::vector<uint8_t> glyphMask;  // each glyph's coverage at the current cell size, 0..255
    int glyphCw = 0, glyphChh = 0;
    float pixScramble = 0.f;  // new eyes: how much of them is churning characters
    float pixType = -1.f;     // in the boot, how far his eyes have been typed out (0..1; < 0: all there)
    RGB pixPal[PX_N];
    float pixTickT = 1.f;
    int pixTicks = 0;
    bool pixWas = false, pixChanged = true;
    int pixRows = -1;  // while the eyes load in, how many rows are in (each new row gets a little haptic tick)
    bool pixPopped = false;

    bool pixelStyle() const { return P()[P_LOOK_STYLE] > 0.5f; }
    int txtCw() const { return std::max(1, std::min(W, H) / kTxtW); }  // a character cell's width in pixels (cells are w x 2w)
    static int glyphOf(char c) {
        for (int i = 0; i < kAsciiGlyphN; i++)
            if (kAsciiGlyphs[i].ch == c) return i + 1;
        return 0;
    }

    struct PixBmp {  // a sprite being drawn: w x h inks, up to 16 x 16
        int w = 0, h = 0;
        uint8_t v[16 * 16] = {};
        uint8_t at(int x, int y) const { return x >= 0 && y >= 0 && x < w && y < h ? v[y * 16 + x] : 0; }
    };
    static uint8_t pixInk(char ch) {  // the letters used in pet_ascii.h's sprite rows
        switch (ch) {
            case 'E': return PX_EYE;
            case 'D': return PX_SHADE;
            case 'P': return PX_PUPIL;
            case 'H': return PX_HI;
            case 'S': return PX_SPARK;
            case 'R': return PX_HEART;
            case 'A': return PX_ANGER;
            case 'W': return PX_WHITE;
            case 'Y': return PX_BOLT;
            default: return PX_BG;
        }
    }
    static PixBmp pixLoad(const char* const* rows, int maxRows, bool mirror) {
        PixBmp b;
        b.h = std::min(pixH(rows, maxRows), 16);
        b.w = std::min(pixW(rows, b.h), 16);
        for (int y = 0; y < b.h; y++)
            for (int x = 0; x < b.w; x++) b.v[y * 16 + x] = pixInk(rows[y][mirror ? b.w - 1 - x : x]);
        return b;
    }
    // A sprite squashed or stretched by whole rows and columns (nearest neighbour), always keeping
    // the first and last of each so the outline stays clean, the way a sprite artist redraws a frame.
    static PixBmp pixResize(const PixBmp& s, int w, int h) {
        PixBmp b;
        b.w = std::max(1, std::min(w, 16));
        b.h = std::max(1, std::min(h, 16));
        for (int y = 0; y < b.h; y++) {
            const int sy = b.h == 1 ? s.h / 2 : (int)std::lround((float)y * (float)(s.h - 1) / (float)(b.h - 1));
            for (int x = 0; x < b.w; x++) {
                const int sx = b.w == 1 ? s.w / 2 : (int)std::lround((float)x * (float)(s.w - 1) / (float)(b.w - 1));
                b.v[y * 16 + x] = s.at(sx, sy);
            }
        }
        return b;
    }
    void pixPut(int x, int y, uint8_t ink, const char* two = nullptr) {  // two: force this pair of characters
        if (x < 0 || y < 0 || x >= kPixN || y >= kPixN) return;
        const float dx = (float)x + 0.5f - 0.5f * kPixN, dy = (float)y + 0.5f - 0.5f * kPixN;
        if (dx * dx + dy * dy > 0.25f * kPixN * kPixN + 4.f) return;  // off the round screen
        pix[y * kPixN + x] = ink;
        pixCh[y * kTxtW + 2 * x] = two ? two[0] : 0;
        pixCh[y * kTxtW + 2 * x + 1] = two ? two[1] : 0;
    }
    void pixArt(const PixArt& a, int cx, int cy, uint8_t as = PX_BG) {  // centred on (cx, cy); `as`: draw it all in one ink
        const PixBmp b = pixLoad(a.rows, 8, false);
        for (int y = 0; y < b.h; y++)
            for (int x = 0; x < b.w; x++)
                if (const uint8_t k = b.at(x, y)) pixPut(cx - b.w / 2 + x, cy - b.h / 2 + y, as ? as : k);
    }
    static int pixCellOf(float f) { return (int)std::floor(0.5f * kPixN + f * 0.5f * kPixN); }  // face units -> grid

    // Which sprite each eye wears for an expression x (v picks between variants); r is the right
    // eye's own sprite if it has one, else it mirrors the left. This table is where to change how a
    // face looks in ASCII, or to give a new expression its sprite.
    static void pixFace(int x, int v, const PixSprite*& l, const PixSprite*& r) {
        r = nullptr;
        auto pick = [&](std::initializer_list<const PixSprite*> s) { return *(s.begin() + (v % (int)s.size())); };
        switch (x) {
            case PET_EXPR_NEUTRAL: l = pick({&kPixNeutral, &kPixRound, &kPixBlock}); break;
            case PET_EXPR_HAPPY: case PET_EXPR_WINK: case XP_CONTENT: case XP_GROOVE: case PET_EXPR_LOVE: 
                l = pick({&kPixHappy, &kPixGlad}); break;
            case PET_EXPR_JOY: case XP_PURR: case XP_GROOVE_SHUT: l = pick({&kPixJoy, &kPixArch}); break;
            case XP_BLISS: l = &kPixArch; break;
            case XP_BEAM: l = &kPixBeam; break;
            case XP_DELIGHT: case XP_WHEE: case PET_EXPR_EXCITED: case XP_CHARGED: l = &kPixDelight; break;
            case PET_EXPR_LAUGHING: l = &kPixChevron; break;
            case XP_SLY: case PET_EXPR_PROUD: case XP_SMUG: l = &kPixSly; break;
            case XP_MISCHIEF: l = &kPixNeutral; r = &kPixSly; break;
            case XP_GIDDY: l = pick({&kPixJoy, &kPixArch}); break;
            case PET_EXPR_SAD: case XP_SIGH: l = pick({&kPixSad, &kPixGlum}); break;
            case PET_EXPR_POUTY: l = &kPixGlum; break;
            case XP_SULK: l = &kPixLidded; break;
            case PET_EXPR_ANGRY: l = pick({&kPixAngry, &kPixFurious}); break;
            case PET_EXPR_SURPRISED: case XP_POP: case XP_HIC: case XP_STARTLE: case XP_NOTICE: case XP_LISTEN:
            case XP_STARE: case XP_STRAIN: case XP_PUPPY: case XP_FLINCH: l = &kPixWide; break;
            case PET_EXPR_SCARED: case XP_INHALE: case XP_GASP: l = &kPixTall; break;
            case PET_EXPR_SUSPICIOUS: case XP_PEER: l = &kPixHeavy; r = &kPixLidded; break;
            case PET_EXPR_CURIOUS: l = &kPixNeutral; r = &kPixWide; break;
            case PET_EXPR_SLEEPY: case XP_AH: case XP_DROOP: l = &kPixSleepy; break;
            case XP_DROWSY: case XP_NOD: case XP_GROGGY: l = &kPixDrowsy; break;
            case PET_EXPR_ASLEEP: l = &kPixShut; break;
            case PET_EXPR_ANXIOUS: l = &kPixWorried; break;
            case PET_EXPR_ANNOYED: case PET_EXPR_BORED: l = &kPixHeavy; break;
            case XP_STRETCH: case XP_YAWN: case XP_CHOO: case XP_WISH: l = &kPixSqueeze; break;
            case XP_DREAMY: case XP_RELAXED: case PET_EXPR_DIZZY: l = &kPixRound; break;
            default: l = &kPixNeutral; break;
        }
    }
    static int pixPupilFor(int x, int kind) {  // some faces want a bigger or smaller pupil than their sprite has
        switch (x) {
            case XP_STARTLE: return PUP_DOT;
            case PET_EXPR_SURPRISED: case XP_STARE: case XP_STRAIN: case XP_HIC: return PUP_SMALL;
            case XP_GASP: return PUP_DOT;
            case PET_EXPR_POUTY: return PUP_BIG;
            case XP_PUPPY: case XP_WHEE: case XP_DREAMY: case PET_EXPR_LOVE: case PET_EXPR_EXCITED: return PUP_BIG;
            default: return kind;
        }
    }

    // How to draw the eyes this tick. Normally all defaults; the boot's and new eyes' timelines use
    // it to draw them part-made.
    struct PixHow {
        int rows = -1;           // only the top `rows` rows (loading in); -1: all
        int whiteTail = 0;       // ...the last few of them still white
        int pupil = -2;          // a pupil size to use instead of the face's (-1: none, -2: the face's own)
        float fold = 0.f;        // 0..1: rows gone from the top (folding away into the clock)
        float collapse = 0.f;    // 0..1: squashed to a line, then to its middle pixel (meant for new eyes; nothing sets it now)
    };

    // This pet's eyes into `cv`'s grid. Usually cv is itself; when this pet is visiting a friend,
    // cv is the host and asGuest draws them in the guest inks.
    void pixEyes(pet& cv, bool asGuest, const PixHow& how) const {
        const float* p = P();
        const PixSprite *sl, *sr;
        const int face = shown == PET_EXPR_NEUTRAL && !seq && autoMode && moodW[imood] > 0.5f ? kMoodPix[imood] : shown;  // at rest, the mood's own sprite
        pixFace(face, shownVar, sl, sr);
        const float sk = std::max(stageKk, 0.05f);
        const float k = sk * (1.f - 0.9f * resetHold);
        const int tick = cv.pixTicks;
        // First each eye's frame: its sprite, then any blink, squash or stretch.
        PixBmp bm[2];
        const PixSprite* spr[2];
        int restH[2], pupK[2];
        for (int e = 0; e < 2; e++) {
            const bool left = e == 0;
            const PixSprite* sp = (!left && sr) ? sr : sl;
            // one eye shut or smiling on its own (a wink, a flinch) swaps that eye's sprite
            const float lt = pose[e][LID_T].y, lb = pose[e][LID_B].y, lt2 = pose[1 - e][LID_T].y, lb2 = pose[1 - e][LID_B].y;
            if (pose[e][CHEV].y > 0.55f) sp = &kPixChevron;  // squeezed: > <
            else if (lb > 0.6f && lb - lb2 > 0.35f) sp = &kPixJoy;
            else if (lt > 0.8f && lt - lt2 > 0.35f) sp = &kPixSqueeze;
            PixBmp b = pixLoad(sp->rows, 14, !left);  // sprites are drawn as the left eye; the right is mirrored
            restH[e] = b.h;
            int pup = pixPupilFor(face, sp->pupil);
            // a blink in three frames: half shut (squashed onto its bottom), shut, then back
            if (sp->pupil != PUP_NONE && !asleep) {
                if (blink[e] > 0.72f) {
                    b = pixLoad(kPixShut.rows, 14, !left);
                    pup = PUP_NONE;
                } else if (blink[e] > 0.3f) {
                    b = pixResize(b, b.w, std::max(2, (int)std::lround((float)b.h * 0.42f)));
                }
            }
            // squash and stretch by whole rows (up to 3), and the other way by columns
            const float jelly = bounce.y + (jel[e].y - 1.f) - anticipation();
            const int dr = std::max(-3, std::min(3, (int)std::lround((jelly - 1.f) * (float)restH[e] * 1.1f)));
            if (dr != 0 && b.h > 2) b = pixResize(b, b.w - (int)std::lround(0.6f * (float)dr), b.h + dr);
            if (k < 0.97f) b = pixResize(b, (int)std::lround((float)b.w * k), (int)std::lround((float)b.h * k));
            if (how.collapse > 0.f) {  // squashed to a line, then to the middle pixel
                const float c = how.collapse;
                b = pixResize(b, c < 0.6f ? b.w : (int)std::lround((float)b.w * (1.f - (c - 0.6f) / 0.4f)),
                              (int)std::lround((float)b.h * std::max(0.f, 1.f - c / 0.6f)));
                pup = PUP_NONE;
            }
            bm[e] = b;
            spr[e] = sp;
            pupK[e] = pup;
        }
        // Where the brain has the eyes, in big pixels. They move sideways together (the ASCII face has
        // no 3D to bring them closer as the head turns), never touching and never far off the screen
        // (2.5 pixels each way), and each at its own height (for a tilt or a see-saw).
        const float mid = clampf(0.5f * (eyeC[0].x + eyeC[1].x) * 0.5f * kPixN * 0.7f, -2.5f, 2.5f);
        const float half = std::max(5.f * sk, 0.5f * (float)(bm[0].w + bm[1].w) * 0.5f + 0.5f);
        for (int e = 0; e < 2; e++) {
            const bool left = e == 0;
            const PixBmp& b = bm[e];
            const PixSprite* sp = spr[e];
            int pup = pupK[e];
            // sliding off the screen, or sharing it with a friend: they go wherever the brain says, no limits
            const bool roam = sk < 0.97f || len(slideOff) > 0.02f || len(stageP) > 0.02f;
            const float fy = -(eyeC[e].y - p[P_LAYOUT_Y]) * 0.5f * kPixN;
            const float cx = 0.5f * kPixN + (roam ? (eyeC[0].x + eyeC[1].x) * 0.25f * kPixN : mid) + (left ? -half : half);
            const float cy = 0.5f * kPixN + (roam ? fy : clampf(fy * 0.8f, -2.5f, 2.5f));
            int x0 = (int)std::lround(cx - 0.5f * (float)b.w);
            const int bottom = (int)std::lround(cy + 0.5f * (float)restH[e] * k);
            const int y0 = bottom - b.h;
            if (pose[e][SHIVER].y > 0.25f && (tick & 1)) x0 += left ? -1 : 1;  // trembling: out a pixel every other tick
            if (remOn && std::fmod(t, 0.9f) < 0.15f) x0 += 1;                    // dreaming: a flick every 0.9 s
            const uint8_t eyeInk = asGuest ? PX_GEYE : PX_EYE, shadeInk = asGuest ? PX_GSHADE : PX_SHADE;
            for (int y = 0; y < b.h; y++) {
                if (how.rows >= 0 && y >= how.rows) break;
                if (y < (int)std::lround(how.fold * (float)b.h)) continue;
                const bool white = how.collapse > 0.6f || (how.rows >= 0 && y >= how.rows - how.whiteTail);
                for (int x = 0; x < b.w; x++) {
                    const uint8_t v = b.at(x, y);
                    if (!v) continue;
                    cv.pixPut(x0 + x, y0 + y, white ? (uint8_t)PX_WHITE : v == PX_SHADE ? shadeInk : eyeInk);
                }
            }
            if (how.pupil != -2) pup = how.pupil;
            if (how.rows >= 0 || how.fold > 0.f) pup = how.pupil != -2 ? how.pupil : PUP_NONE;
            if (k < 0.7f && pup >= PUP_NORMAL && pup < PUP_SMALL) pup = pup == PUP_BIG ? PUP_NORMAL : PUP_SMALL;
            if (pup >= 0) {  // the pupil: drawn only over the eye's own pixels, so lids and blinks hide it
                const PixArt* art = &kPixPupil[pup];
                const int shape = (int)(p[P_PUPIL_SHAPE] + 0.5f);
                if (pup <= PUP_BIG && !asGuest) {
                    if (p[P_PUPIL_SIZE] < 0.25f) art = &kPixPupil[PUP_SMALL];
                    else if (shape == 1) art = &kPixPupilSlit;
                    else if (shape == 3) art = &kPixPupilHeart;
                    else if (shape == 4) art = &kPixSparkle[1];
                    else if (shape == 5) art = &kPixPupilRing;
                }
                if (heartPupils()) art = &kPixPupilHeart;
                if (dizzy > 0.4f) art = &kPixSwirl[(tick / 2) % 4];
                const PixBmp pb = pixLoad(art->rows, 8, false);
                const V2 g = clampDisk({gaze[e][0].y - head[0].y, gaze[e][1].y - head[1].y}, 1.f);
                const int rx = std::max(0, (b.w - pb.w) / 2 - 1), ry = std::max(0, (b.h - pb.h) / 2 - 1);
                const int ax = (left ? 1 : -1) * sp->px;
                const int px0 = x0 + (b.w - pb.w) / 2 + ax + (int)std::lround(g.x * (float)rx);
                const int py0 = y0 + (b.h - pb.h) / 2 + sp->py + (int)std::lround(-g.y * (float)ry);
                const uint8_t pupInk = asGuest ? PX_GPUPIL : (heartPupils() ? PX_HEART : PX_PUPIL);
                for (int y = 0; y < pb.h; y++)
                    for (int x = 0; x < pb.w; x++) {
                        const uint8_t v = pb.at(x, y);
                        if (!v || !b.at(px0 + x - x0, py0 + y - y0)) continue;
                        cv.pixPut(px0 + x, py0 + y, v == PX_HI ? (uint8_t)PX_HI : pupInk);
                    }
            }
            if (asGuest || how.rows >= 0 || how.collapse > 0.f) continue;
            // Little extras by mood, drawn just outside the eye. Their timings are the fmod periods.
            const int pub = gExpr[shown].pub, outer = left ? x0 - 1 : x0 + b.w;
            if (pub == PET_EXPR_SAD) {  // a tear running down, 1.2 s of every 2.6 s, the eyes out of step
                const float ph = std::fmod(t + 1.3f * (float)e, 2.6f);
                if (ph < 1.2f) cv.pixPut(left ? x0 : x0 + b.w - 1, y0 + b.h + (int)(ph / 0.3f), PX_TEAR, left ? " ," : ", ");
            } else if ((pub == PET_EXPR_ANXIOUS || pub == PET_EXPR_SCARED) && !left) {  // a bead of sweat
                const float ph = std::fmod(t, 2.f);
                if (ph < 1.6f) cv.pixPut(outer, y0 + 1 + (int)(ph / 0.4f), PX_TEAR, "' ");
            } else if (pub == PET_EXPR_ANGRY && !left) {  // a cross little vein, throbbing (on 0.5 s of every 0.8 s)
                if (std::fmod(t, 0.8f) < 0.5f) cv.pixPut(outer, y0 - 1, PX_ANGER, left ? " #" : "# ");
            }
            if (asleep && !left) {  // sleep bubbles rising one after another, growing . o O
                for (int i = 0; i < 3; i++) {
                    const float ph = std::fmod(t * 0.55f + (float)i / 3.f, 1.f);
                    const int bx = x0 + b.w - 1 + (int)(ph * 3.f), by = y0 - 1 - (int)(ph * 6.f);
                    cv.pixPut(bx, by, PX_DIM, ph < 0.3f ? ". " : ph < 0.6f ? "o " : "O ");
                }
            }
        }
    }

    // The ASCII face's colours, one per PixInk. Most follow the look's eye and background colours;
    // tears, hearts, sparks and so on are fixed here.
    void pixPalette() {
        const float* p = P();
        const RGB bg = unpack(p[P_BG_COLOR]), white{0.96f, 0.98f, 1.f};
        RGB eyeCol = unpack(p[P_EYE_COLOR]);
        const float dim = 1.f - 0.25f * smooth01(12.f, 2.f, hasBattery() && !sn.plugged ? sn.battPct : 100.f);
        eyeCol = {eyeCol.r * dim, eyeCol.g * dim, eyeCol.b * dim};
        pixPal[PX_BG] = bg;
        pixPal[PX_EYE] = eyeCol;
        pixPal[PX_SHADE] = mixc(eyeCol, bg, 0.32f);
        pixPal[PX_PUPIL] = unpack(p[P_PUPIL_COLOR]);
        pixPal[PX_HI] = mixc(eyeCol, white, 0.85f);
        pixPal[PX_TEAR] = {0.45f, 0.75f, 1.f};
        pixPal[PX_HEART] = {1.f, 0.36f, 0.52f};
        pixPal[PX_SPARK] = {1.f, 0.93f, 0.62f};
        pixPal[PX_ANGER] = {1.f, 0.32f, 0.26f};
        pixPal[PX_DIM] = mixc(eyeCol, bg, 0.55f);
        pixPal[PX_WHITE] = white;
        pixPal[PX_LOW] = {1.f, 0.3f, 0.25f};
        pixPal[PX_BOLT] = {1.f, 0.86f, 0.25f};
        pixPal[PX_LIQTOP] = liquidColor();
        pixPal[PX_LIQ] = mixc(pixPal[PX_LIQTOP], bg, 0.5f);
        const float* gp = guest ? guest->P() : p;
        pixPal[PX_GEYE] = unpack(gp[P_EYE_COLOR]);
        pixPal[PX_GSHADE] = mixc(pixPal[PX_GEYE], bg, 0.32f);
        pixPal[PX_GPUPIL] = unpack(gp[P_PUPIL_COLOR]);
    }

    // The ASCII boot, by the boot's clock: a cursor blinks, grows into a little box that hops, trembles
    // as it charges (dots stepping in), squeezes to a point and splits into two little balls; then his
    // eyes are typed out like a terminal printing, a line at a time, and the pupils pop up. His first
    // moments after are the sequence's (blinks, a look about, a hop).
    bool pixBoot(float tiAll) {
        if (tiAll >= kBootF) return false;
        const float ti = tiAll < kBootPlan.intro ? tiAll - (kBootPlan.intro - kPixOrbIntro) : tiAll;  // (its own, shorter clock)
        const int c = kPixN / 2;
        auto block = [&](int w, int h, int x, int bottom, uint8_t ink) {
            for (int j = 0; j < h; j++)
                for (int i = 0; i < w; i++) pixPut(x - w / 2 + i, bottom - h + 1 + j, ink);
        };
        if (ti < kPixOrbIn0) return true;
        if (ti < 1.3f) {  // a cursor, blinking
            if (std::fmod(ti - kPixOrbIn0, 0.32f) < 0.18f) pixPut(c, c, PX_WHITE, "_ ");
            return true;
        }
        if (ti < kPixOrbHop0) {  // it grows (overshooting)
            const float u = (ti - 1.3f) / (kPixOrbHop0 - 1.3f);
            const int s = u < 0.3f ? 1 : u < 0.55f ? 3 : u < 0.75f ? 5 : 3;
            block(s, s, c, c + s / 2, PX_WHITE);
            return true;
        }
        if (ti < kPixOrbHop1 + 0.14f) {  // a hop: stretched going up and coming down, squashed landing
            const float u = clampf((ti - kPixOrbHop0) / (kPixOrbHop1 - kPixOrbHop0), 0.f, 1.f);
            const int up = (int)std::lround(3.f * std::sin(kPi * u));
            if (ti >= kPixOrbHop1) block(5, 2, c, c + 1, PX_WHITE);
            else if (up >= 2) block(3, 3, c, c + 1 - up, PX_WHITE);
            else block(3, 4, c, c + 1 - up, PX_WHITE);
            return true;
        }
        if (ti < kPixOrbSqueeze) {  // charging: it trembles, flashing, as motes step in from the edge
            const float u = (ti - kPixOrbCharge0) / (kPixOrbSqueeze - kPixOrbCharge0);
            const int jx = (pixTicks & 1) ? 1 : 0, jy = (pixTicks & 2) ? 1 : 0;
            block(3, 3, c + jx, c + 1 + jy, (pixTicks & 1) ? PX_WHITE : PX_EYE);
            const int d = 2 + (int)std::lround(8.f * (1.f - clampf(u, 0.f, 1.f)));
            for (int i = 0; i < 4; i++) {
                const int dx = i == 0 ? d : i == 1 ? -d : 0, dy = i == 2 ? d : i == 3 ? -d : 0;
                pixPut(c + dx, c + dy, PX_DIM, ". ");
            }
            return true;
        }
        if (tiAll < kBootPlan.intro) {  // squeezes to a point (anticipation)
            const int s = ti < kPixOrbSqueeze + 0.07f ? 3 : 1;
            block(s, s, c, c + s / 2, PX_WHITE);
            return true;
        }
        const float b = ti - kBootPlan.intro;
        if (b < 0.4f) {  // it splits: two little balls stepping apart, a pixel a tick, to where the eyes go
            const int d = std::min(5, (int)(b * kPixHz));
            pixPut(c - d, c, PX_WHITE, "()");
            pixPut(c + d, c, PX_WHITE, "()");
            return true;
        }
        pixBuild(b - 0.4f, kBootF - kBootPlan.intro - 0.4f);
        return true;
    }

    // The ASCII boot: his eyes get typed out line by line like a terminal. u is seconds in and `span`
    // is the whole build; this only sets pixType, and pixCharify does the actual typing. The last
    // 0.35 s is the pupils popping in (small, then big, then their normal size) with a boop.
    void pixBuild(float u, float span) {
        PixHow how;
        const float left = span - u;
        pixType = clampf(u / std::max(span - 0.35f, 0.1f), 0.f, 1.f);
        how.pupil = left > 0.3f ? -1 : left > 0.2f ? PUP_SMALL : left > 0.1f ? PUP_BIG : PUP_NORMAL;
        const int line = (int)(pixType * 14.f);
        if (line != pixRows && pixType < 1.f) buzz(0.18f, 0.012f);  // a soft haptic tick as each new line starts
        pixRows = line;
        if (how.pupil >= 0 && !pixPopped) {
            pixPopped = true;
            buzz(0.8f, 0.05f);
            sound(SND_BOOP, 0.f, 0.6f);
        }
        pixEyes(*this, false, how);
    }

    // A new look in the ASCII style, timed by the reveal sequence (b is seconds into it). After the
    // squash his eyes scramble into churning characters and colours, stay scrambled while the new
    // look settles in, then decode into the new eyes a character at a time. The pupils pop in last.
    // Returns false outside that window, and the normal face is drawn instead.
    bool pixRoll(float b) {
        const float F = rollSplitAt() + kSplitFormed;
        if (b >= F || b < 0.2f) return false;  // before 0.2 s the normal face does the squash
        pixScramble = b < 0.75f ? smooth01(0.2f, 0.75f, b) : b < 1.45f ? 1.f : 1.f - smooth01(1.45f, F - 0.3f, b);
        PixHow how;
        const float left = F - b;
        if (b > 1.45f) how.pupil = left > 0.3f ? -1 : left > 0.2f ? PUP_SMALL : left > 0.1f ? PUP_BIG : PUP_NORMAL;
        if (b > 1.45f && left > 0.3f && (pixTicks & 1)) buzz(0.15f, 0.01f);  // a haptic tick every other frame as it decodes
        if (how.pupil >= 0 && !pixPopped) {
            pixPopped = true;
            buzz(0.8f, 0.05f);
            sound(SND_BOOP, 0.f, 0.6f);
        }
        pixEyes(*this, false, how);
        return true;
    }

    // Pictures in place of the eyes: the clock or timer as big digits made of # (hours where the left
    // eye was, minutes on the right), or the mute/unmute speaker. clockMorph runs 0..1: the first half
    // folds the eyes away row by row from the top, the second half draws the picture in row by row.
    bool pixPicture() {
        if (clockMorph <= 0.f || picture == PEEK_NONE) return false;
        const float cm = clockMorph;
        if (cm < 0.5f) {
            PixHow how;
            how.fold = cm / 0.5f;
            pixEyes(*this, false, how);
            return true;
        }
        const int rows = std::min(5, 1 + (int)((cm - 0.5f) / 0.5f * 5.f)), top = kPixN / 2 - 2;
        if (picture >= PEEK_DICE) {  // the little tools, in cells
            const int c = kPixN / 2;
            const float tt = t - peekStart;
            if (picture == PEEK_DICE) {
                const bool done = tt >= 1.55f;
                const int face = done ? toolResult : 1 + ((int)(tt * 9.f) + toolSeed) % 6;
                static const signed char kPip[7][6][2] = {
                    {}, {{0, 0}}, {{-1, 1}, {1, -1}}, {{-1, 1}, {0, 0}, {1, -1}}, {{-1, 1}, {1, 1}, {-1, -1}, {1, -1}},
                    {{-1, 1}, {1, 1}, {0, 0}, {-1, -1}, {1, -1}}, {{-1, 1}, {1, 1}, {-1, 0}, {1, 0}, {-1, -1}, {1, -1}}};
                const int hop = done ? 0 : (int)std::lround(1.5f * std::fabs(std::sin(tt * 7.f)));
                for (int i = -4; i <= 4; i++) {
                    pixPut(c + i, c - 4 - hop, PX_EYE, "##");
                    pixPut(c + i, c + 4 - hop, PX_EYE, "##");
                    pixPut(c - 4, c + i - hop, PX_EYE, "##");
                    pixPut(c + 4, c + i - hop, PX_EYE, "##");
                }
                for (int i = 0; i < face; i++) pixPut(c + 2 * kPip[face][i][0], c - 2 * kPip[face][i][1] - hop, PX_EYE, "()");
            } else if (picture == PEEK_COIN) {
                const bool done = tt >= 1.85f;
                const bool heads = done ? toolResult == 0 : ((int)(tt * 6.f) & 1) == 0;
                const int w = done ? 4 : 1 + (int)std::lround(3.f * std::fabs(std::cos(tt * 9.f)));
                for (int y = -4; y <= 4; y++) {
                    const int half = (int)std::lround((float)w * std::sqrt(std::max(0.f, 1.f - (float)(y * y) / 16.f)));
                    pixPut(c - half, c + y, PX_EYE, "##");
                    pixPut(c + half, c + y, PX_EYE, "##");
                }
                if (w >= 3) {
                    if (heads) pixPut(c, c, PX_EYE, "@@"), pixPut(c - 2, c + 1, PX_EYE, "--"), pixPut(c + 2, c - 1, PX_EYE, "--");
                    else pixPut(c - 1, c, PX_EYE, "()"), pixPut(c + 1, c, PX_EYE, "()");
                }
            } else if (picture == PEEK_YES) {
                for (int i = 0; i < 3; i++) pixPut(c - 3 + i, c + i - 1, PX_EYE, "##");
                for (int i = 0; i < 6; i++) pixPut(c + i, c + 1 - i, PX_EYE, "##");
            } else {
                for (int i = -3; i <= 3; i++) pixPut(c + i, c + i, PX_ANGER, "##"), pixPut(c + i, c - i, PX_ANGER, "##");
            }
            return true;
        }
        if (picture == PEEK_MUTE || picture == PEEK_UNMUTE) {
            const PixBmp s = pixLoad(kPixSpeaker.rows, 8, false);
            for (int y = 0; y < std::min(s.h, rows + 1); y++)
                for (int x = 0; x < s.w; x++)
                    if (s.at(x, y)) pixPut(kPixN / 2 - 5 + x, top - 1 + y, PX_EYE);
            if (picture == PEEK_MUTE) {
                for (int i = 0; i < 5; i++)
                    pixPut(kPixN / 2 + 1 + i, top + i, PX_ANGER, i == 2 ? "><" : "\\\\"), pixPut(kPixN / 2 + 5 - i, top + i, PX_ANGER, i == 2 ? "><" : "//");
            } else {  // unmute: two sound waves, the second 0.2 s after the first
                const float since = t - pictureLandT;
                for (int w = 0; w < 2; w++) {
                    if (since < 0.15f + 0.2f * (float)w) continue;
                    const int x = kPixN / 2 + 1 + 2 * w, h = 1 + 2 * w;
                    for (int i = -h; i <= h; i++) pixPut(x + (std::abs(i) == h ? 0 : 1), kPixN / 2 + i, PX_EYE);
                }
            }
            return true;
        }
        const bool lead = digitsShown[0] < 0;  // no leading digit (9:41): shift the rest over to sit in the middle
        const int shift = lead ? -2 : 0;
        static const int slot[4] = {3, 7, 13, 17};
        for (int i = 0; i < 4; i++) {
            const int x0 = slot[i] + shift;
            // A digit that's changing rolls like an odometer: the old one slides out of its 5-row
            // window and the new one slides in, a whole row per tick.
            const bool rolling = rollK[i] < 1.f && rollFrom[i] >= 0;
            const int off = rolling ? (int)std::lround((1.f - rollK[i]) * 6.f) : 0;
            for (int pass = 0; pass < (rolling ? 2 : 1); pass++) {
                const int d = pass ? rollFrom[i] : digitsShown[i];
                if (d < 0) continue;
                const int dy = pass ? (off - 6) * (int)rollDir[i] : off * (int)rollDir[i];
                for (int y = 0; y < 5; y++) {
                    const int sy = y - dy;  // the digit's own row that shows in row y of its window
                    if (y >= rows || sy < 0 || sy > 4) continue;
                    for (int x = 0; x < 3; x++)
                        if (pixDigitOn(d, x, sy)) pixPut(x0 + x, top + y, PX_EYE, "##");
                }
            }
        }
        const bool colon = picture == PEEK_TIMER || std::fmod(nowUnix(), 1.0) < 0.5;
        if (colon && rows >= 4) pixPut(11 + shift, top + 1, PX_EYE, "##"), pixPut(11 + shift, top + 3, PX_EYE, "##");
        return true;
    }

    void pixLiquid() {  // the battery as liquid filling from the bottom: a wavy top row of ~, then :
        const float lvl = battFill;
        for (int x = 0; x < kPixN; x++) {
            const float w = 0.45f * std::sin(0.55f * (float)x + 2.2f * tw) + 0.3f * std::sin(1.1f * (float)x - 3.4f * tw);
            const int top = (int)std::lround((float)kPixN * (1.f - lvl) + w);
            for (int y = std::max(top, 0); y < kPixN; y++) pixPut(x, y, y == top ? PX_LIQTOP : PX_LIQ, y == top ? "~~" : "::");
        }
    }
    // The battery icon, its fill in eighths (in the low colour when it's running low), with a bolt
    // across it while it's charging.
    void pixBattery() {
        const int c = kPixN / 2;
        pixArt(kPixBattery, c, c);
        const int fill = (int)std::lround(clampf(battFill, 0.f, 1.f) * 8.f);
        for (int x = 0; x < fill; x++)
            for (int y = 0; y < 3; y++) pixPut(c - 5 + 1 + x, c - 1 + y, ui.low > 0.5f ? PX_LOW : PX_EYE, "##");
        if (sn.plugged) {  // a lightning bolt
            pixPut(c, c - 1, PX_BOLT, " /");
            pixPut(c, c, PX_BOLT, "/ ");
            pixPut(c - 1, c + 1, PX_BOLT, " /");
        }
    }

    // Everything floating round him, in characters: sparkles (a . then + as they fade, * at their
    // brightest), hearts <3, snow and music notes, lightning bolts, the dizzy stars, and fireworks
    // (only every sixth particle of a burst gets a cell).
    void pixSky() {
        for (const Sparkle& sp : sparkles) {
            const float age = (t - sp.born) / sp.life;
            if (age < 0.f || age >= 1.f) continue;
            const bool big = sp.size >= 0.07f && age >= 0.25f && age < 0.75f;
            const int x = pixCellOf(sp.p.x), y = pixCellOf(-sp.p.y);
            if (x < 0 || y < 0 || x >= kPixN || y >= kPixN || pix[y * kPixN + x] != PX_BG) continue;  // sparkles only show on bare background, never over his eyes
            pixPut(x, y, PX_SPARK, big ? "* " : age < 0.5f ? ". " : "+ ");
        }
        for (const Heart& h : hearts) {
            const float age = (float)(t - h.born), u = age / h.life;
            if (age < 0.f || u >= 1.f) continue;
            const float sw = std::sin(kTau * h.freq * age + h.ph);
            const float x = h.x0 + h.amp * sw, y = h.snow ? 1.15f - h.vy * age : -1.15f + h.vy * age;
            pixPut(pixCellOf(x), pixCellOf(-y), h.snow || h.note || h.bolt ? PX_WHITE : PX_HEART,
                   h.bolt ? "/ " : h.note ? "d " : h.snow ? "* " : "<3");
        }
        if (dizzy > 0.3f)  // stars going round his head
            for (int i = 0; i < 2; i++) {
                const float a = spinPh * 1.3f + kPi * (float)i;
                pixPut(kPixN / 2 + (int)std::lround(std::cos(a) * 5.f), 4 + (int)std::lround(std::sin(a) * 1.2f), PX_SPARK, "* ");
            }
        const int C = 2 * txtCw(), ox = (W - C * kPixN) / 2, oy = (H - C * kPixN) / 2;
        static const uint8_t fwInk[4] = {PX_HEART, PX_SPARK, PX_TEAR, PX_WHITE};
        for (int k = 0; k < ui.nFw; k++) {
            if (ui.fwA[k] < 0.25f) continue;
            for (int i = 0; i < ui.fwN[k]; i += 6)
                pixPut((int)(ui.fw[k][i].x - (float)ox) / C, (int)(ui.fw[k][i].y - (float)oy) / C,
                       ui.fwCol[k] < 0 ? (uint8_t)PX_SPARK : fwInk[ui.fwCol[k] % 4], ui.fwCol[k] < 0 ? ". " : "* ");
        }
    }

    // Rasterises the stroke font (kAsciiGlyphs) into an antialiased coverage mask per character at the
    // current cell size (cw x 2cw). Done once, and again only if the cell size changes.
    void buildGlyphs(int cw) {
        if (cw == glyphCw && !glyphMask.empty()) return;
        glyphCw = cw;
        glyphChh = 2 * cw;
        glyphMask.assign((size_t)kAsciiGlyphN * cw * glyphChh, 0);
        const float u = (float)cw / 10.f, r = 0.5f * kAsciiStroke * u;  // u: pixels per font unit (a glyph is 10 wide); r: half the stroke width
        for (int g = 0; g < kAsciiGlyphN; g++) {
            // Parse the glyph's path into line segments in pixels. Strokes are separated by ';' and are
            // either a list of x,y points or "a cx cy rx ry from to", an arc with its angles in degrees.
            std::vector<V2> seg;
            const char* q = kAsciiGlyphs[g].path;
            while (*q) {
                std::vector<V2> line;
                while (*q == ' ') q++;
                if (*q == 'a') {  // an arc, sampled every 15 degrees
                    char* e;
                    float v[6];
                    q++;
                    for (float& f : v) f = std::strtof(q, &e), q = e;
                    for (float d = v[4]; ; d += 15.f) {
                        const float a = std::min(d, v[5]) * kDeg;
                        line.push_back(V2{(v[0] + v[2] * std::cos(a)) * u, (v[1] + v[3] * std::sin(a)) * u});
                        if (d >= v[5]) break;
                    }
                } else {
                    while (*q && *q != ';') {
                        char* e;
                        const float x = std::strtof(q, &e);
                        if (e == q) break;
                        q = e + (*e == ',');
                        const float y = std::strtof(q, &e);
                        q = e;
                        line.push_back(V2{x * u, y * u});
                        while (*q == ' ') q++;
                    }
                }
                if (line.size() == 1) line.push_back(line[0]);
                for (size_t i = 1; i < line.size(); i++) seg.push_back(line[i - 1]), seg.push_back(line[i]);
                while (*q && *q != ';') q++;
                if (*q == ';') q++;
            }
            uint8_t* m = &glyphMask[(size_t)g * cw * glyphChh];
            for (int y = 0; y < glyphChh; y++)
                for (int x = 0; x < cw; x++) {
                    const V2 pt{(float)x + 0.5f, (float)y + 0.5f};
                    float d = 1e9f;
                    for (size_t i = 0; i < seg.size(); i += 2) {
                        const V2 a = seg[i], ab = seg[i + 1] - seg[i];
                        const float l2 = dot(ab, ab), k = l2 > 1e-6f ? clampf(dot(pt - a, ab) / l2, 0.f, 1.f) : 0.f;
                        d = std::min(d, len(pt - (a + ab * k)));
                    }
                    m[y * cw + x] = (uint8_t)(clampf(r - d + 0.5f, 0.f, 1.f) * 255.f + 0.5f);
                }
        }
    }

    // Turns the sprite pixels into characters, two per pixel. Each is picked by its ink and by which
    // of its neighbours belong to the same shape: edges get / \ | - _, an eye's inside gets = (- where
    // it's shaded), pupils get @ and the glint *. Cells that pixPut gave a character keep it.
    void pixCharify() {
        auto group = [](uint8_t k) {
            switch (k) {
                case PX_EYE: case PX_SHADE: case PX_PUPIL: case PX_HI: return 1;
                case PX_GEYE: case PX_GSHADE: case PX_GPUPIL: return 2;
                default: return 3 + (int)k;
            }
        };
        auto hash = [](int a, int b, int c) {
            uint32_t h = (uint32_t)a * 73856093u ^ (uint32_t)b * 19349663u ^ (uint32_t)c * 83492791u;
            h ^= h >> 13;
            h *= 0x5bd1e995u;
            return h ^ (h >> 15);
        };
        // The boot's typing: find the rows the eyes cover, then pixType says how many of them are typed
        // so far. Its fractional part is how far along the current row the cursor has got.
        int top = kTxtH, bot = -1;
        if (pixType >= 0.f)
            for (int r = 0; r < kTxtH; r++)
                for (int c = 0; c < kPixN; c++)
                    if (pix[r * kPixN + c] != PX_BG) top = std::min(top, r), bot = std::max(bot, r);
        const float lines = (float)(bot - top + 1) * std::min(pixType, 1.f);
        const int typeRow = top + (int)lines, typeCol = (int)((lines - std::floor(lines)) * (float)kTxtW);
        static const char spin[4] = {'|', '/', '-', '\\'};
        for (int r = 0; r < kTxtH; r++)
            for (int c = 0; c < kTxtW; c++) {
                const int i = r * kTxtW + c;
                const uint8_t ink = pix[r * kPixN + (c >> 1)];
                char ch = pixCh[i];
                uint8_t out = ink;
                if (ink != PX_BG && !ch) {
                    const int g = group(ink);
                    auto inside = [&](int cc, int rr) {
                        if (cc < 0 || rr < 0 || cc >= kTxtW || rr >= kTxtH) return false;
                        const uint8_t k = pix[rr * kPixN + (cc >> 1)];
                        return k != PX_BG && group(k) == g && !pixCh[rr * kTxtW + cc];
                    };
                    const bool up = !inside(c, r - 1), dn = !inside(c, r + 1), lf = !inside(c - 1, r), rt = !inside(c + 1, r);
                    if (ink == PX_PUPIL || ink == PX_GPUPIL) ch = dizzy > 0.4f ? spin[(pixTicks / 2) % 4] : '@';
                    else if (ink == PX_HI) ch = '*';
                    else if (!(up || dn || lf || rt)) {  // inside: the fill, flickering to + or - now and then
                        ch = ink == PX_SHADE || ink == PX_GSHADE ? '-' : (ink == PX_EYE || ink == PX_GEYE) ? '=' : '#';
                        if (ch == '=' && hash(r, c, pixTicks / 4) % 53u == 0u) ch = (hash(c, r, pixTicks) & 1u) ? '+' : '-';
                    } else if (up && dn) ch = '-';  // a line one cell thick
                    else if (lf && rt) ch = '|';
                    else if (up) ch = lf ? '/' : rt ? '\\' : '-';
                    else if (dn) ch = lf ? '\\' : rt ? '/' : '_';
                    else ch = '|';
                    if (g == 1 && pixScramble > 0.f && (float)(hash(r, c, pixTicks) % 1000u) < 1000.f * pixScramble) {
                        // the reveal's scramble: random characters in random colours
                        static const uint8_t mix[5] = {PX_EYE, PX_HEART, PX_SPARK, PX_TEAR, PX_WHITE};
                        const uint32_t h = hash(c, r, pixTicks * 7 + 3);
                        ch = kAsciiScramble[h % (sizeof(kAsciiScramble) - 1)];
                        out = mix[(h >> 8) % 5];
                    }
                }
                if (pixType >= 0.f && ink != PX_BG && r >= top && r <= bot) {  // the boot: blank past the cursor, white on the row being typed
                    if (r > typeRow || (r == typeRow && c > typeCol)) ch = ' ';
                    else if (r == typeRow && pixType < 1.f) out = PX_WHITE;
                }
                if (pixType >= 0.f && pixType < 1.f && r == typeRow && c == typeCol + 1) ch = '_', out = PX_WHITE;  // the cursor
                txtGlyph[i] = ink == PX_BG && ch != '_' ? 0 : (uint8_t)glyphOf(ch);
                txtInk[i] = txtGlyph[i] ? out : (uint8_t)PX_BG;
            }
    }

    // The ASCII face's frame. It only changes on a tick (kPixHz, 15 Hz), so most frames return
    // straight away. On a tick it draws the sprite pixels (the boot, a reveal, a clock picture, or the
    // battery liquid and then the eyes, with any visiting friend), the sky on top, turns the lot into
    // characters, and marks the cells that changed as dirty.
    void buildPixel(float dt) {
        if (!pixWas) {
            pixWas = true;
            fullDirty = true;
            pixTickT = 1.f;
        }
        pixTickT += dt;
        pixChanged = false;
        if (pixTickT < 1.f / kPixHz) return;  // nothing changes between ticks
        pixTickT = std::fmod(pixTickT, 1.f / kPixHz);
        pixTicks++;
        buildGlyphs(txtCw());
        pixPalette();
        std::memset(pix, PX_BG, sizeof(pix));
        std::memset(pixCh, 0, sizeof(pixCh));
        pixScramble = 0.f;
        pixType = -1.f;
        bool drawn = false;
        if (seq == kBoot && plan == &kBootPlan) drawn = pixBoot(bt());
        else if (seq == kReveal && plan == &kRollPlan) drawn = pixRoll(bt());
        if (!drawn) pixRows = -1, pixPopped = false;
        if (!drawn) drawn = pixPicture();
        if (!drawn && (battUi.y > 0.01f || battFill > 0.002f)) pixLiquid();  // first, so the eyes draw over it
        if (!drawn) {
            if (guest && guestBehind) guest->pixEyes(*this, true, PixHow{});
            pixEyes(*this, false, PixHow{});
            if (guest && !guestBehind) guest->pixEyes(*this, true, PixHow{});
        }
        pixSky();
        pixCharify();
        int c0 = kTxtW, r0 = kTxtH, c1 = -1, r1 = -1;
        for (int y = 0; y < kTxtH; y++)
            for (int x = 0; x < kTxtW; x++) {
                const int i = y * kTxtW + x;
                if (txtInk[i] != txtPrevInk[i] || txtGlyph[i] != txtPrevGlyph[i]) {
                    c0 = std::min(c0, x), c1 = std::max(c1, x);
                    r0 = std::min(r0, y), r1 = std::max(r1, y);
                }
            }
        std::memcpy(txtPrevInk, txtInk, sizeof(txtInk));
        std::memcpy(txtPrevGlyph, txtGlyph, sizeof(txtGlyph));
        if (c1 < 0) return;
        pixChanged = true;
        const int cw = txtCw(), chh = 2 * cw, ox = (W - cw * kTxtW) / 2, oy = (H - chh * kTxtH) / 2;
        dirty = unite(dirty, turnBox(Box{ox + c0 * cw, oy + r0 * chh, ox + (c1 + 1) * cw, oy + (r1 + 1) * chh}));
    }

    // Where a box in upright pixels lands on the screen when it's mounted turned (pet_set_screen_turn).
    Box turnBox(const Box& b) const {
        switch (turn) {
            case 90: return {W - b.y1, b.x0, W - b.y0, b.x1};
            case 180: return {W - b.x1, H - b.y1, W - b.x0, H - b.y0};
            case 270: return {b.y0, H - b.x1, b.y1, H - b.x0};
            default: return b;
        }
    }

    void renderPixel(void* dst, int stride, int rx, int ry, int rw, int rh, pet_format_t fmt) const {
        const int cw = txtCw(), chh = 2 * cw, ox = (W - cw * kTxtW) / 2, oy = (H - chh * kTxtH) / 2;
        int col8[PX_N][3];  // each ink's colour as 0..255 RGB
        for (int i = 0; i < PX_N; i++) {
            col8[i][0] = (int)(clampf(pixPal[i].r, 0.f, 1.f) * 255.f + 0.5f);
            col8[i][1] = (int)(clampf(pixPal[i].g, 0.f, 1.f) * 255.f + 0.5f);
            col8[i][2] = (int)(clampf(pixPal[i].b, 0.f, 1.f) * 255.f + 0.5f);
        }
        const bool haveGlyphs = glyphCw == cw && !glyphMask.empty();
        for (int y = 0; y < rh; y++) {
            uint8_t* out = (uint8_t*)dst + (size_t)y * stride;
            for (int x = 0; x < rw; x++) {
                int ux = rx + x, uy = ry + y;  // which upright pixel lands here, given the screen's turn
                if (turn == 90) ux = ry + y, uy = W - 1 - (rx + x);
                else if (turn == 180) ux = W - 1 - (rx + x), uy = H - 1 - (ry + y);
                else if (turn == 270) ux = H - 1 - (ry + y), uy = rx + x;
                const int gy = uy - oy, row = gy >= 0 ? gy / chh : -1, iy = gy - row * chh;
                const int gx = ux - ox, col = gx >= 0 ? gx / cw : -1;
                int m = 0, ink = PX_BG;
                if (haveGlyphs && row >= 0 && row < kTxtH && col >= 0 && col < kTxtW) {
                    const int i = row * kTxtW + col;
                    if (const int g = txtGlyph[i]) {
                        m = glyphMask[((size_t)(g - 1) * chh + iy) * cw + (gx - col * cw)];
                        ink = txtInk[i];
                    }
                }
                const int* b = col8[PX_BG];
                const int r = b[0] + (col8[ink][0] - b[0]) * m / 255, g = b[1] + (col8[ink][1] - b[1]) * m / 255,
                          bl = b[2] + (col8[ink][2] - b[2]) * m / 255;
                if (fmt == PET_FMT_RGBA8888) {
                    out[x * 4 + 0] = (uint8_t)r;
                    out[x * 4 + 1] = (uint8_t)g;
                    out[x * 4 + 2] = (uint8_t)bl;
                    out[x * 4 + 3] = 255;
                } else {
                    uint16_t v = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (bl >> 3));
                    if (fmt == PET_FMT_RGB565_SWAPPED) v = (uint16_t)((v >> 8) | (v << 8));
                    std::memcpy(out + x * 2, &v, 2);
                }
            }
        }
    }

    // Nothing in this band but the eyes, each its own, on the background (the battery, the fireworks, a
    // friend, the slime and the UI all elsewhere or off): it can go straight to RGB565 (Direct565)
    bool ringTouches(const Box& b) const {  // could the edge ring (swelling included) be in this box?
        const float hb = 0.5f * ui.ringW, r1 = ui.ringR + hb + 2.f;
        const float r0 = ui.ringR + hb - 2.f * hb * (1.f + 1.3f * ui.ringOpen + 3.f * ui.ringReach) - ui.ringReach * 2.4f * ui.ringW - 2.f;
        const float nx = clampf(ui.ringCx, (float)b.x0, (float)b.x1) - ui.ringCx, ny = clampf(ui.ringCy, (float)b.y0, (float)b.y1) - ui.ringCy;
        if (nx * nx + ny * ny > r1 * r1) return false;  // all of it outside the ring
        if (r0 <= 0.f) return true;
        const float fx = std::max(std::fabs((float)b.x0 - ui.ringCx), std::fabs((float)b.x1 - ui.ringCx));
        const float fy = std::max(std::fabs((float)b.y0 - ui.ringCy), std::fabs((float)b.y1 - ui.ringCy));
        return fx * fx + fy * fy >= r0 * r0;  // not all of it inside the hole
    }
    bool eyesOnly(int rx, int ry, int rw, int rh) const {
        const Box band{rx, ry, rx + rw, ry + rh};
        if (guest || (ui.liq && ui.liqW > 0) || (slime.on && slime.nx >= 2 && slime.ny >= 2)) return false;
        if (ui.nFw && !intersect(ui.skyBox, band).empty()) return false;
        if (ui.on && !intersect(ui.box, band).empty()) return false;
        if (ui.ring && ringTouches(band)) return false;  // (the edge ring is drawn with the UI, not here)
        const Box e0 = eye[0].on ? intersect(eye[0].box, band) : Box{};
        const Box e1 = eye[1].on ? intersect(eye[1].box, band) : Box{};
        return e0.empty() || e1.empty() || intersect(e0, e1).empty();  // (overlapping, the second blends over the first)
    }
    void renderDirect(pet_scratch& sc, uint16_t* dst, int stride, int rx, int ry, int rw, int rh, bool swap,
                      bool dither) const {
        uint32_t t0 = PROF_T();
        Direct565 d;
        d.dst = dst, d.stride = stride, d.rx = rx, d.ry = ry, d.swap = swap;
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++) d.dq[r][c] = ditherTerm(dither, c, r);
        storePx(d.bg, unpack(P()[P_BG_COLOR]));
        for (int y = 0; y < rh; y++) {  // the background: each row its four packed dither columns over and over
            uint16_t v[4];
            for (int c = 0; c < 4; c++) v[c] = pack565(d.bg[0], d.bg[1], d.bg[2], d.dq[(ry + y) & 3][(rx + c) & 3], swap);
            uint16_t* o = dst + (size_t)y * stride;
            int x = 0;
            if (((uintptr_t)o & 2) != 0 && rw > 0) o[0] = v[0], x = 1;  // (then two at a time, as words)
            uint32_t w[4];
            for (int k = 0; k < 4; k++) w[k] = (uint32_t)v[(x + 2 * k) & 3] | ((uint32_t)v[(x + 2 * k + 1) & 3] << 16);
            uint32_t* q = (uint32_t*)(void*)(o + x);
            for (; x + 4 <= rw; x += 4, q += 2) q[0] = w[0], q[1] = w[1];
            for (; x < rw; x++) o[x] = v[x & 3];
        }
        PROF(sc.prof[PR_BG], t0);
        for (int e = 0; e < 2; e++) compositeEye<true>(eye[e], nullptr, rx, ry, rw, rh, sc.arena, sc.prof, &d);
    }

    void render(pet_scratch& sc, void* dst, int stride, int rx, int ry, int rw, int rh, pet_format_t fmt,
                int dither) const {
        if (rw <= 0 || rh <= 0 || !dst) return;
        if (pixelStyle()) {
            renderPixel(dst, stride, rx, ry, rw, rh, fmt);
            return;
        }
        gooReady();
        if (fmt != PET_FMT_RGBA8888 && ((uintptr_t)dst & 1) == 0 && (stride & 1) == 0 && eyesOnly(rx, ry, rw, rh)) {
            renderDirect(sc, (uint16_t*)dst, stride / 2, rx, ry, rw, rh, fmt == PET_FMT_RGB565_SWAPPED, dither != 0);
            return;
        }
        std::vector<Px>& work = sc.work;
        if (work.size() < (size_t)rw * rh * 3) {  // grown to exactly this band's size rather than doubled, to keep RAM down
            std::vector<Px> grown((size_t)rw * rh * 3);
            work.swap(grown);
        }
        uint32_t t0 = PROF_T();
        const RGB bg = unpack(P()[P_BG_COLOR]);
        Px bgPx[3];
        storePx(bgPx, bg);
        fillPx(work.data(), rw * rh, bgPx);  // a plain fill of packed pixels, no float maths
        PROF(sc.prof[PR_BG], t0);
        t0 = PROF_T();
        compositeLiquid(work.data(), rx, ry, rw, rh);  // the battery liquid sits behind everything
        compositeSky(work.data(), rx, ry, rw, rh, sc.arena);
        if (guest && guestBehind)  // a visiting friend standing at the back goes behind our eyes
            for (int e = 0; e < 2; e++) guest->compositeEye(guest->eye[e], work.data(), rx, ry, rw, rh, sc.arena, sc.prof);
        PROF(sc.prof[PR_OTHER], t0);
        for (int e = 0; e < 2; e++) compositeEye(eye[e], work.data(), rx, ry, rw, rh, sc.arena, sc.prof);
        t0 = PROF_T();
        compositeGoo(work.data(), rx, ry, rw, rh);  // the slime from the classic boot animation
        PROF(sc.prof[PR_GOO], t0);
        t0 = PROF_T();
        if (guest && !guestBehind)
            for (int e = 0; e < 2; e++) guest->compositeEye(guest->eye[e], work.data(), rx, ry, rw, rh, sc.arena, sc.prof);
        compositeUi(work.data(), rx, ry, rw, rh, sc.arena);
        compositeRing(work.data(), rx, ry, rw, rh);
        PROF(sc.prof[PR_UI], t0);
        t0 = PROF_T();

        if (fmt == PET_FMT_RGBA8888) {
            for (int y = 0; y < rh; y++) {
                const Px* src = work.data() + (size_t)y * rw * 3;
                uint8_t* row = (uint8_t*)dst + (size_t)y * stride;
                for (int x = 0; x < rw; x++, src += 3) {
                    row[x * 4 + 0] = (uint8_t)(src[0] * kPxInv * 255.f + 0.5f);
                    row[x * 4 + 1] = (uint8_t)(src[1] * kPxInv * 255.f + 0.5f);
                    row[x * 4 + 2] = (uint8_t)(src[2] * kPxInv * 255.f + 0.5f);
                    row[x * 4 + 3] = 255;
                }
            }
        } else {
            // RGB565 in integer maths, because float conversions are slow on the microcontroller. With
            // the ordered dither d = (bayer + 0.5) / 16, each channel is floor(c / 65535 * levels + d),
            // computed as (c * levels * 32 + (2 * bayer + 1) * 65536) >> 21, treating / 65535 as
            // / 65536. With dithering off, d is a flat 0.5 and it simply rounds.
            const bool swap = fmt == PET_FMT_RGB565_SWAPPED;
            auto pack = [swap](uint32_t r, uint32_t g, uint32_t b, uint32_t dq) { return pack565(r, g, b, dq, swap); };
            for (int y = 0; y < rh; y++) {
                const Px* src = work.data() + (size_t)y * rw * 3;
                uint8_t* row = (uint8_t*)dst + (size_t)y * stride;
                uint32_t dq[4];
                uint16_t bgV[4];  // the background, packed once for each dither column (most pixels are it)
                for (int k = 0; k < 4; k++) {
                    dq[k] = ditherTerm(dither != 0, rx + k, ry + y);
                    bgV[k] = pack(bgPx[0], bgPx[1], bgPx[2], dq[k]);
                }
                // Most pixels come in runs of one flat colour (background, eye fill, battery liquid), so
                // each dither column caches the last colour it packed and skips the maths on a repeat.
                Px memo[4][3];
                uint16_t memoV[4];
                for (int k = 0; k < 4; k++) memo[k][0] = bgPx[0], memo[k][1] = bgPx[1], memo[k][2] = bgPx[2], memoV[k] = bgV[k];
                auto px565 = [&](int x, const Px* s) {
                    const int k = x & 3;
                    Px* m = memo[k];
                    if (s[0] == m[0] && s[1] == m[1] && s[2] == m[2]) return memoV[k];
                    m[0] = s[0], m[1] = s[1], m[2] = s[2];
                    return memoV[k] = pack(s[0], s[1], s[2], dq[k]);
                };
                if (((uintptr_t)row & 1) == 0) {  // the usual, an aligned row: write 16-bit words, not a memcpy per pixel
                    uint16_t* out = (uint16_t*)row;
                    for (int x = 0; x < rw; x++, src += 3) out[x] = px565(x, src);
                } else {
                    for (int x = 0; x < rw; x++, src += 3) {
                        const uint16_t v = px565(x, src);
                        std::memcpy(row + x * 2, &v, 2);
                    }
                }
            }
        }
        PROF(sc.prof[PR_CONVERT], t0);
    }

    // A glance toward where a sound came from (eyes first, the head following), held for `secs`, then
    // back. sn.dirX comes from pet_feed_sound_direction.
    void turnToSound(float secs) {
        glanceSteps = 0;
        glance = {sn.dirX * 0.8f, 0.03f};
        glanceUntil = t + secs;
    }

    // -------------------------------------------------------------- tossed

    // Being thrown or dropped, read from the IMU. A push over 1.2 g followed within 0.35 s by free
    // fall (under 0.3 g) is a throw; free fall with no push is a drop. Once it's been in the air for
    // 0.15 s it counts as a flight (onLaunch), and the catch (back over 0.75 g) ends it. onLand then
    // picks a hop, fun, a fright or dizziness from how long it flew and how far it spun.

    // The fake throw from pet_debug_toss, written into the motion readings as if the IMU had felt it:
    // the push (2 g), the free fall (spinning about z), the catch (a 60 ms spike), then still in the
    // hand. It lets tests and the host try throws without real hardware.
    void simMotion() {
        const float s = (float)(t - sn.simAt);
        if (s < 0.f || s > sn.simPush + sn.simFly + 0.45f) return;
        float dn[3] = {0.f, 0.f, 1.f};  // "down", as gravity pointed before the throw
        if (sn.gravInit) {
            const float l = std::sqrt(sn.grav[0] * sn.grav[0] + sn.grav[1] * sn.grav[1] + sn.grav[2] * sn.grav[2]);
            if (l > 0.3f)
                for (int i = 0; i < 3; i++) dn[i] = sn.grav[i] / l;
        }
        float g = 1.f, w = 0.f;
        if (s < sn.simPush) g = 2.f;                                   // thrown up
        else if (s < sn.simPush + sn.simFly) g = 0.02f, w = sn.simSpin;  // in the air
        else if (s < sn.simPush + sn.simFly + 0.06f) g = sn.simImpact;   // caught
        for (int i = 0; i < 3; i++) sn.acc[i] = dn[i] * g;
        sn.gyr[0] = sn.gyr[1] = 0.f;
        sn.gyr[2] = w;
        sn.motionAt = t;
    }

    void tossStep(float dt) {
        const float am = std::sqrt(sn.acc[0] * sn.acc[0] + sn.acc[1] * sn.acc[1] + sn.acc[2] * sn.acc[2]);
        if (am > 1.2f) {  // a push: if it's in the air a moment later, it was thrown
            if (t - sn.pushAt > 0.4f) sn.pushPeak = 0.f;
            sn.pushPeak = std::max(sn.pushPeak, am);
            sn.pushAt = t;
        }
        if (!sn.airborne) {
            // Falling reads as near 0 g. It has to last 60 ms, and not while it's being shaken: shaking
            // it up and down dips low for an instant on every stroke, and that's a shake, not a flight.
            sn.ffT = am < 0.3f && sn.shakeT < 0.05f ? sn.ffT + dt : 0.f;
            if (sn.ffT >= 0.06f) {  // possibly airborne; it only counts as a flight once it's lasted (below)
                sn.airborne = true;
                sn.flown = false;
                sn.flyStart = t - sn.ffT;
                sn.flySpin = 0.f;
                sn.flyToss = t - sn.pushAt < 0.35f && sn.pushPeak > 1.2f;  // a push just before: thrown, not dropped
                sn.flyScared = false;
                sn.landT = 0.f;
            }
        } else {
            const float w = std::sqrt(sn.gyr[0] * sn.gyr[0] + sn.gyr[1] * sn.gyr[1] + sn.gyr[2] * sn.gyr[2]);
            sn.flySpin += w * dt;
            sn.landT = am > 0.75f ? sn.landT + dt : 0.f;
            const float up = (float)(t - sn.flyStart);
            if (!sn.flown && up >= 0.15f && sn.landT <= 0.f) {  // 0.15 s up: a real toss (about 3 cm or more), not a jolt
                sn.flown = true;
                sn.bumpAt = -1.0;  // the knock just felt was the throw: don't startle at it
                onLaunch();
            }
            if (sn.flown && !sn.flyScared && up > (sn.flyToss ? 0.5f : 0.3f)) {  // a long time in the air (thrown high, dropped far): scared mid-air
                sn.flyScared = true;
                temp = -1;
                setTemp(PET_EXPR_SCARED, 3.f);
                shiverUntil = t + 3.f;
                shiverAmt = 0.8f;
            }
            if (sn.landT >= 0.03f || up > 3.f) {  // caught or landed (or 3 s passed); not a flight yet: nothing happens
                sn.airborne = false;
                sn.flightT = up - sn.landT;
                sn.landing = sn.flown;
                sn.impact = am;
                sn.impactUntil = t + 0.12f;
            }
        }
        if (sn.landing) {
            sn.impact = std::max(sn.impact, am);
            if (t >= sn.impactUntil) {
                sn.landing = false;
                sn.landAt = t;
                onLand();
            }
        }
    }

    void onLaunch() {
        wake("being thrown");
        seen();
        if (asleep) wakeStartled();  // a startled wake: no slow stretch in mid-air
        if (seq && !revealing()) endSeq();
        temp = -1;
        setTemp(sn.flyToss ? XP_WHEE : XP_STARTLE, 3.f);  // whee if thrown, eek if dropped
        bounce.v += 0.8f;  // stretched as it leaves the hand
        buzz(0.35f, 0.03f);
    }

    void onLand() {
        const float T = sn.flightT, turns = sn.flySpin / 360.f, hit = sn.impact;
        temp = -1;
        bounce.v -= clampf(0.6f + 0.45f * hit, 0.8f, 2.6f);  // squashed by the catch, more for a harder one
        buzz(clampf(0.45f + 0.12f * hit, 0.f, 1.f), 0.04f);
        if (T < 0.15f) return;  // under 0.15 s: just a hop, and the squash is enough
        // Too high (about 35 cm up for a throw, 30 cm down for a drop) or thrown too hard. The catch's
        // force isn't used: a gentle catch can read 3-4 g, the sensor tops out at 4 g, and one reading
        // a frame can miss the peak. Raise 0.52 / 0.25 to let him enjoy higher throws.
        const bool high = T > (sn.flyToss ? 0.52f : 0.25f) || (sn.flyToss && sn.pushPeak > 3.2f);
        seqSide = rng.f01() < 0.5f ? -1.f : 1.f;
        if (turns >= 1.2f) {  // more than 1.2 turns in the air: dizzy
            mem.shakes++;
            if (high) hurt(0.5f, 0.008f, 0.004f);
            setTemp(PET_EXPR_DIZZY, 1.8f + 0.5f * std::min(turns, 4.f));
            if (high) annoyAfter = tempUntil;  // ...and then it's mad at you
            else happyAfter = tempUntil;       // ...but that was fun
        } else if (high) {  // too high, or a hard landing: scared
            mem.scares++;
            lastScareT = t;
            hurt(0.45f, 0.006f, 0.006f);
            nudge(-0.15f, 0.2f, 0.2f);
            playSequence(kTossScared, SEQ_N(kTossScared));
            seqMirrors = true;
        } else if (sn.flyToss) {  // a gentle toss and catch is fun; three in a row (12 s apart at most) sparkle
            sn.funTosses = t - sn.lastFunToss < 12.f ? sn.funTosses + 1 : 1;
            sn.lastFunToss = t;
            bond(TR_PLAY, 0.012f);
            bond(TR_TRUST, 0.003f);
            nudge(0.15f, 0.12f, 0.1f);
            playSequence(kTossFun, SEQ_N(kTossFun));
            seqMirrors = true;
            if (sn.funTosses >= 3) sparkleBurst(0.55f, 0.9f, 6 + std::min(sn.funTosses, 6), 0.08f);
        } else {  // dropped a little way into a hand: a fright, then fine
            setTemp(XP_STARTLE, 1.2f);
            blinkAt = tempUntil;
        }
    }

    // -------------------------------------------------------------- senses

    // Each frame senseStep turns the raw readings the host feeds in (touch, IMU, sound level and
    // direction, battery, temperature) into gestures and events. Touch comes first, then motion
    // (throws, shakes, knocks, tilt, being carried, face down), then sound (bangs, flinches, a noisy
    // room; music goes to the beat tracker), then battery and temperature. The thresholds below are
    // in seconds, g and dB; the overall sensitivities are params (P_SENSE_*).
    void senseStep(float dt) {
        const float* p = P();

        // touch gestures (the finger always has its attention while it's down):
        // tap = poke, double tap = giggle, rub = petting, hold still = the battery (liquid),
        // swipe = flick / off to sleep / perk up, two circles = dizzy
        if (dialOn && !booting()) {  // the dial's up: the finger winds it
            dialTouch();
        } else if (alarmMenu && !booting()) {  // the alarms list: the finger works it
            menuTouch();
        } else if (sn.down && booting()) {
            // let it finish being born
        } else if (sn.down) {
            if (!sn.wasDown) {
                sn.downT = t;
                sn.second = t - sn.lastTapT < 0.4f && len(sn.pos - sn.lastTapPos) < 0.3f;
                sn.talk = false;
                sn.start = sn.last = sn.pos;
                sn.stroke = sn.path = sn.turn = 0.f;
                sn.dirInit = sn.held = sn.spent = false;
                touchPets = 0;
                seen();
                const bool sleepy = asleep;
                wake("a touch");
                if (ringing) {  // a touch silences the alarm (and that's all the touch does)
                    stopRing();
                    sn.spent = true;
                } else if (!sleepy && (!seq || bit >= 0) && rng.f01() < std::max(grudgeW > 0.35f ? 0.85f : 0.f,  // (a little story gives way)
                                                                    0.85f * smooth01(0.42f, 0.22f, trust()))) {
                    // Wary (holding a grudge, or low trust): he narrows his eyes and looks away for a
                    // moment before he lets you. The odds climb to 85% as trust falls from 0.42 to 0.22.
                    setTemp(PET_EXPR_SUSPICIOUS, 0.9f);
                    glanceSteps = 0;
                    glance = {sn.pos.x > 0.f ? -0.6f : 0.6f, -0.1f};
                    glanceUntil = t + 0.55f;
                } else if (!sleepy) {  // contact: an instant "oh!" with wide eyes, and a squish on the side you touched
                    bounce.v -= 0.3f;
                    jel[sn.pos.x > 0.f ? 1 : 0].v -= 0.35f;
                    if (!seq && temp < 0) setTemp(XP_NOTICE, 0.35f);
                }
            }
            const V2 d = sn.pos - sn.last;
            const float moved = len(d);
            if (dt > 0.f) sn.vel = sn.vel + (d * (1.f / dt) - sn.vel) * (1.f - std::exp(-dt / 0.08f));
            sn.stroke += moved;
            sn.path += moved;
            if (moved > 0.004f) {
                activity();
                seen();
            }
            if (moved > 0.01f) {  // total turning of the path: circles add up, back-and-forth rubbing cancels out
                const V2 dir = d * (1.f / moved);
                if (sn.dirInit) {
                    const float dth = std::atan2(sn.lastDir.x * dir.y - sn.lastDir.y * dir.x, dot(sn.lastDir, dir));
                    if (std::fabs(dth) < 1.2f) sn.turn += dth;
                }
                sn.lastDir = dir;
                sn.dirInit = true;
            }
            sn.last = sn.pos;
            if (std::fabs(sn.turn) > 2.f * kTau && sn.path > 1.5f && !sn.spent) {  // two full loops: round and round makes him dizzy
                sn.turn = sn.stroke = 0.f;
                setTemp(PET_EXPR_DIZZY, 2.4f);
                nudge(0.f, 0.1f, 0.f);
            }
            // Double tap and hold: he listens while the finger stays down. The speech side is the
            // host's: it watches pet_state_t.listen_held and hands the words to pet_heard.
            if (sn.second && !sn.talk && !sn.spent && t - sn.downT > 0.3f && sn.path < 0.12f) {
                sn.talk = sn.spent = true;
                sn.lastTapT = -10.f;
                listen(true);
            }
            if (!sn.held && !sn.spent && t - sn.downT > 0.7f && sn.path < 0.12f) sn.held = true;  // 0.7 s without moving: a thumb resting on it
            if (sn.held) showBattery(1.2f);
            // How much stroking counts as a pet: less if he trusts you or it's his favourite spot, more
            // while he's sulking. Lower the 1.1 to make him easier to please.
            const float purrAfter = 1.1f * lerpf(1.45f, 0.7f, trust()) * (spotAt(sn.pos) == favouriteSpot() ? 0.75f : 1.f) *
                                    (1.f + 0.5f * grudgeW);
            if (sn.stroke > purrAfter && t - sn.lastStroke > 1.2f && std::fabs(sn.turn) < kPi && !sn.spent) {
                event(PET_EVENT_PET, 1.f);
                sn.lastStroke = t;
                sn.stroke = 0.f;
            }
        } else if (sn.wasDown && !booting()) {
            sn.vel = {0.f, 0.f};
            if (sn.talk) {  // finger lifted: that's all he's going to hear
                sn.talk = false;
                listen(false);
            }
            const float dur = t - sn.downT;
            const V2 disp = sn.last - sn.start;
            const float dl = len(disp);
            if (sn.held || sn.spent) {
                // nothing more: the battery lingers a moment after the thumb lifts, or the touch already
                // stopped the alarm
            } else if (dur < 0.35f && dl < 0.13f) {
                if (t - sn.lastTapT < 0.4f && len(sn.start - sn.lastTapPos) < 0.3f) {
                    pokeAt = sn.start;
                    event(PET_EVENT_GIGGLE, 1.f);
                    sn.lastTapT = -10.f;
                } else {
                    pokeAt = sn.start;
                    event(PET_EVENT_POKE, 0.6f);
                    sn.lastTapT = t;
                    sn.lastTapPos = sn.start;
                }
            } else if (dur < 0.5f && dl > 0.5f && sn.path < 1.4f * dl) {  // a swipe: under 0.5 s, long, and fairly straight
                if (std::fabs(disp.x) >= std::fabs(disp.y)) {
                    pokeAt = {disp.x > 0.f ? 0.6f : -0.6f, 0.f};
                    event(PET_EVENT_FLICK, 1.f);
                } else if (disp.y < 0.f) {
                    if (!asleep) fallAsleep();  // swiped down, like pulling the blinds: bedtime
                } else if (!asleep && seq == nullptr) {  // swipe up: perk up
                    bond(TR_PLAY, 0.003f);
                    setTemp(XP_POP, 0.9f);
                    bounce.v -= 1.f;
                    nudge(0.05f, 0.25f, 0.1f);
                }
            }
        }
        sn.wasDown = sn.down;

        // Motion. Gravity is a slow average of the acceleration, and whatever isn't gravity is
        // shaking, knocks or being carried about.
        sn.tiltOn = false;
        simMotion();
        if (t - sn.motionAt >= 0.5f) {  // no readings for 0.5 s (no IMU, or it stopped): no levelling, no tilt
            sn.levelRoll = 0.f;
            sn.tilt = {};
        }
        if (t - sn.motionAt < 0.5f) {
            if (!sn.gravInit) {
                for (int i = 0; i < 3; i++) sn.grav[i] = sn.acc[i];
                sn.gravInit = true;
            }
            tossStep(dt);
            // In the air and just after the catch the readings say nothing useful about "down": hold the
            // last gravity, and don't count any of it as shaking.
            const bool flying = (sn.airborne && sn.flown) || sn.landing || t - sn.landAt < 0.4f;
            const float kg = flying || sn.airborne ? 0.f : 1.f - std::exp(-dt / 0.25f);
            float d2 = 0.f, w2 = 0.f;
            for (int i = 0; i < 3; i++) {
                sn.grav[i] += (sn.acc[i] - sn.grav[i]) * kg;
                const float d = sn.acc[i] - sn.grav[i];
                d2 += d * d;
                w2 += sn.gyr[i] * sn.gyr[i];
            }
            sn.dyn = flying ? 0.f : std::sqrt(d2);
            const float spin = flying ? 0.f : std::sqrt(w2) / 400.f;  // 400 deg/s of twisting counts like 1 g of shaking
            sn.energy += (sn.dyn + spin - sn.energy) * (1.f - std::exp(-dt / 0.3f));
            const float sens = p[P_SENSE_SHAKE], e = sn.energy * sens, bump = sn.dyn * sens;
            sn.shakeT = e > 0.6f && !flying ? sn.shakeT + dt : 0.f;
            if (sn.shakeT > 0.4f && t - sn.lastShake > 2.5f) {  // kept up for 0.4 s: a shake (dizzy if it's hard)
                event(PET_EVENT_SHAKE, clampf(e - 0.4f, 0.5f, 1.f));
                sn.lastShake = t;
                sn.bumpAt = -1.0;
                slideBackNow();  // (a flick that turned into a shake)
            } else if (bump > 0.8f && e < 0.6f && t - sn.lastBump > 0.12f && t - sn.lastBump < 0.7f && t - sn.lastKnock2 > 1.5f &&
                       t - sn.lastShake > 1.f && !flying && !sn.airborne) {
                // knock knock: a second knock right after the first. Who's there? He perks up and looks the way it
                // came from (a knock on his right side shoves him left), and it wakes him
                sn.lastKnock2 = t;
                sn.lastBump = t;
                sn.bumpAt = -1.0;
                const float side = sn.acc[0] - sn.grav[0] > 0.f ? -1.f : 1.f;
                if (asleep) event(PET_EVENT_WAKE, 1.f);
                if (!asleep && peek == PEEK_NONE && !listening && !ringing) {
                    glanceSteps = 1;
                    glance = {0.75f * side, 0.08f};
                    glanceUntil = t + 1.1f;
                    setTemp(PET_EXPR_CURIOUS, 1.8f);
                    bounce.v += 0.5f;
                    tipCurious += 0.3f;
                }
                buzz(0.25f, 0.02f, 0.05f);
            } else if (bump > 0.8f && e < 0.45f && t - sn.lastBump > 1.f && t - sn.lastShake > 1.f && sn.bumpAt < 0.0) {
                sn.bumpAt = t;  // a single knock: he startles in a moment, unless it turns out to be a throw
                sn.lastBump = t;
            }
            // Flicked: a sharp shove across the screen, and he slides off that way and comes back in from the
            // other side. Only the part of the shove that's level counts: along "down" it's a knock on the desk,
            // or being lifted.
            {
                float d[3], gl2 = 0.f, dg = 0.f;
                for (int i = 0; i < 3; i++) {
                    d[i] = sn.acc[i] - sn.grav[i];
                    gl2 += sn.grav[i] * sn.grav[i];
                    dg += d[i] * sn.grav[i];
                }
                if (gl2 > 0.25f)
                    for (int i = 0; i < 3; i++) d[i] -= sn.grav[i] * (dg / gl2);
                V2 fl{d[0], d[1]};
                float fm = len(fl) * sens;
                // or tipped with a flick of the wrist: how fast "downhill" swings across the screen (the gyro: the
                // way down turns by -w x g, so downhill by w x g), and he slides off the side going down
                if (fm <= 1.5f && gl2 > 0.25f) {
                    constexpr float kR = kPi / 180.f;
                    const float wx = sn.gyr[0] * kR, wy = sn.gyr[1] * kR, wz = sn.gyr[2] * kR, il = 1.f / std::sqrt(gl2);
                    const float gx = sn.grav[0] * il, gy = sn.grav[1] * il, gz = sn.grav[2] * il;
                    const V2 tip{wy * gz - wz * gy, wz * gx - wx * gz};  // (rad / s)
                    if (len(tip) * sens > 4.5f) fl = tip, fm = 2.f;
                }
                if (fm > 1.5f && !flying && !sn.airborne && sn.shakeT < 0.15f && t - sn.lastFlick > 1.2f &&
                    t - sn.lastShake > 1.5f && !asleep && peek == PEEK_NONE && !dialOn && !ringing && !listening &&
                    !sliding() && !booting()) {
                    startSlide(fl * (1.f / len(fl)));
                    sn.lastFlick = t;
                    sn.bumpAt = -1.0;  // (not a knock: no fright)
                    buzz(0.4f, 0.025f);           // the shove
                    buzz(0.15f, 0.05f, 0.25f);    // the whoosh off the edge
                }
            }
            // The knock waits 0.15 s, or up to 0.4 s if it's starting to fall: then it was the push of a
            // throw, and tossStep clears it.
            if (sn.bumpAt >= 0.0 && t - sn.bumpAt > 0.15f && (sn.ffT <= 0.f || t - sn.bumpAt > 0.4f)) {
                if (!flying && !sn.airborne && t - sn.lastShake > 1.f) event(PET_EVENT_SHAKE, 0.3f);
                sn.bumpAt = -1.0;
            }
            // picked up after lying still for 8 s or more: he wakes up, or lights up if he's awake
            if (sn.energy < 0.02f) {
                sn.stillT += dt;
            } else if (sn.energy > 0.08f && sn.stillT > 8.f) {
                sn.stillT = 0.f;
                const bool notice = !asleep && autoMode && seq == nullptr && temp < 0 && mood == PET_EXPR_NEUTRAL;
                const float away = seen();
                wake("being picked up (moved after lying still)");
                if (notice && away < 180.f) {  // oh, hello! a pop, then glad to see you (over 3 min away, the greeting does it)
                    nudge(0.08f, 0.1f, 0.3f);
                    setTemp(XP_NOTICE, 0.45f);
                    bounce.v += 0.8f;
                    jolt(0.f, 0.f, 1.2f, 0.f);
                    happyAfter = t + 0.45f;
                }
            } else if (sn.energy > 0.05f) {
                sn.stillT = 0.f;
            }
            // Carried about (in a pocket, swung on a keyring, walked around): after 1.5 s he looks about
            // every 2-4 s, curious. Set down after more than 3 s of it, he has a look round to see where
            // he's got to.
            if (sn.energy > 0.05f && !flying) carryT += dt;
            const bool free = !asleep && autoMode && seq == nullptr && temp < 0 && !sn.down && peek == PEEK_NONE && !dancing;
            if (carryT > 1.5f && sn.energy > 0.05f && t >= nextCarryLook && free) {
                nextCarryLook = t + rng.range(2.f, 4.f);
                glanceSteps = 0;
                glance = {(rng.f01() < 0.5f ? -1.f : 1.f) * rng.range(0.55f, 0.8f), rng.range(-0.2f, 0.25f)};
                glanceUntil = t + rng.range(0.6f, 1.f);
                if (rng.f01() < 0.35f) jel[rng.f01() < 0.5f ? 0 : 1].v += 0.4f;
            }
            if (sn.stillT > 0.7f) {
                if (carryT > 3.f && free) {  // where am I?
                    glanceSteps = 2;
                    glance = {rng.f01() < 0.5f ? -0.7f : 0.7f, 0.f};
                    glanceUntil = t + 0.5f;
                    setTemp(PET_EXPR_CURIOUS, 1.4f);
                    tipCurious += 0.4f;
                }
                carryT = 0.f;
            }
            // Rocked: gently swung side to side, steadily (each swing a quarter to a bit over a second). His eyes
            // grow heavier with each swing and he dozes off; stopped before that, he's just content.
            {
                const float kq = 1.f - std::exp(-dt / 0.08f), kb = 1.f - std::exp(-dt / 3.f), ka = 1.f - std::exp(-dt / 2.f);
                for (int i = 0; i < 3; i++) sn.rg[i] += (sn.acc[i] - sn.rg[i]) * kq;
                float dv[2];
                for (int i = 0; i < 2; i++) {
                    sn.rockBase[i] += (sn.rg[i] - sn.rockBase[i]) * kb;
                    dv[i] = sn.rg[i] - sn.rockBase[i];
                    sn.rockAmp[i] += (std::fabs(dv[i]) - sn.rockAmp[i]) * ka;
                }
                const float c = sn.rockAmp[0] >= sn.rockAmp[1] ? dv[0] : dv[1];
                const int side = c > 0.06f ? 1 : c < -0.06f ? -1 : 0;
                const bool gentle = sn.energy < 0.5f && !flying && !sn.airborne;
                if (side != 0 && side != sn.rockSide) {
                    const float half = (float)(t - sn.rockLastX);
                    sn.rockN = (sn.rockSide != 0 && half > 0.25f && half < 1.3f && gentle) ? sn.rockN + 1 : 0;
                    sn.rockSide = side;
                    sn.rockLastX = t;
                }
                const bool rocking = sn.rockN >= 4 && t - sn.rockLastX < 1.5f && gentle;
                if (!rocking && t - sn.rockLastX > 1.5f) {
                    if (sn.rockDrowsy && !asleep) {
                        setTemp(XP_CONTENT, 2.5f);
                        tipPet += 0.2f;
                    }
                    sn.rockDrowsy = false;
                    sn.rockN = 0;
                }
                if (rocking && !asleep && peek == PEEK_NONE && !listening && !ringing && !dancing) {
                    sn.rockDrowsy = true;
                    setTemp(sn.rockN >= 9 ? (int)XP_DROWSY : (int)PET_EXPR_SLEEPY, 1.2f);
                    if (sn.rockN >= 14) {  // off he goes
                        sleepNow();
                        sn.rockDrowsy = false;
                    }
                }
            }
            // Cradled: held on his back in your hand (facing up, and the little shake of a hand: not lying still
            // on the desk). He goes soft and content, now and then.
            {
                const float w = std::sqrt(sn.gyr[0] * sn.gyr[0] + sn.gyr[1] * sn.gyr[1] + sn.gyr[2] * sn.gyr[2]);
                sn.gyroM += (w - sn.gyroM) * (1.f - std::exp(-dt / 0.5f));
                const bool held = sn.rg[2] > 0.75f && sn.gyroM > 0.8f && sn.gyroM < 25.f && sn.energy < 0.3f && !flying;
                sn.cradleT = held ? sn.cradleT + dt : 0.f;
                if (sn.cradleT > 2.5f && t - sn.lastCradle > 9.f && !asleep && peek == PEEK_NONE && !listening && !ringing &&
                    !dancing && temp < 0 && sn.rockN < 4) {
                    sn.lastCradle = t;
                    setTemp(XP_BLISS, 2.8f);
                    tipPet += 0.15f;
                }
            }
            sn.faceDownT = sn.grav[2] < -0.8f && !flying ? sn.faceDownT + dt : 0.f;  // face down for 2 s: sleep; face up again: wake
            // ringing, turned face down: hush (an alarm snoozes; a timer or reminder stops)
            if (ringing && sn.faceDownT > 0.4f && !sn.flipSilenced) {
                sn.flipSilenced = true;
                if (ringKind == RING_ALARM) snooze();
                else stopRing();
                buzz(0.5f, 0.03f);
            }
            if (sn.faceDownT <= 0.f) sn.flipSilenced = false;
            if (sn.faceDownT > 2.f && !sn.faceDownSleep) {
                sleepNow();
                sn.faceDownSleep = true;
            } else if (sn.faceDownSleep && sn.grav[2] > -0.5f) {
                event(PET_EVENT_WAKE, 1.f);
                sn.faceDownSleep = false;
            }
            sn.upsideT = sn.grav[1] < -0.75f ? sn.upsideT + dt : 0.f;  // upside down for 0.8 s: sulks
            if (sn.upsideT > 0.8f && t - sn.lastSulk > 4.f) {
                bond(TR_TRUST, -0.002f);
                setTemp(PET_EXPR_SAD, 2.5f);
                sn.lastSulk = t;
            }
            // googly pupils: swing toward a new "downhill" and lag behind sudden moves, then settle
            const float ks = 1.f - std::exp(-dt / 1.2f);
            for (int i = 0; i < 3; i++) sn.gravSlow[i] += (sn.grav[i] - sn.gravSlow[i]) * ks;
            const float gk = p[P_SENSE_GOOGLY];
            sn.googly = clampDisk(V2{-(sn.grav[0] - sn.gravSlow[0]) * 1.6f - (sn.acc[0] - sn.grav[0]) * 0.35f,
                                     -(sn.grav[1] - sn.gravSlow[1]) * 1.6f - (sn.acc[1] - sn.grav[1]) * 0.35f} * gk,
                                  0.6f);
            // Leans aren't counter-rolled flat in 2D any more: every tip and lean goes through the 3D
            // head turn below. The only 2D roll left is sloshRoll, where a quick twist leaves the eyes behind.
            sn.levelRoll = 0.f;
            // Tipped: the head turns in 3D to keep facing the same way in the room, like a gimbal, then
            // gets used to the new angle over a few seconds (tiltBase follows with a 2.5 s lag). Whatever
            // way he's held (upright, flat, or halfway like a phone) is normal to him; only a change
            // counts. It's measured in the face's own frame, so a spin that's already been counter-rolled
            // isn't read as a tip.
            {
                const float a = -sn.levelRoll * kDeg, ca = std::cos(a), sa = std::sin(a);
                const V2 g{sn.grav[0] * ca - sn.grav[1] * sa, sn.grav[0] * sa + sn.grav[1] * ca};
                if (!sn.tiltBaseInit) sn.tiltBase = g, sn.tiltBaseInit = true;
                sn.tiltBase = sn.tiltBase + (g - sn.tiltBase) * (1.f - std::exp(-dt / 7.f));
                const V2 d = g - sn.tiltBase;  // (toward the room's "up", as the screen sees it)
                sn.tilt = clampDisk(d * -3.2f, 1.f) * p[P_SENSE_TILT];  // (minus: downhill)
                sn.tiltOn = len(d) > 0.06f && p[P_SENSE_TILT] > 0.f;
                if (sn.tiltOn && len(sn.tilt - sn.lastTilt) > 0.08f) {
                    sn.lastTilt = sn.tilt;
                    wake("being tilted");
                }
            }
        }

        // The jelly jiggle: the eyes' slosh springs are driven by whatever acceleration isn't gravity,
        // plus any carry motion the host reports (pet_feed_carried). P_SENSE_JIGGLE scales it all.
        {
            V2 a;
            float az = 0.f, wz = 0.f;
            if (t - sn.motionAt < 0.5f && sn.gravInit) {
                a = {sn.acc[0] - sn.grav[0], sn.acc[1] - sn.grav[1]};
                az = sn.acc[2] - sn.grav[2];
                wz = sn.gyr[2];
            }
            if (t - sn.carryAt < 0.2f) a = a + sn.carry;
            const float k = p[P_SENSE_JIGGLE];
            sloshDrive = clampDisk(a * (-0.12f * k), 0.32f);  // eyes lag the way it's pushed
            if (floatK > 0.01f)  // weightless: the eyes float up a little in their jelly, bobbing
                sloshDrive = sloshDrive * (1.f - floatK) + V2{0.02f * std::sin(tw * 9.f), 0.06f + 0.02f * std::sin(tw * 7.f)} * floatK;
            if (sn.down && purrK > 0.05f)  // stroked: the eyes are dragged along with the finger a little, like skin
                sloshDrive = sloshDrive + clampDisk(sn.vel * (0.035f * purrK), 0.07f);
            sloshZDrive = clampf(-0.07f * k * az, -0.12f, 0.12f);
            sloshRollDrive = clampf(-0.035f * k * wz, -16.f, 16.f);  // degrees: a twist leaves them behind
        }

        // Sound. Everything is relative to the room's learned background level, so different
        // microphones behave the same. While his own ticks and chimes play he stops listening
        // (selfUntil), or he'd jump at them.
        if (t - sn.soundAt < 0.5f && t >= selfUntil) {
            if (!sn.soundInit) {
                sn.fast = sn.recent = sn.db;
                sn.room = std::min(sn.db, -30.f);
                sn.soundInit = true;
            }
            sn.fast += (sn.db - sn.fast) * (1.f - std::exp(-dt / 0.06f));
            const float before = sn.recent;
            sn.recent += (sn.db - sn.recent) * (1.f - std::exp(-dt / 0.5f));
            const float tau = sn.fast < sn.room ? 1.5f : 25.f * lerpf(1.3f, 0.6f, confidence());  // learns quiet fast, gets used to noise slowly
            sn.room = clampf(sn.room + (sn.fast - sn.room) * (1.f - std::exp(-dt / tau)), -90.f, -20.f);
            sn.excess = sn.fast - sn.room;
            // how loud it really is: over the room, but a very quiet room doesn't make every little sound loud
            const float lvl = std::max(sn.fast, sn.db);  // the raw level too: a bang can be over before the smoothed one gets there
            const float over = lvl - std::max(sn.room, kQuietRoom), jump = lvl - before;
            sn.slow += (sn.fast - std::max(sn.room, kQuietRoom) - sn.slow) * (1.f - std::exp(-dt / 0.6f));
            if (t - sn.blocksAt > 0.5f) beats.feed(t, sn.db);  // per-block levels from pet_feed_sound_levels go to the beat tracker directly
            // music isn't a fright or a noisy room: while it's playing (or might be) it takes a real bang
            const bool music = beats.music || beats.good > 0, maybeMusic = music || beats.conf > 0.2f;
            sn.habit = std::max(0.f, sn.habit - dt * (8.f / 30.f));  // getting used to a bang wears off in half a minute
            // a lively room for 15 s (not music, which might just be left on) means someone's about: that
            // goes to his body clock (stir)
            sn.livelyT = clampf(sn.livelyT + (sn.slow > 8.f && !beats.music ? dt : -0.25f * dt), 0.f, 30.f);
            if (sn.livelyT > 15.f && t - sn.stirHeardAt > 60.f) {
                sn.stirHeardAt = t;
                stir(memNow());
            }
            const float brave = confidence(), loud = p[P_SENSE_LOUD] * lerpf(0.9f, 1.2f, brave);
            const float startle = p[P_SENSE_STARTLE] * lerpf(0.9f, 1.2f, brave) + sn.habit + (music ? 8.f : 0.f);
            // which way it came from, if the host can tell, and only if that reading belongs to this sound
            const bool heard = p[P_SENSE_EARS] > 0.5f && t - sn.dirAt < 0.35f && sn.dirS > 0.25f && std::fabs(sn.dirX) > 0.15f;
            // a bit loud and sudden (a cough, a sneeze, a clap across the room): just a flinch, a quick blink,
            // and a look that way. Not a fright.
            auto flinch = [&] {
                sn.lastFlinch = t;
                sn.habit = std::min(sn.habit + 2.f, 16.f);
                nextSoundFidget = t + 2.0;
                bounce.v -= 0.45f;
                startBlink(-1.f, 0.7f);
                if (seq == nullptr || (bit >= 0 && bitAuto)) {
                    if (temp < 0 && (shown == PET_EXPR_NEUTRAL || shown == XP_NOTICE)) setTemp(XP_NOTICE, 0.7f);
                    if (heard) turnToSound(1.1f);
                }
            };
            // Really loud and sudden. A bang (a door slamming, a pan dropped) is over in a moment; music
            // starting, a hoover or shouting keep going. So he waits up to 0.3 s to tell them apart, unless
            // it's deafening (20 dB past the startle level), which counts at once.
            if (!listening && sn.bangAt < 0.0 && jump > startle && over > startle + 6.f && t - sn.lastStartle > 1.5f) {
                sn.bangAt = t;
                sn.bangPeak = over;
            }
            if (sn.bangAt >= 0.0) {
                sn.bangPeak = std::max(sn.bangPeak, over);
                if (over < sn.bangPeak - 8.f || sn.bangPeak > startle + 20.f) {  // fell 8 dB from its peak (or deafening): a bang. Startle, or wake
                    sn.bangAt = -1.0;
                    sn.lastStartle = t;
                    sn.habit = std::min(sn.habit + 8.f, 16.f);  // the next bang soon after has to be louder
                    mem.scares++;
                    lastScareT = t;
                    bond(TR_CONFIDENCE, -0.004f);
                    buzz(0.9f, 0.05f);
                    sound(SND_EEP, 0.08f);  // eep!
                    if (asleep) {
                        wakeWhy = "a bang";
                        wakeStartled();
                    } else {
                        activity();
                        setTemp(PET_EXPR_SURPRISED, 0.6f);
                        bounce.v -= 1.2f;
                        startBlink();
                    }
                    if (heard) turnToSound(1.4f);  // and he looks to see what that was
                } else if (t - sn.bangAt > 0.3f) {  // still loud after 0.3 s: something starting up. A flinch (or he wakes)
                    sn.bangAt = -1.0;
                    sn.lastStartle = t;
                    if (asleep) wake("a loud noise that kept on");
                    else flinch();
                }
            } else if (!listening && !asleep && autoMode && jump > 0.6f * startle && over > 0.6f * startle + 4.f &&
                       t - sn.lastStartle > 1.f && t - sn.lastFlinch > 0.8f) {
                flinch();
            }
            if (!listening && !asleep && autoMode && !music && !dancing && jump > 4.f && over > 6.f &&
                jump < 0.6f * startle && t >= nextSoundFidget && t - sn.lastStartle > 1.f) {
                nextSoundFidget = t + 2.2;
                tipCurious += 0.15f;
                if (heard && seq == nullptr) {  // a small noise over there: it turns to look, ears pricked
                    turnToSound(1.1f);
                    jel[sn.dirX > 0.f ? 1 : 0].v += 0.4f;
                    if (temp < 0 && shown == PET_EXPR_NEUTRAL) setTemp(rng.f01() < 0.3f ? PET_EXPR_CURIOUS : XP_NOTICE, 0.9f);
                    // nosy wins: bored, grumpy, lonely, even mid-sulk, a sound breaks through first (oh?), then
                    // the mood comes back over him
                    else if (temp < 0 && (shown == XP_M_BORED || shown == XP_M_GRUMPY || shown == XP_M_LONELY ||
                                          shown == XP_SULK || shown == PET_EXPR_POUTY || shown == PET_EXPR_BORED))
                        setTemp(XP_NOTICE, 1.1f);
                } else {  // (or, no telling where: a flick of the eyes)
                    startFidget();
                    fidgetUntil = t + rng.range(0.14f, 0.22f);
                }
            }
            // really loud, for a while (and not music): anxious until it calms down
            sn.loudT = sn.slow > loud && !listening && !maybeMusic ? sn.loudT + dt : 0.f;
            if (sn.loudT > 4.f && t - sn.lastLoud > 4.f) {  // 4 s: long enough to tell it's not music starting up
                event(PET_EVENT_LOUD, clampf((sn.slow - loud) / 15.f, 0.2f, 1.f));
                sn.lastLoud = t;
            }
        }

        // Battery: plugging in is a treat, running low he says so with a buzz and droops, and a full
        // charge gets a pop. Readings older than 30 s are ignored.
        if (t - sn.battAt < 30.f) {
            if (!sn.battInit) {
                sn.battInit = true;
                sn.prevPlugged = sn.plugged;
                sn.prevPct = sn.battPct;
            }
            if (sn.plugged && !sn.prevPlugged) {  // plugged in: yum, a charge of power (kCharge), then the battery
                if (!asleep && !booting()) {
                    endSpell();
                    // one of its ways of taking it, never the same twice running
                    int k = std::min(2, (int)(rng.f01() * 3.f));
                    if (chargeLast >= 0 && k >= chargeLast) k++;
                    else if (chargeLast < 0 && rng.f01() < 0.25f) k = 3;
                    chargeLast = k;
                    boltsFrom = boltsUntil = -1.0;
                    if (customTrigger(dp::TRIG_PLUGGED)) {
                    } else if (k == 0) {
                        playSequence(kCharge, SEQ_N(kCharge));
                        boltsFrom = t + 0.75;
                        boltsUntil = t + 1.95;
                    } else if (k == 1) {
                        playSequence(kChargeSip, SEQ_N(kChargeSip));
                    } else if (k == 2) {
                        playSequence(kChargeJolt, SEQ_N(kChargeJolt));
                    } else {
                        playSequence(kChargeHum, SEQ_N(kChargeHum));
                        boltsFrom = t + 1.58;
                        boltsUntil = t + 2.9;
                    }
                    seqMirrors = false;
                    batteryAfter = t + 4.f;
                } else if (asleep && dozedAlone && stayUp() && !sn.faceDownSleep && autoMode) {
                    wake("being plugged in");  // napping by day: power's here, up it gets
                } else {
                    buzz(0.5f, 0.05f);
                    buzz(0.5f, 0.05f, 0.15f);
                }
                nudge(0.15f, 0.1f, 0.f);
            } else if (!sn.plugged && sn.prevPlugged && !asleep) {
                setTemp(XP_NOTICE, 0.5f);
            }
            if (!sn.plugged && sn.battPct >= 0.f && sn.prevPct >= 0.f) {
                for (float level : {20.f, 10.f, 5.f})
                    if (sn.battPct < level && sn.prevPct >= level && !asleep) {  // just crossed 20%, 10% or 5%: getting low
                        buzz(0.35f, 0.06f);
                        buzz(0.35f, 0.06f, 0.25f);
                        if (t >= battUntil) showBatteryFor();  // the liquid, with him reacting to it
                        else showBattery(2.f);
                        nudge(-0.05f, -0.1f, 0.f);
                    }
            }
            if (sn.plugged && sn.battPct >= 99.f && sn.prevPct >= 0.f && sn.prevPct < 99.f && !asleep) {  // full!
                setTemp(XP_POP, 0.8f);
                bounce.v -= 1.f;
                showBattery(4.f);  // the liquid, full to the brim
            }
            sn.prevPlugged = sn.plugged;
            sn.prevPct = sn.battPct;
        }

        // Temperature: cold outright (under P_SENSE_COLD), or getting colder fast (stepping outside, an
        // open window, the freezer). The drop test compares a 20 s average with a 3 minute one, so it
        // works even if the absolute reading is off.
        if (t - sn.tempAt < 5.f) {
            if (!sn.tempInit) {
                sn.tempNow = sn.tempBase = sn.celsius;
                sn.tempInit = true;
            }
            sn.tempNow += (sn.celsius - sn.tempNow) * (1.f - std::exp(-dt / 20.f));
            sn.tempBase += (sn.tempNow - sn.tempBase) * (1.f - std::exp(-dt / 180.f));
            const bool cold = sn.tempNow < p[P_SENSE_COLD];
            const bool chilling = sn.tempBase - sn.tempNow > p[P_SENSE_CHILL];
            if ((cold || chilling) && t - sn.lastCold > 8.f) {
                event(PET_EVENT_COLD, 1.f);
                sn.lastCold = t;
            }
        }
    }

    // --------------------------------------------------------------- frame

    // One step of the whole pet: morph the params, read the senses, decide what to do, run the
    // springs (in substeps of at most 1/240 s so they stay stable at any frame rate), build the eye
    // shapes, and measure how fast things moved so the host can choose a frame rate. dt is capped at
    // 0.1 s, so a long stall just slows him down for a frame instead of flinging the springs.
    uint32_t prof[PR_UPDATE_N] = {};
    void update(float dt) {
        if (custFrozen) return;  // (paused part-way into one of the studio's animations: just as it is there)
        dt = clampf(dt, 0.f, 0.1f);
        t += dt;
        tw = (float)std::fmod(t, 4096.0);
        volume.store(P()[P_SOUND_VOLUME], std::memory_order_relaxed);
        uint32_t t0 = PROF_T();
        // Held still for the studio's pose editor (pet_custom_hold): none of his own life (no blinks, glances,
        // breathing, wandering pupils, idles or reactions), just the pose, so it can be worked on.
        const bool still = custHoldOn;
        float keep[4] = {};
        static constexpr int kLife[4] = {P_MOTION_BREATH, P_MOTION_DRIFT, P_MOTION_SACCADE, P_MOTION_PULSE};
        if (still) {
            for (int i = 0; i < 4; i++) keep[i] = cur[kLife[i]], cur[kLife[i]] = 0.f;
            blinkStart = nextBlink = t + 1e6;  // (no blink coming)
            nextBit = std::max(nextBit, t + 2.0);
        } else if (const float ek = custQuietK(); ek > 0.f) {
            // a made clip: his own life (breathing, drifting, darting, pulsing pupils) fades out under it
            for (int i = 0; i < 4; i++) keep[i] = cur[kLife[i]], cur[kLife[i]] *= 1.f - ek;
            nextBlink = std::max(nextBlink, t + 0.8);  // (his own blinks wait: the clip's blinks are its own)
        }
        const bool lifeKept = still || custQuietK() > 0.f;
        updateBlink();
        morph(dt);
        PROF(prof[PR_MORPH], t0);
        t0 = PROF_T();
        if (!still) senseStep(dt);
        PROF(prof[PR_SENSE], t0);
        t0 = PROF_T();
        if (!still) behave(dt);
        else {
            for (int e = 0; e < 2; e++) gazeTarget[e] = {custHold[e][LOOK_X], custHold[e][LOOK_Y]};
            headTarget = {custHold[1][HEAD_X], custHold[1][HEAD_Y]};
        }
        const V2 actEyes = bitEyes();
        const bool actLook = seqLookOn || arcOn || t < crossUntil || t < glanceUntil || glanceSteps > 0 ||
                             std::fabs(actEyes.x) + std::fabs(actEyes.y) > 1e-3f;  // (the clip's own look actions lead then)
        if (const float ek = still || actLook ? 0.f : custExactK(); ek > 0.f) {  // a made clip says where he looks, not his attention
            const bool flip = poseFlip();
            for (int e = 0; e < 2; e++) {
                const float* o = custOut[(e == 1) != flip ? 1 : 0];
                gazeTarget[e].x += ek * (o[LOOK_X] - gazeTarget[e].x), gazeTarget[e].y += ek * (o[LOOK_Y] - gazeTarget[e].y);
            }
            headTarget.x += ek * (custOut[1][HEAD_X] - headTarget.x), headTarget.y += ek * (custOut[1][HEAD_Y] - headTarget.y);
        } else if (custOver() && !still) {  // over his face: its looks and head moves on top of his own
            for (int e = 0; e < 2; e++) gazeTarget[e].x += custAdd[e][LOOK_X], gazeTarget[e].y += custAdd[e][LOOK_Y];
            headTarget.x += custAdd[1][HEAD_X], headTarget.y += custAdd[1][HEAD_Y];
        }
        if (const float qk = still ? 0.f : custQuietK(); qk > 0.f) pwNow.x *= 1.f - qk, pwNow.y *= 1.f - qk;  // (his pupils don't wander off on their own)
        PROF(prof[PR_BEHAVE], t0);
        t0 = PROF_T();
        customStep();
        const int steps = std::max(1, (int)std::ceil(dt / (1.f / 240.f)));
        const float h = dt / (float)steps;
        for (int i = 0; i < steps; i++) physics(h);
        customExact();
        quietS = std::max(custQuietK(), quietS - dt / 0.3f);
        if (still)  // (held: the lower lid's glide keeps up, so nothing stale shows when it lets go)
            for (int e = 0; e < 2; e++) lidBLag[e] = lidBLag2[e] = pose[e][LID_B].y + perfOff[e][LID_B];
        if (still) {
            for (int e = 0; e < 2; e++)
                for (int k = 0; k < 2; k++) gaze[e][k].reset(k ? gazeTarget[e].y : gazeTarget[e].x);
            head[0].reset(headTarget.x), head[1].reset(headTarget.y);
            // (settled at rest at once: nothing wobbling on, and none of his own roll, lean or tilt left over,
            // so only the pose shows)
            for (Spring* sp : {&bounce, &jel[0], &jel[1], &lean}) sp->reset(1.f);
            for (Spring* sp : {&pulse, &roll, &goo[0], &goo[1], &level, &surge, &sloshZ, &sloshRoll, &slosh[0][0], &slosh[0][1],
                               &slosh[1][0], &slosh[1][1]})
                sp->reset(0.f);
            for (Spring* sp : {&inert[0][0], &inert[0][1], &inert[1][0], &inert[1][1]}) sp->reset(sp->xp);
            pwNow = pwFrom = pwTo = pwBase = {0.f, 0.f};  // (his pupils' own wandering, centred)
        }
        PROF(prof[PR_PHYSICS], t0);
        t0 = PROF_T();
        updateBlink();
        buildScene();
        if (pixelStyle()) buildPixel(dt);
        else if (pixWas) pixWas = false, fullDirty = true;  // just switched back to the vector face: redraw everything
        PROF(prof[PR_SCENE], t0);
        t0 = PROF_T();
        measureMotion(dt);
        PROF(prof[PR_MOTION], t0);
        if (lifeKept)
            for (int i = 0; i < 4; i++) cur[kLife[i]] = keep[i];
        bumpShapeGeneration();  // shape bounds cached before this frame are stale now
    }

    // How far the most-moved part of the eyes travelled this frame, as pixels per second
    // (pet_screen_motion). Whatever can't be measured that way (digits, a friend, the UI, fireworks,
    // a part appearing or vanishing) reads as huge, so the host draws at its full rate.
    void measureMotion(float dt) {
        float m = 0.f;  // pixels, this frame
        for (int e = 0; e < 2; e++) {
            const EyeScene& E = eye[e];
            for (int i = 0; i < N_BODY; i++) {
                m = std::max(m, std::max(std::fabs(E.body[i].x - motionBody[e][i].x), std::fabs(E.body[i].y - motionBody[e][i].y)));
                motionBody[e][i] = E.body[i];
            }
            const V2* part[4] = {E.pupil, E.lidT, E.lidB, nullptr};
            const int n[4] = {E.pupilOn ? E.nPupil : 0, E.nLidT, E.nLidB, 0};
            for (int k = 0; k < 4; k++) {
                float b[4] = {1e9f, 1e9f, -1e9f, -1e9f};
                for (int i = 0; i < n[k]; i++) {
                    b[0] = std::min(b[0], part[k][i].x);
                    b[1] = std::min(b[1], part[k][i].y);
                    b[2] = std::max(b[2], part[k][i].x);
                    b[3] = std::max(b[3], part[k][i].y);
                }
                if (n[k] != motionN[e][k]) m = 1e6f;  // a part appeared or disappeared
                else if (n[k])
                    for (int j = 0; j < 4; j++) m = std::max(m, std::fabs(b[j] - motionBox[e][k][j]));
                motionN[e][k] = n[k];
                std::memcpy(motionBox[e][k], b, sizeof(b));
            }
            if (E.nDigit) m = 1e6f;
        }
        if (!motionInit || guest || ui.on || ui.nFw) m = 1e6f;
        motionInit = true;
        if (dt > 0.f) motionPx = std::min(m / dt, 1e6f);
        if (pixelStyle()) motionPx = 0.f;  // ASCII only changes on its 15 Hz tick: drawing faster gains nothing
    }

    // The BOOT button, fed every frame. A click peeks at the clock or timer; double and triple clicks
    // go to the host. Held 0.9-2 s it's a HOLD; held on to 6 s it's LONG (factory reset), with the
    // eyes shrinking and trembling from 2 s as a countdown, and letting go before 6 s cancels it.
    // Returns the gesture, if one finished this frame, for the host to act on.
    pet_button_t feedButton(bool down) {
        pet_button_t g = PET_BUTTON_NONE;
        if (down && !sn.btnWas) {
            sn.btnDownT = t;
            sn.btnHeld = sn.btnLong = false;
            seen();
            wake("BOOT");
            btnSw = swUi && peek == PEEK_STOPWATCH;
            if (btnSw) {  // the stopwatch's: start (or carry on) / stop, the moment it's pressed
                if (swOn) swHalt();
                else swGo();
            }
        }
        const float held = t - sn.btnDownT;
        if (down && !sn.btnHeld && held > 0.9f) {
            sn.btnHeld = true;
            sn.btnClicks = 0;
        }
        // still holding past 2 s: a countdown to factory reset (eyes shrink and tremble)
        resetHold = (down && !sn.btnLong) ? smooth01(2.f, 6.f, held) : 0.f;
        if (resetHold > 0.f) {
            shiverUntil = t + 0.1f;
            shiverAmt = 0.3f + 0.9f * resetHold;
        }
        if (down && !sn.btnLong && held >= 6.f) {
            sn.btnLong = true;
            resetHold = 0.f;
            buzz(1.f, 0.15f);
            g = PET_BUTTON_LONG;
        }
        if (!down && sn.btnWas && sn.btnHeld && !sn.btnLong && held < 2.f) g = PET_BUTTON_HOLD;  // (2-6 s: cancelled)
        if (!down && sn.btnWas && !sn.btnHeld && !btnSw) {
            sn.btnClicks++;
            sn.btnUpT = t;
        }
        if (!down && sn.btnClicks >= 2 && t - sn.btnUpT > 0.32f) {  // no more presses coming: a double or triple
            g = sn.btnClicks == 2 ? PET_BUTTON_DOUBLE : PET_BUTTON_TRIPLE;
            sn.btnClicks = 0;
            if (g == PET_BUTTON_TRIPLE) {  // three: the weather (a "nope" if it doesn't know it yet)
                if (wxKind) showWeather(wxKind, wxDay);
                else playSequence(kNope, SEQ_N(kNope));
            }
        }
        if (!down && sn.btnClicks == 1 && t - sn.btnUpT > 0.32f) {  // no second press within 0.32 s: a click
            sn.btnClicks = 0;
            g = PET_BUTTON_CLICK;
            // a click peeks: the timer (if running) -> the clock; each click the next (the battery is PWR's)
            if (dialOn) {  // that's it
                dialConfirm();
            } else if (alarmMenu) {  // put away
                closeAlarmMenu();
            } else if (ringing) {  // (the alarm clock: snooze; anything else: off)
                if (ringKind == RING_ALARM) snooze();
                else stopRing();
            } else if (focusReady) {  // the break's over: the next focus session
                startFocus(0.f);
            } else if (peek == PEEK_TIMER) {
                startPeek(PEEK_CLOCK, 3.4f);
            } else if (peek == PEEK_CLOCK) {
                peek = PEEK_NONE;
            } else if (t < battUntil) {
                putBatteryAway();  // the battery's showing: a click puts it away
            } else if (timerOn) {
                startPeek(PEEK_TIMER, 3.f);
            } else {
                startPeek(PEEK_CLOCK, 3.4f);
            }
        }
        sn.btnWas = down;
        return g;
    }

    // Something happened to him: a gesture found by senseStep, or an event from the host (pet_event).
    // intensity is 0..1. Each event moves his feelings and his bond with you, and plays a reaction.
    void event(int ev, float intensity) {
        intensity = clampf(intensity, 0.f, 1.f);
        if (dialOn && ev == PET_EVENT_SHAKE) {  // never mind
            closeDial();
            buzz(0.35f, 0.03f);
            return;
        }
        if (alarmMenu && ev == PET_EVENT_SHAKE) {
            closeAlarmMenu();
            buzz(0.35f, 0.03f);
            return;
        }
        if (swUi && peek == PEEK_STOPWATCH) {  // the stopwatch is up: PWR resets it, a shake puts it away
            if (ev == PET_EVENT_BATTERY) {
                if (swOn || swHeld > 0.f) swReset();
                return;
            }
            if (ev == PET_EVENT_SHAKE) {
                closeStopwatch();
                buzz(0.35f, 0.03f);
                return;
            }
        }
        const bool touch = ev == PET_EVENT_POKE || ev == PET_EVENT_PET || ev == PET_EVENT_GIGGLE;
        if (touch || ev == PET_EVENT_SHAKE || ev == PET_EVENT_FLICK) endSpell();  // you've got his attention: any mood spell he's in ends
        {  // a reaction from the owner's Hex pack (pet_custom.h) plays instead of his own, if one fits
            int trig = -1;
            switch (ev) {
                case PET_EVENT_POKE: trig = dp::TRIG_POKE; break;
                case PET_EVENT_GIGGLE: trig = dp::TRIG_DOUBLE_TAP; break;
                case PET_EVENT_PET: trig = dp::TRIG_STROKE; break;
                case PET_EVENT_SHAKE: trig = dp::TRIG_SHAKE; break;
                case PET_EVENT_FLICK: trig = dp::TRIG_FLICK; break;
                case PET_EVENT_LOUD: trig = dp::TRIG_LOUD; break;
                case PET_EVENT_COLD: trig = dp::TRIG_COLD; break;
                case PET_EVENT_BATTERY: trig = dp::TRIG_BUTTON; break;
                default: break;
            }
            if (trig >= 0 && customTrigger(trig)) {
                lastActivity = t;
                return;
            }
        }
        if (touch && !asleep && t - ahemAt < 9.0 && autoMode) {  // he was trying to get your attention (the ahem) under 9 s ago, and you came!
            activity();
            cheerUp();
            return;
        }
        if (!asleep) switch (ev) {  // how he's been treated lately tips which idle mood comes next
                case PET_EVENT_PET: tipMood(0.f, 0.5f, 0.f); break;
                case PET_EVENT_GIGGLE: tipMood(0.6f, 0.f, 0.f); break;
                case PET_EVENT_POKE: case PET_EVENT_FLICK: tipMood(0.2f, 0.f, 0.f); break;
                case PET_EVENT_SHAKE:
                    if (intensity > 0.45f) {
                        tipMood(0.f, 0.f, 1.f);
                        if (imoodForced < 0) setIdleMood(IM_GRUMPY, false);
                    }
                    break;
                default: break;
            }
        switch (ev) {
            case PET_EVENT_BLINK:
                startBlink();
                break;
            case PET_EVENT_POKE: {
                const bool wasAsleep = asleep;
                activity();
                if (wasAsleep) break;  // poked awake: the tired wake-up is the whole reaction
                pokes = (t - lastPoke < 3.f) ? pokes + 1 : 1;
                lastPoke = t;
                mem.pokes++;
                const float away = seen();
                // Pokes in a row (each within 3 s of the last): the first two are friendly, the third
                // gets a "hey!", and the fourth on makes him mad and costs some trust.
                if (pokes >= 4) hurt(0.45f, 0.012f, 0.003f);
                else if (pokes == 3) bond(TR_TRUST, -0.003f);
                else bond(TR_TRUST, 0.002f);  // a friendly tap is attention
                if (greeting() || away >= 180.f) {  // he's busy being glad to see you: just the squish
                    bounce.v -= 0.5f * intensity;
                    break;
                }
                cutBlink();
                if (pokes >= 4) buzz(0.7f, 0.28f);  // a grumble
                else buzz(pokes == 3 ? 0.85f : 0.9f, pokes == 3 ? 0.05f : 0.035f);  // a tap
                temp = -1;
                if (pokes >= 4) {
                    playSequence(kPokeMad, SEQ_N(kPokeMad));
                    nudge(-0.2f, 0.05f, 0.1f);
                } else if (pokes == 3) {
                    playSequence(kPokeHey, SEQ_N(kPokeHey));
                    nudge(-0.08f, 0.05f, 0.1f);
                } else {
                    // where it landed: right between the eyes (boop!), on an eye (a flinch, 60% of the
                    // time), or anywhere else
                    const float* pp = P();
                    const float ex = 0.5f * pp[P_LAYOUT_SPACING], dy = std::fabs(pokeAt.y - pp[P_LAYOUT_Y]);
                    const bool nose = std::fabs(pokeAt.x) < 0.09f && dy < 0.3f;
                    const bool onEye = !nose && std::fabs(std::fabs(pokeAt.x) - ex) < 0.4f * pp[P_LAYOUT_WIDTH] &&
                                       dy < 0.4f * pp[P_LAYOUT_HEIGHT];
                    if (nose) playSequence(kPokeNose, SEQ_N(kPokeNose));
                    else if (onEye && rng.f01() < 0.6f) playSequence(kPokeEye, SEQ_N(kPokeEye));
                    else {  // varied: a squeeze and delight, an "oh!", star eyes if he's bright, a tee-hee if he's silly
                        const float r = rng.f01();
                        const bool bright = imood == IM_CHEERFUL || imood == IM_PLAYFUL || imood == IM_CURIOUS;
                        const bool silly = imood == IM_PLAYFUL || imood == IM_CHEERFUL;
                        if (r < 0.4f) playSequence(kPoke, SEQ_N(kPoke));
                        else if (r < 0.6f) playSequence(kPokeGasp, SEQ_N(kPokeGasp));
                        else if (r < 0.8f) bright ? playSequence(kPokeBright, SEQ_N(kPokeBright)) : playSequence(kPoke, SEQ_N(kPoke));
                        else silly ? playSequence(kPokeTeehee, SEQ_N(kPokeTeehee)) : playSequence(kPokeGasp, SEQ_N(kPokeGasp));
                    }
                    nudge(0.08f, 0.06f, 0.2f);
                }
                seqSide = pokeAt.x > 0.05f ? 1.f : (pokeAt.x < -0.05f ? -1.f : (rng.f01() < 0.5f ? -1.f : 1.f));
                seqMirrors = true;  // mirrored so the sequence's "right" eye is the one by your finger
                bounce.v -= 0.8f * intensity;  // the finger's push
                break;
            }
            case PET_EVENT_SHAKE:
                activity();
                mem.shakes++;
                if (intensity > 0.45f) {
                    hurt(0.6f + 0.4f * intensity, 0.012f + 0.008f * intensity, 0.006f);
                    lastScareT = t;
                    nudge(-0.18f, 0.1f, 0.f);
                    setTemp(PET_EXPR_DIZZY, 2.2f + intensity);
                    annoyAfter = tempUntil;  // ...and then it's mad at you
                    blinkAt = -1.f;          // no blink after the knock: he's dizzy now
                } else {  // a knock: pupils shrink to dots for a moment, then a blink
                    buzz(1.f, 0.06f);
                    nudge(-0.02f, 0.08f, 0.15f);
                    bond(TR_CONFIDENCE, -0.003f);
                    mem.scares++;
                    lastScareT = t;
                    setTemp(XP_STARTLE, 1.6f * lerpf(1.25f, 0.75f, confidence()));
                    blinkAt = tempUntil;
                    shiverUntil = t + 0.3f;
                    shiverAmt = 0.5f;
                    bounce.v -= 1.f;
                }
                break;
            case PET_EVENT_WAKE:
                if (asleep) wake(sn.faceDownSleep ? "being turned face-up" : "a wake event");  // the tired wake-up
                else setTemp(PET_EXPR_SURPRISED, 0.5f);
                break;
            case PET_EVENT_SLEEP:
                fallAsleep();
                dozedAlone = true;
                break;
            case PET_EVENT_LOUD:
                wake("a loud room");
                nudge(-0.08f, 0.15f, 0.f);
                bond(TR_CONFIDENCE, -0.001f);
                lastScareT = t;
                setTemp(PET_EXPR_ANXIOUS, (2.5f + 1.5f * intensity) * lerpf(1.3f, 0.65f, confidence()));
                shiverUntil = t + 1.f + intensity;
                shiverAmt = 0.6f + 0.6f * intensity;
                break;
            case PET_EVENT_COLD:
                nudge(-0.08f, -0.08f, 0.f);
                setTemp(PET_EXPR_SAD, 2.5f);
                shiverUntil = t + 2.5f;
                shiverAmt = 0.9f;
                break;
            case PET_EVENT_PET: {  // purrs while stroked, then looks up delighted
                activity();
                seen();
                mem.pets++;
                touchPets++;
                const bool fav = sn.down && spotAt(sn.pos) == favouriteSpot();
                if (sn.down) mem.spot[spotAt(sn.pos)] += 1.2f;
                bond(TR_TRUST, 0.01f * (0.6f + 0.8f * mem.temper.cuddly));
                bond(TR_CONFIDENCE, 0.002f);
                forgive(1.f);
                if (grudgeW > 0.5f && touchPets <= 2) {  // still cross: "...hmm." Two strokes won't win him round
                    setTemp(PET_EXPR_SUSPICIOUS, 1.3f);
                    break;
                }
                nudge(fav ? 0.18f : 0.12f, 0.03f, 0.1f);  // a bigger lift on his favourite spot
                if (seq == kPetAfter) endSeq();
                if (temp != XP_PURR) {  // melting into your hand: a soft squash, the eye by your finger most
                    bounce.v -= 0.6f;
                    jel[sn.pos.x > 0.f ? 1 : 0].v -= 0.5f;
                    hintFlip = sn.pos.x < 0.f ? 1 : 0;  // the purr face flipped so its right eye is the one by your finger
                }
                setTemp(XP_PURR, 1.4f);
                delightAfter = tempUntil;
                break;
            }
            case PET_EVENT_GIGGLE:  // double tap
                activity();
                if (asleep) break;
                seen();
                mem.giggles++;
                bond(TR_PLAY, 0.012f);
                bond(TR_TRUST, 0.004f);
                if (greeting()) break;
                cutBlink();
                for (int i = 0; i < 3; i++) buzz(0.45f, 0.03f, 0.18f * (float)i);  // he-he-he
                sound(SND_GIGGLE);
                temp = -1;
                playSequence(kGiggle, SEQ_N(kGiggle));
                seqSide = pokeAt.x < 0.f ? -1.f : 1.f;
                seqMirrors = true;
                nudge(0.12f, 0.06f, 0.1f);
                break;
            case PET_EVENT_FLICK: {  // swiped across: knocked sideways; flick it about and it gets dizzy
                activity();
                if (asleep) break;
                sn.swipes = (t - sn.lastSwipe < 2.5f) ? sn.swipes + 1 : 1;
                sn.lastSwipe = t;
                buzz(0.8f, 0.05f);
                nudge(-0.04f, 0.06f, 0.1f);
                seen();
                mem.flicks++;
                bond(TR_PLAY, 0.006f);
                if (sn.swipes >= 3) {
                    hurt(0.35f, 0.008f, 0.004f);
                    sn.swipes = 0;
                    setTemp(PET_EXPR_DIZZY, 2.2f);
                    annoyAfter = tempUntil;
                    break;
                }
                temp = -1;
                playSequence(kFlick, SEQ_N(kFlick));
                seqSide = pokeAt.x < 0.f ? -1.f : 1.f;
                seqMirrors = true;
                break;
            }
            case PET_EVENT_BATTERY:  // the PWR button: shows the battery, and a second press puts it away
                if (t < battUntil) {
                    putBatteryAway();
                } else {
                    showBatteryFor();
                    buzz(0.3f, 0.025f);
                }
                break;
            case PET_EVENT_LOOK_AROUND:
                activity();
                glanceSteps = 3;
                glance = {rng.f01() < 0.5f ? -0.8f : 0.8f, 0.f};
                glanceUntil = t + 0.55f;
                break;
            default:
                break;
        }
    }
};

// --------------------------------------------------------------------- C API

// The public functions from pet.h. Each is a thin wrapper: check the pointer, then call into the
// pet struct above or set its fields. What each one is for is documented in core/include/pet.h.

extern "C" {

pet_t* pet_create(int width, int height, uint32_t seed) {
    if (width <= 0 || height <= 0) return nullptr;
    return new pet(width, height, seed);
}

void pet_destroy(pet_t* p) { delete p; }

void pet_resize(pet_t* p, int w, int h) {
    if (!p || w <= 0 || h <= 0) return;
    p->W = w;
    p->H = h;
    p->prevBox = {};
    p->prevLiq = {};
    for (Box& b : p->prevBub) b = {};
    p->fullDirty = true;
    p->buildScene();
}

void pet_update(pet_t* p, float dt) {
    if (p) p->update(dt);
}

void pet_render(pet_t* p, void* dst, int stride, int x, int y, int w, int h, pet_format_t fmt, int dither) {
    if (p) p->render(p->scratch, dst, stride, x, y, w, h, fmt, dither);
}

pet_scratch_t* pet_scratch_create(void) { return new pet_scratch(); }
void pet_scratch_destroy(pet_scratch_t* s) { delete s; }

size_t pet_bytes(void) { return sizeof(pet); }

size_t pet_scratch_bytes(const pet_scratch_t* s) {
    return s ? s->work.capacity() * sizeof(Px) + s->arena.bytes() : 0;
}

void pet_profile_clock(uint32_t (*cycles)(void)) { gProfClock = cycles; }

int pet_profile_take(pet_t* p, pet_scratch_t* const* scratches, int n, char* out, int cap) {
#ifdef PET_PROFILE
    if (!p || !out || cap <= 0) return 0;
    static const char* kU[PR_UPDATE_N] = {"morph", "sense", "behave", "physics", "scene", "motion"};
    static const char* kR[PR_RENDER_N] = {"bg", "eye-raster", "eye-blend", "other", "convert", "goo", "ui"};
    int len = std::snprintf(out, cap, "update Mcyc:");
    for (int i = 0; i < PR_UPDATE_N && len < cap; i++) {
        len += std::snprintf(out + len, cap - len, " %s %.2f", kU[i], p->prof[i] / 1e6);
        p->prof[i] = 0;
    }
    for (int k = 0; k < n && len < cap; k++) {
        if (!scratches[k]) continue;
        len += std::snprintf(out + len, cap - len, " | render%d:", k);
        for (int i = 0; i < PR_RENDER_N && len < cap; i++) {
            len += std::snprintf(out + len, cap - len, " %s %.2f", kR[i], scratches[k]->prof[i] / 1e6);
            scratches[k]->prof[i] = 0;
        }
    }
    return len;
#else
    (void)p, (void)scratches, (void)n, (void)out, (void)cap;
    return 0;
#endif
}

const char* pet_wake_reason(const pet_t* p) { return p && p->wakeWhy[0] != '-' ? p->wakeWhy : ""; }

int pet_prepare_count(pet_t* p) { return p ? p->gooPrepareCount() : 0; }
void pet_prepare(pet_t* p, int part) {
    if (p) p->gooPrepare(part);
}

void pet_render_with(const pet_t* p, pet_scratch_t* s, void* dst, int stride, int x, int y, int w, int h,
                     pet_format_t fmt, int dither) {
    if (p && s) p->render(*s, dst, stride, x, y, w, h, fmt, dither);
}

void pet_redraw(pet_t* p) {
    if (p) p->fullDirty = true;
}

float pet_screen_motion(const pet_t* p) { return p ? p->motionPx : 0.f; }

void pet_set_screen_turn(pet_t* p, int degrees) {
    if (!p) return;
    const int d = ((degrees % 360) + 360) % 360;
    p->turn = d == 90 || d == 180 || d == 270 ? d : 0;
    if (p->guest) p->guest->turn = p->turn;
    p->fullDirty = true;
    p->buildScene();
}

// Hands the host up to `max` rects to redraw (x, y, w, h each, top ones first): the eyes' box, the
// battery liquid's surface band, and its bubbles' little boxes. Each has whatever an earlier one already
// covers cut away, so the liquid band behind the eyes becomes its bits either side. If that doesn't save
// at least a fifth of the area of one box round them all, it returns that one box instead. calm[k] is 1
// for a rect with only liquid in it, which the host can send without waiting for the panel's refresh.
int pet_take_dirty_rects(pet_t* p, int* xywh, int* calm, int max) {
    if (!p || !xywh || max < 1) return 0;
    const Box all{0, 0, p->W, p->H};
    Box in[2 + pet_t::kBubN];
    int nIn = 0;
    in[nIn++] = intersect(p->dirty, all);
    in[nIn++] = intersect(p->dirtyLiq, all);
    for (const Box& b : p->dirtyBub) in[nIn++] = intersect(b, all);
    if (p->fullDirty) {
        for (Box& b : in) b = {};
        in[0] = all;
    }
    p->dirty = p->dirtyLiq = {};
    for (Box& b : p->dirtyBub) b = {};
    p->fullDirty = false;
    auto area = [](const Box& r) { return r.empty() ? 0L : (long)(r.x1 - r.x0) * (r.y1 - r.y0); };
    Box u;
    for (const Box& b : in) u = unite(u, b);
    if (u.empty()) return 0;
    static constexpr int kMaxOut = 48;
    Box out[kMaxOut];
    bool still[kMaxOut];  // only liquid and bubbles in it, no eyes
    int n = 0;
    bool over = false;
    for (int i = 0; i < nIn && !over; i++) {
        if (in[i].empty()) continue;
        Box parts[kMaxOut], next[kMaxOut];
        int np = 0;
        parts[np++] = in[i];
        for (int j = 0; j < n && np > 0 && !over; j++) {  // cut away what the rects so far already cover
            int nn = 0;
            for (int k = 0; k < np; k++) {
                const Box& b = parts[k];
                const Box ab = intersect(b, out[j]);
                if (ab.empty()) {
                    next[nn++] = b;
                    continue;
                }
                const Box bits[4] = {{b.x0, b.y0, b.x1, ab.y0}, {b.x0, ab.y1, b.x1, b.y1},
                                     {b.x0, ab.y0, ab.x0, ab.y1}, {ab.x1, ab.y0, b.x1, ab.y1}};
                for (const Box& r : bits)
                    if (!r.empty()) {
                        if (nn == kMaxOut) over = true;
                        else next[nn++] = r;
                    }
            }
            std::copy(next, next + nn, parts);
            np = nn;
        }
        for (int k = 0; k < np; k++) {
            if (n == kMaxOut) over = true;
            else still[n] = i > 0, out[n++] = parts[k];
        }
    }
    // Too many: join the pair that adds the least extra area. The result may overlap others a little,
    // which only means a few pixels drawn twice, identically.
    while (!over && n > max) {
        long best = -1;
        int bi = 0, bj = 1;
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++) {
                const long c = area(unite(out[i], out[j])) - area(out[i]) - area(out[j]);
                if (best < 0 || c < best) best = c, bi = i, bj = j;
            }
        out[bi] = unite(out[bi], out[bj]);
        still[bi] = still[bi] && still[bj];
        --n;
        out[bj] = out[n], still[bj] = still[n];
    }
    long sum = 0;
    for (int i = 0; i < n; i++) sum += area(out[i]);
    if (over || area(u) < sum * 5 / 4) {  // saves under a fifth (or ran out of room): the one box
        out[0] = u;
        still[0] = in[0].empty();
        n = 1;
    }
    int order[kMaxOut];
    for (int i = 0; i < n; i++) order[i] = i;
    std::sort(order, order + n, [&](int l, int r) { return out[l].y0 < out[r].y0; });
    for (int k = 0; k < n; k++) {
        const Box& b = out[order[k]];
        xywh[4 * k] = b.x0, xywh[4 * k + 1] = b.y0, xywh[4 * k + 2] = b.x1 - b.x0, xywh[4 * k + 3] = b.y1 - b.y0;
        if (calm) calm[k] = still[order[k]];
    }
    return n;
}

int pet_take_dirty_rect(pet_t* p, int* x, int* y, int* w, int* h) {
    if (!p) return 0;
    Box d = unite(p->dirty, p->dirtyLiq);
    for (Box& b : p->dirtyBub) d = unite(d, b), b = {};
    d = p->fullDirty ? Box{0, 0, p->W, p->H} : intersect(d, Box{0, 0, p->W, p->H});
    p->dirty = p->dirtyLiq = {};
    p->fullDirty = false;
    if (d.empty()) return 0;
    if (x) *x = d.x0;
    if (y) *y = d.y0;
    if (w) *w = d.x1 - d.x0;
    if (h) *h = d.y1 - d.y0;
    return 1;
}

void pet_look_at(pet_t* p, float x, float y, float strength) {
    if (!p) return;
    p->look = {x, y};
    p->lookStrength = clampf(strength, 0.f, 1.f);
}

void pet_set_auto(pet_t* p, int enabled) {
    if (!p) return;
    p->autoMode = enabled != 0;
    if (!p->autoMode) p->micro = {0.f, 0.f};
    p->lastActivity = p->t;
}

void pet_set_expression(pet_t* p, pet_expr_t e, float hold) {
    if (!p || e < 0 || e >= PET_EXPR_COUNT) return;
    p->endSeq();
    if (hold > 0.f) {
        p->setTemp(e, hold);
        return;
    }
    p->temp = -1;
    if (e == PET_EXPR_ASLEEP) {
        p->fallAsleep();
        return;
    }
    p->asleep = false;
    p->spellOn = false;
    p->mood = e;
    p->lastActivity = p->t;
}

int pet_expr_variant_count(int expr) { return expr >= 0 && expr < PET_EXPR_COUNT ? variantCount(expr) : 0; }

void pet_show_expression_variant(pet_t* p, pet_expr_t e, int variant, float hold) {
    if (!p || e < 0 || e >= PET_EXPR_COUNT) return;
    p->hintVar = variant >= 0 ? std::min(variant, variantCount(e) - 1) : -1;
    p->hintFlip = variant >= 0 ? 0 : -1;  // a chosen variant is shown unflipped, as drawn
    p->lastShown = -1;                    // a new showing, even if it's already showing this one
    pet_set_expression(p, e, hold);
}

void pet_feed_time(pet_t* p, double unix_seconds, int utc_offset_minutes) {
    if (!p) return;
    p->wallUnix = unix_seconds;
    p->wallAt = p->t;
    p->tzMin = utc_offset_minutes;
}
void pet_show_time(pet_t* p) {
    if (p) p->startPeek(pet::PEEK_CLOCK, 3.4f);
}
void pet_show_timer(pet_t* p) {
    if (p && p->timerOn) p->startPeek(pet::PEEK_TIMER, 3.f);
}
void pet_timer_start(pet_t* p, float seconds) {
    if (p) p->startTimer(seconds);
}
void pet_timer_stop(pet_t* p) {
    if (p) p->stopTimer();
}
float pet_timer_remaining(const pet_t* p) { return p ? p->timerLeft() : -1.f; }
double pet_timer_end(const pet_t* p) {  // (a plain timer: a focus session isn't kept through a power-off)
    return (p && p->timerOn && p->timerKind == pet::TK_PLAIN && p->timerEndUnix > 0.0) ? p->timerEndUnix : 0.0;
}
double pet_next_wake(const pet_t* p) { return p ? p->nextWake() : 0.0; }
int pet_alarms_get(const pet_t* p, pet_alarm_t* out, int max) {
    if (!p) return 0;
    const int n = std::min(p->nAlarms, max);
    for (int i = 0; i < n && out; i++)
        out[i] = {p->alarms[i].min, p->alarms[i].daily ? 1 : 0, p->alarms[i].on ? 1 : 0, p->alarms[i].on ? p->alarms[i].at : 0.0};
    return p->nAlarms;
}
int pet_alarms_restore(pet_t* p, const pet_alarm_t* a, int n) {
    if (!p || !p->hasTime()) return 0;  // (it needs the time first)
    p->nAlarms = 0;
    for (int i = 0; i < n && a; i++) p->restoreAlarm(a[i].minutes, a[i].daily != 0, a[i].on != 0, a[i].at);
    p->sortAlarms();
    return 1;
}
void pet_show_alarms(pet_t* p) {
    if (p) p->openAlarmMenu();
}
void pet_alarm_set(pet_t* p, int minutes, int daily) {
    if (p) p->setAlarm((float)(((minutes % 1440) + 1440) % 1440) + 1440.f + (daily ? 2880.f : 0.f));
}
void pet_alarm_cancel(pet_t* p) {
    if (p && (p->nextAlarmAt() > 0.0 || p->snoozeUnix > 0.0 || p->ringing)) p->cancelAlarm();
}
void pet_focus_start(pet_t* p, float seconds) {
    if (p) p->startFocus(seconds);
}
void pet_timer_restore(pet_t* p, double unix_end) {
    // Needs the wall clock first (pet_feed_time). A timer that ran out more than 5 minutes ago while
    // he was off is forgotten; one that only just ran out still rings.
    if (!p || unix_end <= 0.0 || !p->hasTime() || p->nowUnix() - unix_end > 300.0) return;
    p->timerOn = true;
    p->timerEndUnix = unix_end;
    p->timerEndT = p->t + (float)(unix_end - p->nowUnix());
    p->timerSetFor = std::max(1.f, (float)(unix_end - p->nowUnix()));  // (what's left is all it knows: a full ring)
    p->nextWatch = p->t + 30.f;
}

void pet_play_boot(pet_t* p, float one_in) {
    if (p) p->playBoot(one_in);
}

void pet_play_poweron(pet_t* p) {
    if (p) p->playPowerOn();
}

void pet_play_wakeup(pet_t* p) {
    if (!p) return;
    p->asleep = true;
    p->wakeWhy = "the end of a nap (pet_play_wakeup)";
    p->activity();  // asleep + activity = the tired wake-up
}

void pet_play_reveal(pet_t* p, const float* values, float one_in) {
    if (p && values) p->playReveal(values, one_in);
}

void pet_feed_battery(pet_t* p, float percent, int plugged_in) {
    if (!p) return;
    p->sn.battAt = p->t;
    p->sn.battPct = percent < 0.f ? -1.f : clampf(percent, 0.f, 100.f);
    p->sn.plugged = plugged_in != 0;
}

pet_button_t pet_feed_button(pet_t* p, int down) { return p ? p->feedButton(down != 0) : PET_BUTTON_NONE; }

void pet_set_feel(pet_t* p, float joy, float energy, float focus) {
    if (!p) return;
    p->feel.joy = clampf(joy, 0.f, 1.f);
    p->feel.energy = clampf(energy, 0.f, 1.f);
    p->feel.focus = clampf(focus, 0.f, 1.f);
}

void pet_poke(pet_t* p, float x, float y, float intensity) {
    if (!p) return;
    p->pokeAt = {x, y};
    p->event(PET_EVENT_POKE, intensity);
}

void pet_event(pet_t* p, pet_event_t ev, float intensity) {
    if (p) p->event(ev, intensity);
}

void pet_get_state(const pet_t* p, pet_state_t* out) {
    if (!p || !out) return;
    out->head_yaw = p->head[0].y;
    out->head_pitch = p->head[1].y;
    out->gaze_x = 0.5f * (p->gaze[0][0].y + p->gaze[1][0].y);
    out->gaze_y = 0.5f * (p->gaze[0][1].y + p->gaze[1][1].y);
    out->blink = std::max(p->blink[0], p->blink[1]);
    out->expression = gExpr[p->shown].pub;
    out->expr_variant = p->shownVar;
    out->asleep = p->asleep ? 1 : 0;
    out->idle_anim = p->bit;
    out->idle_mood = p->imood;
    out->joy = p->feel.joy;
    out->energy = p->feel.energy;
    out->focus = p->feel.focus;
    out->battery_ui = clampf(p->battUi.y, 0.f, 1.f);
    out->battery = p->hasBattery() ? p->sn.battPct : -1.f;
    out->plugged_in = p->onPower() ? 1 : 0;
    out->relaxed = p->relaxW;
    out->chill = p->chillW;
    out->dancing = p->dancing;
    out->dreaming = p->remOn;
    out->holiday = p->holidayNow;
    out->weather = p->wxKind;
    out->weather_showing = p->weatherShowing() ? p->wxShow : 0;
    out->listen_held = p->sn.talk ? 1 : 0;
    out->fireworks = p->fireworksOn();
    out->friend_near = p->fr.near;
    out->playing = p->fr.play;
    out->timer = p->timerLeft();
    out->ringing = p->ringing ? 1 : 0;
    out->peek = p->peek;
    out->muted = p->muted ? 1 : 0;
    out->listening = p->listening;
    out->head_roll = p->roll.y + p->pose[1][ROLL].y + p->perfOff[1][ROLL] + p->level.y + p->sloshRoll.y;
}

void pet_feed_touch(pet_t* p, int down, float x, float y) {
    if (!p) return;
    p->sn.down = down != 0;
    if (p->sn.down) p->sn.pos = {x, y};
}

void pet_feed_motion(pet_t* p, float ax, float ay, float az, float gx, float gy, float gz) {
    if (!p) return;
    p->sn.acc[0] = ax;
    p->sn.acc[1] = ay;
    p->sn.acc[2] = az;
    p->sn.gyr[0] = gx;
    p->sn.gyr[1] = gy;
    p->sn.gyr[2] = gz;
    p->sn.motionAt = p->t;
}

float pet_haptic(pet_t* p) { return p ? p->haptic() : 0.f; }

int pet_audio_render(pet_t* p, int16_t* out, int frames, int sample_rate) {
    if (!out || frames <= 0) return 0;
    if (!p || sample_rate <= 0) {
        std::memset(out, 0, sizeof(int16_t) * (size_t)frames);
        return 0;
    }
    return p->renderAudio(out, frames, sample_rate);
}

void pet_button_cancel(pet_t* p) {
    if (!p) return;
    p->sn.btnWas = p->sn.btnHeld = p->sn.btnLong = false;
    p->sn.btnClicks = 0;
    p->resetHold = 0.f;
}

void pet_set_muted(pet_t* p, int muted, int animate) {
    if (p && (muted != 0) != p->muted) p->setMuted(muted != 0, animate != 0);
}

void pet_set_silent(pet_t* p, int silent) {
    if (!p) return;
    p->silent = silent != 0;
    p->setMuted(p->silent || p->muted, false);
}

void pet_listen(pet_t* p, int listening) {
    if (p) p->listen(listening != 0);
}

pet_command_t pet_heard(pet_t* p, const char* words) { return p ? p->heard(words) : PET_CMD_NONE; }

pet_command_t pet_parse_command(const char* words, float* timer_seconds) { return parseCommand(words, timer_seconds); }

int pet_memory_save(pet_t* p, void* out, int capacity) {
    if (!p) return 0;
    p->mem.savedAt = p->memNow();
    const int n = saveMemory(p->mem, out, capacity);
    if (n > 0) {
        p->memDirty = p->memUrgent = false;
        p->memSavedT = p->t;
        p->memSavedAsleep = p->asleep;
    }
    return n;
}

int pet_memory_load(pet_t* p, const void* data, int size) {
    if (!p || !loadMemory(p->mem, data, size)) return 0;
    p->memLoaded = true;
    p->memSynced = false;  // the time spent switched off is counted once the clock is known
    p->memDirty = p->memUrgent = false;
    p->memSavedT = p->t;
    p->grudgeW = smooth01(0.f, 30.f, p->mem.grudge) * (0.55f + 0.45f * p->mem.grudgeHurt);
    return 1;
}

void pet_memory_new(pet_t* p, uint32_t seed) {
    if (!p) return;
    p->mem = newMemory(seed);
    p->memLoaded = p->memSynced = false;
    p->memDirty = p->memUrgent = true;
    p->grudgeW = p->waitW = p->mopeyW = 0.f;
    p->greetAway = -1.f;
    p->celebrate = false;
    p->seenT = p->t;
}

int pet_memory_should_save(const pet_t* p) { return p ? p->memShouldSave() : 0; }

void pet_memory_time_travel(pet_t* p, double seconds) {
    if (!p || seconds <= 0.0) return;
    p->memShift += seconds;  // for tests: the next frame sees the jump, so grudges fade and days go by
    p->seenT -= (float)seconds;
    if (p->hasTime()) p->dayTick(p->memNow());
    p->memMinuteT = -1000.f;  // recheck his daily routine on the next frame
    p->memDirty = true;
}

void pet_get_memory(const pet_t* p, pet_memory_info_t* out) {
    if (!p || !out) return;
    std::memset(out, 0, sizeof(*out));
    const Memory& m = p->mem;
    out->cuddly = m.temper.cuddly;
    out->bold = m.temper.bold;
    out->playful = m.temper.playful;
    out->sociable = m.temper.sociable;
    out->sulk_minutes = m.temper.sulkMinutes;
    out->trust = m.trait[TR_TRUST];
    out->confidence = m.trait[TR_CONFIDENCE];
    out->playfulness = m.trait[TR_PLAY];
    out->trust_base = traitBase(m.temper, TR_TRUST);
    out->confidence_base = traitBase(m.temper, TR_CONFIDENCE);
    out->playfulness_base = traitBase(m.temper, TR_PLAY);
    out->grudge_left = m.grudge;
    out->born = m.born;
    out->last_seen = m.lastSeen;
    out->away = p->awayNow();
    out->days_together = m.days;
    out->streak = m.streak;
    out->pets = m.pets;
    out->pokes = m.pokes;
    out->shakes = m.shakes;
    out->giggles = m.giggles;
    out->flicks = m.flicks;
    out->scares = m.scares;
    for (int i = 0; i < 9; i++) out->spot[i] = m.spot[i];
    out->favourite_spot = p->favouriteSpot();
    for (int h = 0; h < 24; h++) out->hours[h] = m.hours[h];
    out->usual_hour = p->routineHour();
    out->waiting = p->waiting;
    out->bed_minute = m.bedMin;
    out->wake_minute = m.wakeMin;
    out->nights_learned = m.nights;
    out->night = p->nightK();
}

void pet_feed_carried(pet_t* p, float ax, float ay) {
    if (!p) return;
    p->sn.carry = {ax, ay};
    p->sn.carryAt = p->t;
}

void pet_feed_presence(pet_t* p, int here) {
    if (!p) return;
    if (here) {
        p->seen();
        p->wake("you came back (presence)");
    } else {
        p->gone();
    }
}

void pet_feed_sound(pet_t* p, float dbfs) {
    if (!p) return;
    p->sn.db = clampf(dbfs, -120.f, 0.f);
    p->sn.soundAt = p->t;
}

void pet_feed_sound_levels(pet_t* p, const float* dbfs, const float* onsets, int count, float block_seconds) {
    if (!p || !dbfs || count <= 0) return;
    double e = 0.0;  // the overall level: mean power over all the blocks, as one longer block
    for (int i = 0; i < count; i++) e += std::pow(10.0, clampf(dbfs[i], -120.f, 0.f) / 10.0);
    p->sn.db = clampf((float)(10.0 * std::log10(std::max(e / count, 1e-12))), -120.f, 0.f);
    p->sn.soundAt = p->sn.blocksAt = p->t;
    if (p->t < p->selfUntil) return;  // his own sounds are playing: keep them from the beat tracker
    const float bs = clampf(block_seconds, 0.001f, 0.1f);
    for (int i = 0; i < count; i++) {  // each block timed by when it was heard, the last one just now
        const double at = p->t - (double)(count - 1 - i) * bs;
        if (onsets) p->beats.feedOnset(at, std::max(onsets[i], 0.f));
        else p->beats.feed(at, clampf(dbfs[i], -120.f, 0.f));
    }
}

void pet_feed_sound_direction(pet_t* p, float x, float strength) {
    if (!p || !(strength > 0.f)) return;
    // keep the clearest reading of the last moment (a sound's onset), not just the latest
    if (p->t - p->sn.dirAt < 0.3f && strength < p->sn.dirS) return;
    p->sn.dirX = clampf(p->P()[P_SENSE_EARS_FLIP] > 0.5f ? -x : x, -1.f, 1.f);
    p->sn.dirS = clampf(strength, 0.f, 1.f);
    p->sn.dirAt = p->t;
}

void pet_set_weather(pet_t* p, pet_weather_t w, float temp_c, int is_day) {
    if (!p || w < PET_WEATHER_NONE || w >= PET_WEATHER_COUNT) return;
    p->wxKind = w;
    p->wxDay = is_day != 0;
    p->wxTemp = temp_c;
}

void pet_set_boot_style(pet_t* p, int style) {
    if (p) p->bootStyle = style == 1 ? 1 : 0;
}

void pet_show_weather(pet_t* p) {
    if (p && p->wxKind) p->showWeather(p->wxKind, p->wxDay);
}

void pet_preview_weather(pet_t* p, pet_weather_t w, int is_day) {
    if (!p) return;
    pet_set_weather(p, w, p->wxTemp, is_day);
    p->showWeather(w, is_day != 0);
}

const char* pet_weather_name(int w) {
    static const char* kNames[PET_WEATHER_COUNT] = {"None", "Clear", "Cloudy", "Rain", "Thunder", "Snow", "Fog"};
    return w >= 0 && w < PET_WEATHER_COUNT ? kNames[w] : "";
}

int pet_holiday_count(void) { return HOL_N; }

const char* pet_holiday_name(int h) {
    static const char* kNames[HOL_N] = {"None",      "New Year", "Valentine's",  "Halloween",
                                        "Christmas", "Ramadan",  "Eid al-Fitr", "Eid al-Adha"};
    return h >= 0 && h < HOL_N ? kNames[h] : "";
}

void pet_preview_holiday(pet_t* p, int h) {
    if (p) p->holidayPreview = h >= 0 && h < HOL_N ? h : -1;
}

uint32_t pet_friend_id(const pet_t* p) { return p ? p->myId() : 0u; }

void pet_friend_near(pet_t* p, uint32_t friend_id, int near) {
    if (p && friend_id && friend_id != p->myId()) p->friendNear(friend_id, near != 0);
}

int pet_friend_outbox(pet_t* p, char* msg, int capacity) {
    if (!p || !msg || capacity <= 0 || p->outTail == p->outHead) return 0;
    std::snprintf(msg, (size_t)capacity, "%s", p->outbox[p->outTail % 8]);
    p->outTail++;
    return 1;
}

void pet_friend_inbox(pet_t* p, const char* msg) {
    if (p && msg) p->friendInbox(msg);
}

int pet_friend_play(pet_t* p, pet_play_t what) {
    if (!p || !p->fr.near || !p->fr.hasLook || p->fr.play != pet::FR_IDLE || !p->friendFree()) return 0;
    if (what == PET_PLAY_HELLO) {
        p->startHello();
        return 1;
    }
    p->askToPlay(what == PET_PLAY_VISIT ? pet::PLAY_VISIT : what == PET_PLAY_INVITE ? pet::PLAY_INVITE
                 : what == PET_PLAY_SWAP ? pet::PLAY_SWAP : pet::PLAY_COPY);
    return 1;
}

void pet_play_fireworks(pet_t* p) {
    if (!p) return;
    if (p->asleep) p->wake("fireworks");  // he wakes first, and the show waits for the wake-up
    p->fwPending = p->t + (p->seq == kWake ? 6.5 : (double)kFwLead + 0.1);
}

void pet_feed_temperature(pet_t* p, float celsius) {
    if (!p) return;
    p->sn.celsius = celsius;
    p->sn.tempAt = p->t;
}

void pet_get_senses(const pet_t* p, pet_senses_t* out) {
    if (!p || !out) return;
    const auto& S = p->sn;
    std::memset(out, 0, sizeof(*out));
    out->has_sound = p->t - S.soundAt < 0.5f;
    out->has_motion = p->t - S.motionAt < 0.5f;
    out->has_temperature = p->t - S.tempAt < 5.f;
    out->sound_db = S.fast;
    out->room_db = S.room;
    out->loudness = clampf(S.slow / (p->cur[P_SENSE_LOUD] * 1.5f), 0.f, 1.f);
    out->shake = clampf(S.energy * p->cur[P_SENSE_SHAKE] / 1.2f, 0.f, 1.f);
    for (int i = 0; i < 3; i++) out->gravity[i] = S.grav[i];
    out->touching = S.down;
    out->face_down = S.faceDownT > 0.f;
    out->upside_down = S.upsideT > 0.f;
    out->temperature = S.tempInit ? S.tempNow : S.celsius;
}

void pet_debug_age(pet_t* p, double seconds) {
    if (p && seconds > 0.0) p->t += seconds;
}

void pet_debug_toss(pet_t* p, float height_m, float spins, int dropped) {
    if (!p) return;
    const float h = clampf(height_m, 0.01f, 3.f);
    p->sn.simAt = p->t;
    p->sn.simPush = dropped ? 0.f : 0.12f;
    p->sn.simFly = dropped ? std::sqrt(2.f * h / 9.81f) : std::sqrt(8.f * h / 9.81f);  // a throw goes up and back down: twice a drop's time
    p->sn.simSpin = spins * 360.f / std::max(p->sn.simFly, 0.05f);
    p->sn.simImpact = clampf(1.4f + (dropped ? 6.f : 2.5f) * h, 1.4f, 4.f);  // (the IMU tops out at 4 g)
}

int pet_debug_eye_bounds(const pet_t* p, int e, float body[4], float pupil[4]) {
    if (!p || e < 0 || e > 1) return 0;
    const auto& E = p->eye[e];
    auto bounds = [](const V2* pts, int n, float* o) {
        o[0] = o[1] = 1e9f;
        o[2] = o[3] = -1e9f;
        for (int i = 0; i < n; i++) {
            o[0] = std::min(o[0], pts[i].x);
            o[1] = std::min(o[1], pts[i].y);
            o[2] = std::max(o[2], pts[i].x);
            o[3] = std::max(o[3], pts[i].y);
        }
    };
    if (body) bounds(E.body, N_BODY, body);
    if (pupil) bounds(E.pupil, E.nPupil, pupil);
    return 1;
}

int pet_idle_anim_count(void) { return kBitCount; }
const char* pet_idle_anim_name(int i) { return (i >= 0 && i < kBitCount) ? kBits[i].name : ""; }

void pet_play_idle_anim(pet_t* p, int i) {
    if (!p || p->asleep || i >= kBitCount) return;
    if (i < 0) {  // i < 0: a random one, never the same as last time
        i = (int)(p->rng.f01() * (kBitCount - 1));
        if (i >= p->lastBit && p->lastBit >= 0) i++;
        i = std::min(i, kBitCount - 1);
    }
    p->temp = -1;
    p->playBit(i, false);
}

int pet_idle_mood_count(void) { return IM_COUNT; }
const char* pet_idle_mood_name(int m) { return m >= 0 && m < IM_COUNT ? kIdleMoodNames[m] : ""; }
void pet_set_idle_mood(pet_t* p, int m) {
    if (!p) return;
    p->imoodForced = m >= 0 && m < IM_COUNT ? m : -1;
    if (p->imoodForced >= 0) p->setIdleMood(m, true);
}

const char* pet_expr_name(int e) { return (e >= 0 && e < PET_EXPR_COUNT) ? gExpr[e].name : ""; }
const char* pet_event_name(int e) { return (e >= 0 && e < PET_EVENT_COUNT) ? kEventNames[e] : ""; }

int pet_param_count(void) { return P_COUNT; }

const pet_param_info_t* pet_param_info(int i) { return (i >= 0 && i < P_COUNT) ? &kParams[i] : nullptr; }

int pet_param_find(const char* key) {
    if (!key) return -1;
    for (int i = 0; i < P_COUNT; i++)
        if (std::strcmp(kParams[i].key, key) == 0) return i;
    return -1;
}

float pet_param_get(const pet_t* p, int i) { return (p && i >= 0 && i < P_COUNT) ? p->val[i] : 0.f; }

void pet_param_set(pet_t* p, int i, float v) {
    if (!p || i < 0 || i >= P_COUNT) return;
    const pet_param_info_t& info = kParams[i];
    if (info.type == PET_PARAM_FLOAT || info.type == PET_PARAM_ENUM) v = clampf(v, info.min, info.max);
    if (info.type == PET_PARAM_BOOL) v = v > 0.5f ? 1.f : 0.f;
    if (info.type == PET_PARAM_ENUM) v = std::round(v);
    p->val[i] = p->cur[i] = v;
    p->fullDirty = true;
}

void pet_params_reset(pet_t* p) {
    if (!p) return;
    for (int i = 0; i < P_COUNT; i++) p->val[i] = p->cur[i] = kParams[i].def;
    p->morphing = false;
    p->fullDirty = true;
}

void pet_params_transition(pet_t* p, const float* values, float seconds) {
    if (!p || !values) return;
    bool discrete = false;
    for (int i = 0; i < P_COUNT; i++) {
        p->val[i] = values[i];
        const pet_param_type_t ty = kParams[i].type;
        if ((ty == PET_PARAM_BOOL || ty == PET_PARAM_ENUM) && p->val[i] != p->cur[i]) discrete = true;
    }
    p->fullDirty = true;
    if (seconds <= 0.f) {
        std::memcpy(p->cur, p->val, sizeof(p->cur));
        p->morphing = false;
        return;
    }
    p->morphing = true;
    p->morphRate = 4.6f / seconds;
    if (discrete) {
        p->startBlink(0.3f);
        p->morphBlinkAt = p->t;
    } else {
        p->morphBlinkAt = -10.f;
    }
}

static void custUnfreeze(pet_t* p) {  // (a paused animation let go of: it ends, and he goes on)
    if (!p->custFrozen) return;
    p->custFrozen = false;
    if (p->customPlaying()) p->endSeq();
    p->custPending = -1;
}
int pet_custom_load(pet_t* p, const uint8_t* bytes, size_t len) { custUnfreeze(p); return p->customLoad(bytes, len) ? 1 : 0; }
int pet_custom_play(pet_t* p, int clip) { return pet_custom_play_from(p, clip, 0.f); }
int pet_custom_play_from(pet_t* p, int clip, float from) {
    const bool held = p->custHoldOn || p->custFrozen;  // (from a pose being worked on: it's already showing; no blend)
    custUnfreeze(p);
    p->custHoldOn = false;
    if (!p->customPlay(clip)) return 0;
    p->custSnapIn = held;
    if (from > 0.f) {  // (part-way in: from there, its actions before that left out)
        p->seqStart = p->t - from;
        while (p->seqI < p->seqN - 1 && p->seq[p->seqI].at < from) p->seqI++;
    }
    p->customStep();  // (its pose and strength now, not a frame late: the first frame would show his own look)
    return 1;
}
int pet_custom_seek(pet_t* p, int clip, float at) {
    custUnfreeze(p);
    p->custHoldOn = false;
    at = std::max(0.f, at);
    const float from = std::max(0.f, at - 3.f);  // (his actions take at most a few seconds: played from a little before)
    if (!pet_custom_play_from(p, clip, from)) return 0;
    p->custSeeking = true;
    for (float s = from; s < at - 1e-4f; s += 1.f / 60.f) p->update(std::min(1.f / 60.f, at - s));
    p->custSeeking = false;
    p->custFrozen = true;
    return 1;
}
void pet_custom_stop(pet_t* p) {
    custUnfreeze(p);
    if (p->customPlaying()) p->endSeq();
    p->custPending = -1;
}
int pet_custom_playing(pet_t* p) { return p->customPlaying() ? p->custClip : -1; }
void pet_custom_hold(pet_t* p, const float* pose) {
    custUnfreeze(p);
    if (p->custHoldOn && !pose) p->blinkStart = -10.0, p->nextBlink = p->t + 1.5;  // (back to life)
    p->custHoldOn = pose != nullptr;
    if (pose)
        for (int e = 0; e < 2; e++)
            for (int c = 0; c < POSE_N; c++) p->custHold[e][c] = pose[e * POSE_N + c];
}
int pet_custom_trigger(pet_t* p, int trigger, int detail) {
    if (trigger < 0 || trigger >= dp::TRIG_COUNT) return 0;
    return p->customTrigger(trigger, detail) || p->custPending >= 0 ? 1 : 0;
}
int pet_story_count(void) { return kStoryBase + kStoryCount; }
static const SeqKey* storyKeys(int id, int* n) {
    if (id >= 0 && id < kBitCount) return *n = kBits[id].n, kBits[id].keys;
    if (id >= kStoryBase && id < kStoryBase + kStoryCount) return *n = kStories[id - kStoryBase].n, kStories[id - kStoryBase].keys;
    return *n = 0, nullptr;
}
const char* pet_story_name(int id) {
    static char buf[64];
    if (id >= 0 && id < kBitCount) std::snprintf(buf, sizeof(buf), "Idle|%s", kBits[id].name);
    else if (id >= kStoryBase && id < kStoryBase + kStoryCount)
        std::snprintf(buf, sizeof(buf), "%s|%s", kStories[id - kStoryBase].group, kStories[id - kStoryBase].name);
    else return nullptr;
    return buf;
}
int pet_story_keys(int id, float* out, int max) {
    int n = 0;
    const SeqKey* k = storyKeys(id, &n);
    for (int i = 0; i < n && i < max; i++) {
        float* o = out + 7 * i;
        o[0] = k[i].at, o[1] = (float)k[i].expr, o[2] = k[i].speed, o[3] = (float)k[i].act, o[4] = k[i].a, o[5] = k[i].b, o[6] = k[i].c;
    }
    return n;
}
int pet_face_total(void) { return XP_TOTAL; }
const char* pet_face_name(int face) { return face >= 0 && face < XP_TOTAL ? gExpr[face].name : ""; }
void pet_face_pose(int face, float* out) {
    if (face < 0 || face >= XP_TOTAL) face = PET_EXPR_NEUTRAL;
    const Expr& e = face < PET_EXPR_COUNT ? pet::faceBackup()[face] : gExpr[face];
    for (int c = 0; c < POSE_N; c++) out[c] = e.l[c], out[POSE_N + c] = e.r[c];
}

}  // extern "C"

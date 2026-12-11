#pragma once
// A "Hex pack": poses, animations, idles and reactions made in the customiser's Animate studio, loaded at run
// time by the same engine in the app's preview and on the board (so what you see there is what he does).
//
// The bytes (little-endian; the app writes them: customiser/src/animate/format.js):
//   "HXP" u8 version | u32 size of the rest | u32 FNV-1a of the rest | sections...
//   section: u8 tag | u32 length | data   (unknown tags are skipped, so newer packs still load)
//   1 poses    u16 n, each: name | u8 nv | nv x { u8 ch, u8 eye (0 both, 1 screen-right, 2 screen-left), f32 v }
//              (channels not given keep the neutral face's value)
//   2 faces    u8 n, each: u8 face (pet_expr_t) | u8 flags (1: only this version, no variants) | u16 pose
//   3 clips    u16 n, each: name | f32 length | u8 flags (1 loop, 2 soft: his springs smooth it) |
//              u16 nk x { f32 t, u16 pose, u8 ease, f32 x1, y1, x2, y2 } (ease: to the next key) |
//              u16 ne x { f32 t, u8 act, f32 a, b, c } (one-shot actions, as the story keys' ACT_*) |
//              u16 ntr x { u8 ch, u8 eye, u16 nk x { f32 t, f32 v, u8 ease, f32 x1, y1, x2, y2 } }
//   4 idles    u8 nb, nb x f32 (each built-in idle's how-often: 0 off, 1 as he is) |
//              u16 n x { u16 clip, f32 weight, u16 moods (0: any), u8 flags (1: may do it while you're there) }
//   5 rules    u16 n x { u8 trigger, i16 detail (-1 any), u8 action (0 play clip, 1 show face), u16 target,
//              u8 mode (0 instead of his own, 1 as well), u8 chance %, u16 cooldown s, u8 when (1 awake, 2 asleep),
//              u16 from, u16 to (minutes of the day; equal: any time) }
//   6 redos    u16 n x { u16 story, u16 clip }: one of his own animations, redone (ids: pet_story_count)
//   name: u8 length + bytes (at most 23 kept)
// Bad or truncated packs are refused whole; values are clamped to what the engine accepts.

#include <stddef.h>
#include <stdint.h>

namespace dp {

enum { CUSTOM_POSE_CH = 24 };  // the engine's pose channels (PoseCh)

enum CustomEase : uint8_t { EASE_LINEAR, EASE_STEP, EASE_BEZIER, EASE_SPRING };

enum CustomTrigger : uint8_t {
    TRIG_POKE, TRIG_DOUBLE_TAP, TRIG_STROKE, TRIG_SHAKE, TRIG_FLICK, TRIG_LOUD, TRIG_COLD, TRIG_BUTTON,
    TRIG_WAKE, TRIG_SLEEP, TRIG_MUSIC, TRIG_VOICE, TRIG_ALARM, TRIG_PLUGGED, TRIG_TIME, TRIG_FRIEND,
    TRIG_COUNT
};

struct CustomPose {
    char name[24];
    float v[2][CUSTOM_POSE_CH];  // [0] its left (l), [1] its right (r), as the engine's Expr
};
struct CustomKey {
    float t;
    uint16_t pose;
    uint8_t ease;
    float x1, y1, x2, y2;
};
struct CustomTrackKey {
    float t, v;
    uint8_t ease;
    float x1, y1, x2, y2;
};
struct CustomTrack {
    uint8_t ch, eye;
    uint16_t n;
    const CustomTrackKey* keys;
};
struct CustomEvent {
    float t;
    uint8_t act;
    float a, b, c;
};
struct CustomClip {
    char name[24];
    float length;
    uint8_t flags;
    uint16_t nKeys, nEvents, nTracks;
    const CustomKey* keys;
    const CustomEvent* events;
    const CustomTrack* tracks;
};
struct CustomFace {
    uint8_t face, flags;
    uint16_t pose;
};
struct CustomIdle {
    uint16_t clip;
    float weight;
    uint16_t moods;
    uint8_t flags;
};
struct CustomRedo {
    uint16_t story, clip;
};
struct CustomRule {
    uint8_t trigger;
    int16_t detail;
    uint8_t action;
    uint16_t target;
    uint8_t mode, chance;
    uint16_t cooldown;
    uint8_t when;
    uint16_t from, to;
};

// A loaded pack: everything in one allocation (freed with customFree).
struct CustomPack {
    uint16_t nPoses, nClips, nIdles, nRules, nRedos;
    CustomRedo* redos;
    uint8_t nFaces, nBuiltinIdle;
    CustomPose* poses;
    CustomClip* clips;
    CustomFace* faces;
    float builtinIdle[64];
    CustomIdle* idles;
    CustomRule* rules;
    void* mem;
};

// Parses a pack; `neutral` gives the value of each channel not set ([0] left, [1] right). Null if it's bad.
CustomPack* customParse(const uint8_t* bytes, size_t len, const float neutral[2][CUSTOM_POSE_CH]);
void customFree(CustomPack* pack);
uint32_t customHash(const uint8_t* bytes, size_t len);  // FNV-1a
float customEase(uint8_t ease, float x1, float y1, float x2, float y2, float u);  // 0..1 -> 0..1 (may overshoot)
// The value of a clip's channel at time t (pose keys, then any track for it): false if the clip doesn't drive it.
void customClipPose(const CustomPack* pack, const CustomClip* clip, float t, float out[2][CUSTOM_POSE_CH]);
// The two ends (per eye) a channel is travelling between at time t: where the pose (or that channel's own track)
// comes from and goes to. lo/hi = the smaller and larger. Used to keep in-between shapes to what the ends show.
void customClipEnds(const CustomPack* pack, const CustomClip* clip, float t, int ch, float lo[2], float hi[2]);

}  // namespace dp

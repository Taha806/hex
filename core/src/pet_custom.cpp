// Hex packs: parsing (twice over the same bytes: first to size one allocation, then to fill it) and evaluating
// a clip's pose at a time. The format is described in pet_custom.h.

#include "pet_custom.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace dp {

namespace {

constexpr int kVersion = 1;
constexpr int kMaxPoses = 512, kMaxClips = 256, kMaxKeys = 512, kMaxRules = 256;

struct Rd {
    const uint8_t* p;
    size_t n = 0, size;
    bool ok = true;
    bool need(size_t k) {
        if (!ok || n + k > size) return ok = false;
        return true;
    }
    uint8_t u8() { return need(1) ? p[n++] : 0; }
    uint16_t u16() {
        if (!need(2)) return 0;
        uint16_t v = (uint16_t)(p[n] | p[n + 1] << 8);
        n += 2;
        return v;
    }
    uint32_t u32() {
        if (!need(4)) return 0;
        uint32_t v = (uint32_t)p[n] | (uint32_t)p[n + 1] << 8 | (uint32_t)p[n + 2] << 16 | (uint32_t)p[n + 3] << 24;
        n += 4;
        return v;
    }
    float f32() {
        uint32_t u = u32();
        float f;
        std::memcpy(&f, &u, 4);
        return std::isfinite(f) ? f : 0.f;
    }
    void name(char out[24]) {
        const int len = u8();
        if (!need((size_t)len)) return;
        if (out) {
            const int k = len < 23 ? len : 23;
            std::memcpy(out, p + n, (size_t)k);
            out[k] = 0;
        }
        n += (size_t)len;
    }
};

float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// The range each pose channel may take (generous: the engine's faces stay well inside these).
void clampPose(float v[2][CUSTOM_POSE_CH]) {
    static const float lo[CUSTOM_POSE_CH] = {0, -1.5f, -1, 0, -1.5f, -1, 0.05f, 0.05f, 0, -1, -1.5f, -1.5f,
                                             0, -60, -60, -1.5f, -1.5f, 0.5f, 0, 0, 0, 0, -0.6f, 0};
    static const float hi[CUSTOM_POSE_CH] = {1, 1.5f, 1, 1, 1.5f, 1, 2.5f, 2.5f, 3, 1, 1.5f, 1.5f,
                                             1, 60, 60, 1.5f, 1.5f, 1.6f, 1, 1, 1, 1, 0.6f, 1};
    for (int e = 0; e < 2; e++)
        for (int c = 0; c < CUSTOM_POSE_CH; c++) v[e][c] = clampf(v[e][c], lo[c], hi[c]);
}

struct Arena {
    char* base;  // null while sizing
    size_t used = 0;
    template <class T>
    T* take(size_t count) {
        used = (used + 7) & ~(size_t)7;
        T* out = base ? reinterpret_cast<T*>(base + used) : nullptr;
        used += sizeof(T) * count;
        return out;
    }
};

bool parse(Rd& r, CustomPack& pk, Arena& a, const float neutral[2][CUSTOM_POSE_CH]) {
    const bool fill = a.base != nullptr;
    while (r.ok && r.n < r.size) {
        const uint8_t tag = r.u8();
        const uint32_t len = r.u32();
        if (!r.need(len)) return false;
        Rd s{r.p + r.n, 0, len};
        r.n += len;
        switch (tag) {
            case 1: {  // poses
                const uint16_t n = s.u16();
                if (n > kMaxPoses) return false;
                CustomPose* poses = a.take<CustomPose>(n);
                for (int i = 0; i < n && s.ok; i++) {
                    CustomPose tmp;
                    CustomPose& P = fill ? poses[i] : tmp;
                    std::memset(P.name, 0, sizeof(P.name));
                    std::memcpy(P.v, neutral, sizeof(P.v));
                    s.name(P.name);
                    const int nv = s.u8();
                    for (int k = 0; k < nv && s.ok; k++) {
                        const int ch = s.u8(), eye = s.u8();
                        const float v = s.f32();
                        if (ch >= CUSTOM_POSE_CH) continue;
                        if (eye != 1) P.v[0][ch] = v;  // (its left)
                        if (eye != 2) P.v[1][ch] = v;  // (its right)
                    }
                    clampPose(P.v);
                }
                pk.nPoses = n, pk.poses = poses;
                break;
            }
            case 2: {  // built-in faces, redone
                const uint8_t n = s.u8();
                CustomFace* faces = a.take<CustomFace>(n);
                for (int i = 0; i < n && s.ok; i++) {
                    CustomFace f{s.u8(), s.u8(), s.u16()};
                    if (fill) faces[i] = f;
                }
                pk.nFaces = n, pk.faces = faces;
                break;
            }
            case 3: {  // clips
                const uint16_t n = s.u16();
                if (n > kMaxClips) return false;
                CustomClip* clips = a.take<CustomClip>(n);
                for (int i = 0; i < n && s.ok; i++) {
                    CustomClip tmp;
                    CustomClip& C = fill ? clips[i] : tmp;
                    std::memset(C.name, 0, sizeof(C.name));
                    s.name(C.name);
                    C.length = clampf(s.f32(), 0.05f, 600.f);
                    C.flags = s.u8();
                    C.nKeys = s.u16();
                    if (C.nKeys > kMaxKeys) return false;
                    CustomKey* keys = a.take<CustomKey>(C.nKeys);
                    for (int k = 0; k < C.nKeys && s.ok; k++) {
                        CustomKey K;
                        K.t = clampf(s.f32(), 0.f, C.length);
                        K.pose = s.u16();
                        K.ease = s.u8();
                        K.x1 = clampf(s.f32(), 0.f, 1.f), K.y1 = clampf(s.f32(), -2.f, 3.f);
                        K.x2 = clampf(s.f32(), 0.f, 1.f), K.y2 = clampf(s.f32(), -2.f, 3.f);
                        if (fill) keys[k] = K;
                    }
                    C.keys = keys;
                    C.nEvents = s.u16();
                    if (C.nEvents > kMaxKeys) return false;
                    CustomEvent* evs = a.take<CustomEvent>(C.nEvents);
                    for (int k = 0; k < C.nEvents && s.ok; k++) {
                        CustomEvent E;
                        E.t = clampf(s.f32(), 0.f, C.length);
                        E.act = s.u8();
                        E.a = s.f32(), E.b = s.f32(), E.c = s.f32();
                        if (fill) evs[k] = E;
                    }
                    C.events = evs;
                    C.nTracks = s.u16();
                    if (C.nTracks > 2 * CUSTOM_POSE_CH) return false;
                    CustomTrack* trs = a.take<CustomTrack>(C.nTracks);
                    for (int k = 0; k < C.nTracks && s.ok; k++) {
                        CustomTrack T;
                        T.ch = s.u8(), T.eye = s.u8(), T.n = s.u16();
                        if (T.n > kMaxKeys) return false;
                        CustomTrackKey* tk = a.take<CustomTrackKey>(T.n);
                        for (int j = 0; j < T.n && s.ok; j++) {
                            CustomTrackKey K;
                            K.t = clampf(s.f32(), 0.f, C.length);
                            K.v = clampf(s.f32(), -60.f, 60.f);
                            K.ease = s.u8();
                            K.x1 = clampf(s.f32(), 0.f, 1.f), K.y1 = clampf(s.f32(), -2.f, 3.f);
                            K.x2 = clampf(s.f32(), 0.f, 1.f), K.y2 = clampf(s.f32(), -2.f, 3.f);
                            if (fill) tk[j] = K;
                        }
                        T.keys = tk;
                        if (fill) trs[k] = T;
                    }
                    C.tracks = trs;
                }
                pk.nClips = n, pk.clips = clips;
                break;
            }
            case 4: {  // idles
                const uint8_t nb = s.u8();
                for (int i = 0; i < nb && s.ok; i++) {
                    const float w = clampf(s.f32(), 0.f, 10.f);
                    if (fill && i < 64) pk.builtinIdle[i] = w;
                }
                pk.nBuiltinIdle = nb < 64 ? nb : 64;
                const uint16_t n = s.u16();
                if (n > kMaxClips) return false;
                CustomIdle* idles = a.take<CustomIdle>(n);
                for (int i = 0; i < n && s.ok; i++) {
                    CustomIdle I;
                    I.clip = s.u16();
                    I.weight = clampf(s.f32(), 0.f, 10.f);
                    I.moods = s.u16();
                    I.flags = s.u8();
                    if (fill) idles[i] = I;
                }
                pk.nIdles = n, pk.idles = idles;
                break;
            }
            case 5: {  // rules
                const uint16_t n = s.u16();
                if (n > kMaxRules) return false;
                CustomRule* rules = a.take<CustomRule>(n);
                for (int i = 0; i < n && s.ok; i++) {
                    CustomRule R;
                    R.trigger = s.u8();
                    R.detail = (int16_t)s.u16();
                    R.action = s.u8();
                    R.target = s.u16();
                    R.mode = s.u8();
                    R.chance = s.u8();
                    if (R.chance > 100) R.chance = 100;
                    R.cooldown = s.u16();
                    R.when = s.u8();
                    R.from = s.u16() % 1440;
                    R.to = s.u16() % 1440;
                    if (fill) rules[i] = R;
                }
                pk.nRules = n, pk.rules = rules;
                break;
            }
            case 6: {  // his own animations, redone
                const uint16_t n = s.u16();
                if (n > kMaxClips) return false;
                CustomRedo* redos = a.take<CustomRedo>(n);
                for (int i = 0; i < n && s.ok; i++) {
                    CustomRedo R{s.u16(), s.u16()};
                    if (fill) redos[i] = R;
                }
                pk.nRedos = n, pk.redos = redos;
                break;
            }
            default: break;  // (from a newer app)
        }
        if (!s.ok) return false;
    }
    return r.ok;
}

// Every index points at something that exists.
bool valid(const CustomPack& pk) {
    for (int i = 0; i < pk.nFaces; i++)
        if (pk.faces[i].pose >= pk.nPoses) return false;
    for (int i = 0; i < pk.nClips; i++)
        for (int k = 0; k < pk.clips[i].nKeys; k++)
            if (pk.clips[i].keys[k].pose >= pk.nPoses) return false;
    for (int i = 0; i < pk.nIdles; i++)
        if (pk.idles[i].clip >= pk.nClips) return false;
    for (int i = 0; i < pk.nRedos; i++)
        if (pk.redos[i].clip >= pk.nClips) return false;
    for (int i = 0; i < pk.nRules; i++) {
        const CustomRule& R = pk.rules[i];
        if (R.trigger >= TRIG_COUNT) return false;
        if (R.action == 0 && R.target >= pk.nClips) return false;
        if (R.action == 1 && R.target >= 32) return false;
        if (R.action > 1) return false;
    }
    return true;
}

}  // namespace

uint32_t customHash(const uint8_t* d, size_t n) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) h = (h ^ d[i]) * 16777619u;
    return h;
}

CustomPack* customParse(const uint8_t* bytes, size_t len, const float neutral[2][CUSTOM_POSE_CH]) {
    if (!bytes || len < 12 || std::memcmp(bytes, "HXP", 3) != 0 || bytes[3] < 1 || bytes[3] > kVersion) return nullptr;
    Rd h{bytes, 4, len};
    const uint32_t size = h.u32(), hash = h.u32();
    if (size != len - 12 || customHash(bytes + 12, size) != hash) return nullptr;
    // pass 1: how much room
    CustomPack sizing{};
    Arena dry{nullptr};
    Rd r1{bytes + 12, 0, size};
    if (!parse(r1, sizing, dry, neutral)) return nullptr;
    // pass 2: fill it in
    char* mem = (char*)std::calloc(1, dry.used + 8);
    if (!mem) return nullptr;
    CustomPack* pk = (CustomPack*)std::calloc(1, sizeof(CustomPack));
    if (!pk) {
        std::free(mem);
        return nullptr;
    }
    for (float& w : pk->builtinIdle) w = 1.f;
    pk->mem = mem;
    Arena a{mem};
    Rd r2{bytes + 12, 0, size};
    if (!parse(r2, *pk, a, neutral) || !valid(*pk)) {
        customFree(pk);
        return nullptr;
    }
    return pk;
}

void customFree(CustomPack* pk) {
    if (!pk) return;
    std::free(pk->mem);
    std::free(pk);
}

float customEase(uint8_t ease, float x1, float y1, float x2, float y2, float u) {
    u = clampf(u, 0.f, 1.f);
    switch (ease) {
        case EASE_STEP: return u < 1.f ? 0.f : 1.f;
        case EASE_BEZIER: {
            // a CSS-style cubic Bézier from (0,0) to (1,1): find s with x(s) = u, then y(s)
            auto bz = [](float a, float b, float s) { const float m = 1.f - s; return 3.f * m * m * s * a + 3.f * m * s * s * b + s * s * s; };
            float lo = 0.f, hi = 1.f, s = u;
            for (int i = 0; i < 24; i++) {
                s = 0.5f * (lo + hi);
                if (bz(x1, x2, s) < u) lo = s;
                else hi = s;
            }
            return bz(y1, y2, s);
        }
        case EASE_SPRING: {  // a spring let go from rest: it gathers speed, overshoots a little (~8%) and settles
            // (from rest, not already moving: one that set off at full speed jumped most of the way in a frame)
            const float k = 1.f - std::exp(-6.f * u) * (std::cos(7.5f * u) + 0.8f * std::sin(7.5f * u));
            return u >= 1.f ? 1.f : k;
        }
        default: return u;
    }
}

void customClipPose(const CustomPack* pk, const CustomClip* C, float t, float out[2][CUSTOM_POSE_CH]) {
    if (C->nKeys) {
        int i = 0;
        while (i + 1 < C->nKeys && C->keys[i + 1].t <= t) i++;
        const CustomKey& A = C->keys[i];
        const CustomPose& PA = pk->poses[A.pose];
        if (i + 1 >= C->nKeys || t <= A.t) {
            std::memcpy(out, PA.v, sizeof(PA.v));
        } else {
            const CustomKey& B = C->keys[i + 1];
            const CustomPose& PB = pk->poses[B.pose];
            const float span = B.t - A.t;
            const float u = customEase(A.ease, A.x1, A.y1, A.x2, A.y2, span > 1e-4f ? (t - A.t) / span : 1.f);
            for (int e = 0; e < 2; e++)
                for (int c = 0; c < CUSTOM_POSE_CH; c++) out[e][c] = PA.v[e][c] + (PB.v[e][c] - PA.v[e][c]) * u;
        }
    }
    for (int k = 0; k < C->nTracks; k++) {
        const CustomTrack& T = C->tracks[k];
        if (!T.n || T.ch >= CUSTOM_POSE_CH) continue;
        int i = 0;
        while (i + 1 < T.n && T.keys[i + 1].t <= t) i++;
        const CustomTrackKey& A = T.keys[i];
        float v = A.v;
        if (i + 1 < T.n && t > A.t) {
            const CustomTrackKey& B = T.keys[i + 1];
            const float span = B.t - A.t;
            v = A.v + (B.v - A.v) * customEase(A.ease, A.x1, A.y1, A.x2, A.y2, span > 1e-4f ? (t - A.t) / span : 1.f);
        }
        if (T.eye != 1) out[0][T.ch] = v;
        if (T.eye != 2) out[1][T.ch] = v;
    }
}

void customClipEnds(const CustomPack* pk, const CustomClip* C, float t, int ch, float lo[2], float hi[2]) {
    float a[2] = {0.f, 0.f}, b[2] = {0.f, 0.f};
    if (C->nKeys) {
        int i = 0;
        while (i + 1 < C->nKeys && C->keys[i + 1].t <= t) i++;
        const CustomPose& PA = pk->poses[C->keys[i].pose];
        const CustomPose& PB = pk->poses[C->keys[i + 1 < C->nKeys && t > C->keys[i].t ? i + 1 : i].pose];
        for (int e = 0; e < 2; e++) a[e] = PA.v[e][ch], b[e] = PB.v[e][ch];
    }
    for (int k = 0; k < C->nTracks; k++) {
        const CustomTrack& T = C->tracks[k];
        if (!T.n || T.ch != ch) continue;
        int i = 0;
        while (i + 1 < T.n && T.keys[i + 1].t <= t) i++;
        const float va = T.keys[i].v, vb = T.keys[i + 1 < T.n && t > T.keys[i].t ? i + 1 : i].v;
        for (int e = 0; e < 2; e++)
            if (T.eye != (e == 0 ? 1 : 2)) a[e] = va, b[e] = vb;
    }
    for (int e = 0; e < 2; e++) lo[e] = std::min(a[e], b[e]), hi[e] = std::max(a[e], b[e]);
}

}  // namespace dp

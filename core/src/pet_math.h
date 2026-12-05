#pragma once
// The engine's small maths kit: 2D vectors, 2x2 matrices, pixel boxes, a random
// number generator and the second-order springs that nearly every moving thing
// in the pet runs on. Header-only so it inlines on the microcontroller.

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dp {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTau = 2.f * kPi;
constexpr float kDeg = kPi / 180.f;

struct V2 {
    float x = 0, y = 0;
};
inline V2 operator+(V2 a, V2 b) { return {a.x + b.x, a.y + b.y}; }
inline V2 operator-(V2 a, V2 b) { return {a.x - b.x, a.y - b.y}; }
inline V2 operator*(V2 a, float s) { return {a.x * s, a.y * s}; }
inline float dot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }
inline float len(V2 a) { return std::sqrt(dot(a, a)); }

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float smooth01(float e0, float e1, float x) {  // smoothstep: 0 below e0, 1 above e1, an S-curve between
    float t = clampf((x - e0) / (e1 - e0), 0.f, 1.f);
    return t * t * (3.f - 2.f * t);
}
inline V2 clampDisk(V2 p, float r) {  // pulls p back inside a circle of radius r round the origin
    float l = len(p);
    return l > r ? p * (r / l) : p;
}

// [a b; c d], acting on column vectors. The default is the identity.
struct Mat2 {
    float a = 1, b = 0, c = 0, d = 1;
};
inline V2 mul(const Mat2& m, V2 p) { return {m.a * p.x + m.b * p.y, m.c * p.x + m.d * p.y}; }
inline Mat2 mul(const Mat2& m, const Mat2& n) {
    return {m.a * n.a + m.b * n.c, m.a * n.b + m.b * n.d, m.c * n.a + m.d * n.c, m.c * n.b + m.d * n.d};
}
inline Mat2 inverse(const Mat2& m) {  // a singular matrix gives the identity rather than infinities
    float det = m.a * m.d - m.b * m.c;
    if (std::fabs(det) < 1e-12f) return {};
    float id = 1.f / det;
    return {m.d * id, -m.b * id, -m.c * id, m.a * id};
}
// Scale by `along` in unit direction d and by `across` perpendicular to it.
inline Mat2 axisScale(V2 d, float along, float across) {
    float xx = d.x * d.x, yy = d.y * d.y, xy = d.x * d.y;
    return {along * xx + across * yy, (along - across) * xy, (along - across) * xy, along * yy + across * xx};
}

// A rectangle of pixels, x0/y0 inclusive and x1/y1 exclusive.
struct Box {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    bool empty() const { return x1 <= x0 || y1 <= y0; }
};
inline Box intersect(const Box& a, const Box& b) {
    return {std::max(a.x0, b.x0), std::max(a.y0, b.y0), std::min(a.x1, b.x1), std::min(a.y1, b.y1)};
}
inline Box unite(const Box& a, const Box& b) {
    if (a.empty()) return b;
    if (b.empty()) return a;
    return {std::min(a.x0, b.x0), std::min(a.y0, b.y0), std::max(a.x1, b.x1), std::max(a.y1, b.y1)};
}

// xorshift32: tiny, fast and plenty random for animation. The same seed always gives the same
// sequence, which is what makes a pet's looks and temperament reproducible from its seed.
struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed = 1) : s(seed ? seed : 0x9E3779B9u) {}
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    float f01() { return (next() >> 8) * (1.f / 16777216.f); }  // [0, 1), from the top 24 bits
    float range(float a, float b) { return a + (b - a) * f01(); }
    float normal() { return 2.f * (f01() + f01() + f01() - 1.5f); }  // roughly N(0, 1), never beyond +-3
};

// Second-order dynamics, the springs behind the pet's motion. A Spring's y chases its target x
// like a mass on a spring:
//   f     natural frequency in Hz: how quickly it gets there (higher is snappier)
//   zeta  damping: 1 arrives without overshoot, below 1 overshoots and wobbles, above 1 is sluggish
//   r     initial response: 0 eases off the mark, 1 moves at once, above 1 overshoots at the start,
//         below 0 winds up the other way first (anticipation)
// To make something bouncier lower zeta; to make it quicker raise f.
//
// SpringK holds the constants for one f, zeta and r. Work it out once and share it between many
// springs: on a microcontroller the divisions are slow.
struct SpringK {
    float k1 = 0, k2 = 1, k3 = 0;
    SpringK() = default;
    SpringK(float f, float zeta, float r = 0.f) {
        f = std::max(f, 0.01f);
        const float w = kTau * f;
        k1 = zeta / (kPi * f);
        k2 = 1.f / (w * w);
        k3 = r * zeta / w;
    }
};

struct Spring {
    float y = 0, v = 0, xp = 0;
    void reset(float x) {
        y = xp = x;
        v = 0;
    }
    void step(float dt, float x, float f, float zeta, float r = 0.f) { step(dt, x, SpringK(f, zeta, r)); }
    void step(float dt, float x, const SpringK& K) {
        if (dt <= 0.f) return;
        const float k1 = K.k1, k2 = K.k2, k3 = K.k3;
        const float xd = (x - xp) / dt;
        xp = x;
        // k2 raised just enough to stay stable at this dt, so a long frame (or a stiff spring) can't
        // blow up; it only slows a spring that was too fast for the frame rate anyway.
        const float k2s = std::max(k2, std::max(dt * dt * 0.5f + dt * k1 * 0.5f, dt * k1));
        y += dt * v;
        v += dt * (x + k3 * xd - y - k1 * v) / k2s;
    }
};

}  // namespace dp

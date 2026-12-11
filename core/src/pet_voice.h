// Hex's voice: "Warm", a soft synth. Every sound he makes as himself is a few notes of it, all in one key
// (C major pentatonic, around C5 to C6, where a small speaker sings), so they're one family.
//
// A note: two oscillators a few cents apart (warmth), each a sine with a little of its 2nd, 3rd and 4th
// harmonics ("wave"); a low-pass that opens at the start and closes as it fades (a soft pluck of
// brightness); a smooth envelope (a rise, a fall to a sustain, an exponential release); vibrato that eases
// in; a whisper of breath at the start. Then a small room (a few combs and an allpass) on the whole mix.
// Designed by ear (prototyped offline first), and voiced here the same way, cheaply enough for the board:
// table lookups, no sin or exp per sample.
//
// Never words: tunes, not speech. (His purr is felt, not heard: the haptics do it.)

#pragma once

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace hexvoice {

constexpr float kC5 = 523.25f, kD5 = 587.33f, kE5 = 659.26f, kG5 = 783.99f, kA5 = 880.f, kC6 = 1046.5f, kD6 = 1174.66f,
                kE6 = 1318.51f, kG6 = 1567.98f, kG4 = 392.f, kA4 = 440.f;

struct Note {
    float at = 0.f, dur = 0.1f, amp = 1.f;
    int np = 1;
    float pt[4] = {0.f, 0.f, 0.f, 0.f}, pf[4] = {440.f, 440.f, 440.f, 440.f};  // the pitch: (time, Hz) points
    float att = 0.012f, sus = 0.7f, rel = 0.06f, decay = -1.f;                  // (decay < 0: half the note)
    float vibRate = 5.5f, vibDepth = 0.012f, vibDelay = 0.12f;
    float brightA = 7.f, brightB = 2.5f;  // the low-pass, as multiples of the pitch: at the start, settled
    float breath = 0.025f, wave = 0.35f;
    bool tone = true;  // (false: just the breath, a puff of air)

    Note& pitch(float hz) {
        np = 1, pf[0] = hz;
        return *this;
    }
    Note& path(std::initializer_list<float> tf) {  // t0, f0, t1, f1, ...
        np = 0;
        const float* p = tf.begin();
        for (size_t i = 0; i + 1 < tf.size() && np < 4; i += 2, np++) pt[np] = p[i], pf[np] = p[i + 1];
        return *this;
    }
    Note& still() {
        vibDepth = 0.f;
        return *this;
    }
    Note& env(float a, float s, float r) {
        att = a, sus = s, rel = r;
        return *this;
    }
    Note& vib(float r, float d, float del) {
        vibRate = r, vibDepth = d, vibDelay = del;
        return *this;
    }
    Note& bright(float a, float b) {
        brightA = a, brightB = b;
        return *this;
    }
    Note& air(float b) {
        breath = b;
        return *this;
    }
    Note& shape(float w) {
        wave = w;
        return *this;
    }
    float freqAt(float t) const {
        if (np <= 1 || t <= pt[0]) return pf[0];
        for (int i = 1; i < np; i++)
            if (t <= pt[i]) return pf[i - 1] + (pf[i] - pf[i - 1]) * (t - pt[i - 1]) / (pt[i] - pt[i - 1] + 1e-9f);
        return pf[np - 1];
    }
};

inline Note note(float at, float dur, float amp = 1.f) {
    Note n;
    n.at = at, n.dur = dur, n.amp = amp;
    return n;
}

struct Sound {
    static constexpr int kMax = 10;
    Note notes[kMax];
    int n = 0;
    float wet = 0.13f, gain = 1.f, len = 0.f;  // (len: when its last note ends)
    void add(const Note& x) {
        if (n < kMax) notes[n++] = x;
        len = std::fmax(len, x.at + x.dur);
    }
};

// The oscillator's shape, one cycle: the sine, and its harmonics part (0.5 2nd + 0.25 3rd + 0.12 4th)
constexpr int kTab = 512;
struct Tables {
    float sine[kTab + 1], harm[kTab + 1];
    Tables() {
        for (int i = 0; i <= kTab; i++) {
            const double p = 6.283185307179586 * i / kTab;
            sine[i] = (float)std::sin(p);
            harm[i] = (float)(0.5 * std::sin(2 * p) + 0.25 * std::sin(3 * p) + 0.12 * std::sin(4 * p));
        }
    }
    static float look(const float* tb, float ph) {  // ph in cycles, [0, 1)
        const float x = ph * kTab;
        const int i = (int)x;
        const float f = x - (float)i;
        return tb[i] + (tb[i + 1] - tb[i]) * f;
    }
};

// One playing note's state
struct NoteVoice {
    const Note* n = nullptr;
    float t = 0.f, amp = 1.f, wet = 0.f;
    float ph1 = 0.f, ph2 = 0.f, vph = 0.f, lp = 0.f, nlp = 0.f;
    float bright = 1.f, dec = 1.f, rel = 1.f, puff = 1.f;
    float decK = 1.f, relK = 1.f, relAt = 0.f;  // (its envelope's per-sample factors, set on its first sample)
};

// The small room: three combs into an allpass, softened (sized for up to 48 kHz)
struct Room {
    static constexpr int kC0 = 1440, kC1 = 1800, kC2 = 1984, kA = 256;  // (29.7, 37.1, 41.1 ms and 5 ms at 48 kHz)
    float c0[kC0] = {}, c1[kC1] = {}, c2[kC2] = {}, ap[kA] = {};
    int d0 = 1, d1 = 1, d2 = 1, da = 1, i0 = 0, i1 = 0, i2 = 0, ia = 0, rate = 0;
    float lp = 0.f, lpA = 0.5f;
    void setRate(int r) {
        if (r == rate) return;
        rate = r;
        d0 = std::max(1, std::min(kC0, (int)(0.0297f * r)));
        d1 = std::max(1, std::min(kC1, (int)(0.0371f * r)));
        d2 = std::max(1, std::min(kC2, (int)(0.0411f * r)));
        da = std::max(1, std::min(kA, (int)(0.005f * r)));
        lpA = 1.f - std::exp(-6.2831853f * 3500.f / (float)r);
        clear();
    }
    void clear() {
        for (float& v : c0) v = 0.f;
        for (float& v : c1) v = 0.f;
        for (float& v : c2) v = 0.f;
        for (float& v : ap) v = 0.f;
        lp = 0.f;
    }
    float step(float x) {
        const float y0 = c0[i0], y1 = c1[i1], y2 = c2[i2];
        c0[i0] = x + 0.72f * y0, c1[i1] = x + 0.70f * y1, c2[i2] = x + 0.68f * y2;
        i0 = i0 + 1 == d0 ? 0 : i0 + 1, i1 = i1 + 1 == d1 ? 0 : i1 + 1, i2 = i2 + 1 == d2 ? 0 : i2 + 1;
        const float s = y0 + y1 + y2;
        const float a = ap[ia], o = -0.6f * s + a;
        ap[ia] = s + 0.6f * o;
        ia = ia + 1 == da ? 0 : ia + 1;
        lp += lpA * (o - lp);
        return lp * (1.f / 3.f);
    }
};

}  // namespace hexvoice

// The engine's two bits of microphone processing that run on the host's audio
// thread rather than in pet_update(): where a sound came from, and the level
// and onset of each 10 ms block. Neither touches the pet, so they're safe to
// call from anywhere, and neither allocates.
//
// Which side a sound came from, from two microphones: it reaches the nearer mic
// a fraction of a millisecond before the other. Cross-correlating the two (after
// whitening them a little, so low hum doesn't smear the peak) finds that delay,
// to a fraction of a sample. With no buffers it fits in the board's small mic
// task (a 4 KB stack) at a few percent of a core at 16 kHz.

#include <algorithm>
#include <cmath>

#include "pet.h"

int pet_sound_direction(const int16_t* stereo, int frames, int sample_rate, float mic_spacing_m, float* x,
                        float* strength) {
    if (x) *x = 0.f;
    if (strength) *strength = 0.f;
    if (!stereo || frames < 32 || sample_rate <= 0 || mic_spacing_m <= 0.f) return 0;
    constexpr int kMaxLag = 16;  // the most it searches, in samples: 1 ms at 16 kHz, plenty for mics a few cm apart
    const float maxDelay = mic_spacing_m / 343.f * (float)sample_rate;  // in samples, for a sound straight from one side (343 m/s)
    const int lags = std::min(kMaxLag, (int)std::ceil(maxDelay) + 2);
    if (frames <= 2 * lags + 4) return 0;
    // Whitened samples (a first difference that keeps 5% of the lows), worked out as they're needed
    // rather than stored.
    auto L = [&](int i) { return (float)stereo[2 * i] - 0.95f * (float)stereo[2 * i - 2]; };
    auto R = [&](int i) { return (float)stereo[2 * i + 1] - 0.95f * (float)stereo[2 * i - 1]; };
    const int i0 = 1 + lags, i1 = frames - lags;
    float el = 0.f, er = 0.f;
    for (int i = i0; i < i1; i++) {
        const float a = L(i), b = R(i);
        el += a * a;
        er += b * b;
    }
    if (el < 1.f || er < 1.f) return 0;  // silence (or a dead mic): nothing to go on
    const float norm = 1.f / std::sqrt(el * er);
    float cc[2 * kMaxLag + 1];
    int best = 0;
    for (int k = -lags; k <= lags; k++) {
        float s = 0.f;
        for (int i = i0; i < i1; i++) s += L(i) * R(i + k);
        cc[k + lags] = s * norm;
        if (cc[k + lags] > cc[best]) best = k + lags;
    }
    // The peak to a fraction of a sample: the top of the parabola through it and its neighbours.
    float frac = 0.f;
    if (best > 0 && best < 2 * lags) {
        const float a = cc[best - 1], b = cc[best], c = cc[best + 1], d = a - 2.f * b + c;
        if (d < 0.f) frac = std::clamp(0.5f * (a - c) / d, -0.5f, 0.5f);
    }
    const float lag = (float)(best - lags) + frac;  // > 0: the right channel lags, so it came from the left
    if (x) *x = std::clamp(-lag / std::max(maxDelay, 0.5f), -1.f, 1.f);
    if (strength) *strength = std::clamp(cc[best], 0.f, 1.f);  // how alike the two are at that delay
    return 1;
}

// Hearing, block by block: the level, and the onset as the sound's jump in three bands (the bass
// for a kick; the middle for a snare or a voice; the highs for hats or a clap). In mastered music a
// kick hardly moves the overall level, as the bass line is just as loud, but it does jump out of the
// bass band. The beat tracker (pet_beat.h) lives on these onsets.
//
// The filters are one-pole sections, cheap enough to run per sample on the mic task: a DC blocker
// at 20 Hz, two low-passes at 150 Hz for the bass, a 300 Hz to 2 kHz band for the middle, and a
// high-pass at 3 kHz. Move the corners here to change what counts as each band.
int pet_ear_process(pet_ear_t* ear, const float* x, int frames, int sample_rate, float* levels, float* onsets,
                    int max_blocks) {
    if (!ear || !x || frames <= 0 || sample_rate <= 0) return 0;
    const float dt = 1.f / (float)sample_rate, tau = 6.2831853f;
    const float aDc = std::exp(-tau * 20.f * dt);                                             // DC blocker
    const float aLo = 1.f - std::exp(-tau * 150.f * dt);                                      // bass: below ~150 Hz
    const float aM1 = 1.f - std::exp(-tau * 2000.f * dt), aM0 = 1.f - std::exp(-tau * 300.f * dt);  // middle
    const float aHi = std::exp(-tau * 3000.f * dt);                                           // highs: over ~3 kHz
    const int block = std::max(1, sample_rate / 100);  // 10 ms
    float* z = ear->z;  // filter state: 0 1 the DC blocker's in and out, 2 3 bass, 4 5 middle, 6 7 the highs' in and out
    int out = 0;
    for (int i = 0; i < frames; i++) {
        const float v = aDc * (z[1] + x[i] - z[0]);
        z[0] = x[i];
        z[1] = v;
        z[2] += aLo * (v - z[2]);
        z[3] += aLo * (z[2] - z[3]);
        z[4] += aM1 * (v - z[4]);
        z[5] += aM0 * (z[4] - z[5]);
        const float mid = z[4] - z[5];
        z[7] = aHi * (z[7] + v - z[6]);
        z[6] = v;
        ear->energy[0] += v * v;
        ear->energy[1] += z[3] * z[3];
        ear->energy[2] += mid * mid;
        ear->energy[3] += z[7] * z[7];
        if (++ear->n < block) continue;  // a block is done: its energies become dB
        const float k = 1.f / (float)ear->n;
        float flux = 0.f;
        for (int b = 0; b < 3; b++) {
            const float l = 10.f * std::log10(std::max(ear->energy[b + 1] * k, 1e-12f));
            if (!ear->ready) ear->prev[b][0] = ear->prev[b][1] = l;
            // The rise is measured from the lower of the last two blocks, as some onsets take a moment
            // to build, and capped at 15 dB so one huge jump (a song starting) can't drown the rest.
            flux += std::min(std::max(0.f, l - std::min(ear->prev[b][0], ear->prev[b][1])), 15.f);
            ear->prev[b][1] = ear->prev[b][0];
            ear->prev[b][0] = l;
        }
        ear->ready = 1;
        if (out < max_blocks) {
            if (levels) levels[out] = std::max(-120.f, 10.f * std::log10(std::max(ear->energy[0] * k, 1e-12f)));
            if (onsets) onsets[out] = flux / 3.f;
            out++;
        }
        ear->n = 0;
        ear->energy[0] = ear->energy[1] = ear->energy[2] = ear->energy[3] = 0.f;
    }
    return out;
}

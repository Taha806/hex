#pragma once
// Finding the beat in the room's sound, so it can dance. Music has onsets (a kick, a snare) that
// come back at a steady tempo; talking, clapping and clatter don't. The onsets (the sound's jumps
// in level, best measured in three bands: see pet_ear_process) are kept 50 times a second for the
// last 6 s and autocorrelated: a strong, repeating peak at a lag of 0.34-0.88 s (68-176 bpm) is a
// tempo. The phase that lines up the most onsets with it says where the beats fall; from there it
// predicts the next beat, nudged by each new estimate so it stays locked as the song goes on.
// Cheap: ~10k multiply-adds twice a second.
//
// Before it calls anything music it wants two good looks in a row (about a second), and it takes
// five bad ones to stop, so a pause in a song doesn't end the dance. The thresholds that decide
// "music" are in analyze(); raise them if it dances to talking, lower them if it misses quiet songs.

#include <algorithm>
#include <cmath>

namespace dp {

struct BeatTracker {
    static constexpr int kHz = 50, kLen = 300;        // 6 s of 20 ms slots
    static constexpr int kMinLag = 17, kMaxLag = 44;  // the tempos it looks for, in slots: 176 .. 68 bpm
    float on[kLen] = {};  // onset strength per slot (a ring buffer; head is the next to write)
    int head = 0, filled = 0;
    double slotT = 0.0, lastAnalyze = 0.0, nextBeat = 0.0, lastHit = -10.0;  // lastHit: the last clear onset
    double lastT = -1e9;
    float slotMax = 0.f, prev1 = -90.f, prev2 = -90.f, period = 0.5f, conf = 0.f;
    float hitDb = 6.f;  // how big a rise counts as a hit (a kick, a snare), learned from how big they've been
    int good = 0, bad = 0, disagree = 0;  // looks in a row that found music / didn't hear it / heard another tempo
    bool init = false, music = false;

    void reset() { *this = BeatTracker(); }

    // The simple feed, every frame: the level now (dBFS) at time t. Its rises are the onsets.
    void feed(double t, float db) {
        if (!init || t - slotT > 1.0) prev1 = prev2 = db;
        const float rise = std::max(0.f, db - std::min(prev1, prev2));  // from the lower of the last two: some onsets take a moment
        prev2 = prev1;
        prev1 = db;
        feedOnset(t, rise);
    }

    // The better feed, every ~10 ms block: how much the sound just jumped, in dB. pet_ear_process
    // measures it in the bass, the middle and the highs, so a kick under a loud bass line still counts.
    void feedOnset(double t, float onset) {
        if (!init || t - slotT > 1.0) {  // the first time, or after a gap of over a second: start over
            const float p1 = prev1, p2 = prev2;
            reset();
            prev1 = p1, prev2 = p2;
            init = true;
            slotT = lastAnalyze = t;
        }
        if (t <= lastT) t = lastT + 1e-4;  // keep time moving forward, even if two blocks share a timestamp
        lastT = t;
        const float rise = onset;
        slotMax = std::max(slotMax, rise);
        if (rise > hitDb) lastHit = t;
        while (t - slotT >= 1.0 / kHz) {
            on[head] = slotMax;
            head = (head + 1) % kLen;
            filled = std::min(filled + 1, kLen);
            slotMax = 0.f;
            slotT += 1.0 / kHz;
        }
        if (t - lastAnalyze >= 0.5) {
            lastAnalyze = t;
            analyze(t);
        }
    }

    // True once as each predicted beat passes: the dance moves on these.
    bool beat(double t) {
        if (music && t - lastHit > std::max(3.0, 6.0 * period)) {  // the music stopped: no hits for a good few beats
            music = false;
            good = 0;
        }
        if (!music || t < nextBeat) return false;
        while (nextBeat <= t) nextBeat += period;
        return true;
    }

    void analyze(double t) {
        if (filled < 110) return;  // 2.2 s is enough to start on; after that it uses the last 6 s
        const int n = filled, start = (head - n + kLen) % kLen;
        float x[kLen], mean = 0.f;
        for (int i = 0; i < n; i++) mean += on[(start + i) % kLen];
        mean /= (float)n;
        float r0 = 0.f;
        for (int i = 0; i < n; i++) {
            x[i] = on[(start + i) % kLen] - mean;  // oldest first
            r0 += x[i] * x[i];
        }
        if (r0 < 1e-3f || mean < 0.05f) {  // nothing much happening: a quiet bit, or the song's over
            good = 0;
            bad += 2;
            if (bad >= 5) music = false;
            return;
        }
        float r[kMaxLag + 2];
        for (int lag = kMinLag - 1; lag <= kMaxLag + 1; lag++) {
            float s = 0.f;
            for (int i = lag; i < n; i++) s += x[i] * x[i - lag];
            r[lag] = s / r0;
        }
        // The strongest repeat; then the fastest one that fits nearly as well (75%), as that's the same
        // beat or its half (a kick, and a hat between). Whether the beat is really every other one is
        // decided later, by accent.
        int bl = kMinLag;
        for (int lag = kMinLag; lag <= kMaxLag; lag++)
            if (r[lag] > r[bl]) bl = lag;
        while (bl / 2 >= kMinLag) {
            const int h = (bl + 1) / 2;
            const int hb = r[h - 1] > r[h] ? (r[h - 1] > r[h + 1] ? h - 1 : h + 1) : (r[h + 1] > r[h] ? h + 1 : h);
            if (r[hb] < 0.75f * r[bl]) break;
            bl = hb;
        }
        conf = r[bl];
        const bool was = music;
        if (conf < 0.18f) {  // a break or a quiet bit: it keeps dancing a couple of seconds, in case it's back
            good = 0;
            if (++bad >= 5) music = false;
            return;
        }
        float lagF = (float)bl;  // to a fraction of a slot, by the parabola through the peak
        {
            const float a = r[bl - 1], b = r[bl], c = r[bl + 1], d = a - 2.f * b + c;
            if (d < 0.f) lagF += std::clamp(0.5f * (a - c) / d, -0.5f, 0.5f);
        }
        // Where the beats fall: the comb (one tooth a period, back from now, at the exact fractional
        // period so it doesn't drift) that catches the most onset.
        auto comb = [&](float per, float ph) {  // each tooth takes the best of its slot and the slots either side
            float s = 0.f;
            for (int k = 0;; k++) {
                const int i = n - 1 - (int)std::lround(ph + (float)k * per);
                if (i < 0) break;
                s += std::max(x[i], std::max(i > 0 ? x[i - 1] : x[i], i + 1 < n ? x[i + 1] : x[i]));
            }
            return s;
        };
        auto bestPhase = [&](float per, float& ph, float& sc) {
            ph = 0.f;
            sc = -1e9f;
            for (int p0 = 0; p0 < (int)std::ceil(per); p0++) {
                const float c = comb(per, (float)p0);
                if (c > sc) sc = c, ph = (float)p0;
            }
        };
        {  // the exact period: whichever, within 0.8 of a slot of the autocorrelation's, lines its teeth up best with the hits
            float bestLag = lagF, bestSc = -1e9f;
            for (float l = lagF - 0.8f; l <= lagF + 0.8f; l += 0.1f) {
                float ph, sc;
                bestPhase(l, ph, sc);
                if (sc > bestSc) bestSc = sc, bestLag = l;
            }
            lagF = bestLag;
        }
        float bestPh, bestS;
        bestPhase(lagF, bestPh, bestS);
        // Is every other one clearly bigger (a kick, with a hat between)? Then that's the beat, at twice the period.
        if (2.f * lagF <= (float)kMaxLag + 6.f) {
            const float a = comb(2.f * lagF, bestPh), b = comb(2.f * lagF, bestPh + lagF);
            if (std::max(a, b) > 1.6f * std::min(a, b) && std::max(a, b) > 0.f) {
                if (b > a) bestPh += lagF;
                lagF *= 2.f;
            }
        }
        // Music, or just a fluke of rhythm (talking has a loose syllable beat)? In music nearly every
        // beat lands on a hit. It wants a clear peak (conf over 0.28), at least 70% of the teeth on a
        // hit, 2 s of sound and four beats in it, on two looks in a row.
        float top = 0.f, topRaw = 0.f;
        for (int i = 0; i < n; i++) top = std::max(top, x[i]), topRaw = std::max(topRaw, on[(start + i) % kLen]);
        hitDb = std::clamp(0.45f * topRaw, 1.8f, 6.f);  // mastered music's hits stand out less, and from far away less still
        // Only count from when the sound started: a quiet stretch before it (over 1.5 s without a hit) doesn't
        // count against it, so a song that's just begun is heard in a couple of seconds, not once it fills the
        // whole window.
        int from = 0;
        for (int i = n - 1, quiet = 0; i >= 0; i--) {
            quiet = on[(start + i) % kLen] > 0.5f * hitDb ? 0 : quiet + 1;
            if (quiet > 75) {
                from = i + quiet;
                break;
            }
        }
        const int active = n - from;
        int teeth = 0, hits = 0;
        for (int k = 0;; k++) {
            const int i = n - 1 - (int)std::lround(bestPh + (float)k * lagF);
            if (i < from) break;
            teeth++;
            hits += std::max(x[i], std::max(i > 0 ? x[i - 1] : x[i], i + 1 < n ? x[i + 1] : x[i])) > 0.35f * top;
        }
        const float hitFrac = teeth ? (float)hits / (float)teeth : 0.f;
        good = conf > 0.28f && hitFrac >= 0.7f && active >= 100 && teeth >= 4 ? good + 1 : 0;
        const bool heard = hitFrac >= 0.5f;
        bad = heard ? 0 : bad + 1;
        music = good >= 2 || (music && bad < 5);  // two good looks to start (~1 s), five bad ones to stop
        if (!music || !heard) return;
        const float newPeriod = lagF / (float)kHz;
        const double lastBeat = slotT - (double)(bestPh + 1.f) / kHz;  // the newest slot ended at slotT
        double cand = lastBeat;
        while (cand <= t) cand += newPeriod;
        if (!was) {
            period = newPeriod;
            nextBeat = cand;
            disagree = 0;
        } else if (std::fabs(newPeriod / period - 1.f) > 0.1f) {  // a different tempo (or this one twice or half
            if (++disagree >= 4) {                                  // as fast): switch only if it keeps saying so
                period = newPeriod;
                nextBeat = cand;
                disagree = 0;
            }
        } else {  // stay locked: a 30% nudge toward the new estimate, not a jump
            disagree = 0;
            period += 0.3f * (newPeriod - period);
            double d = cand - nextBeat;
            while (d > 0.5 * period) d -= newPeriod;
            while (d < -0.5 * period) d += newPeriod;
            nextBeat += 0.3 * d;
        }
    }
};

}  // namespace dp

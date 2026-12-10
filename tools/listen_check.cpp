// Ears, dancing, dreams, holidays and friends (part of core_check): which side a sound
// came from (and turning to it), dancing in time to music (and not to clatter or talk),
// everyday noise not frightening him, dreaming in his sleep, holiday eyes on the right
// days (and a party on some), New Year's fireworks at midnight, and two pets meeting as
// friends, visiting each other's screens and copying each other.
//
// The sounds are made up here: one level a frame for the simple cases, or real samples
// (Song, 48 kHz) pushed through pet_ear_process() the way the firmware's mic task does.
// Built and run with core_check (see the top of core_check.cpp). To add a check, add a
// block to listenChecks(): Sim is a pet ticking at 60 fps with the clock fed, and
// report() prints the line and returns 1 on a fail.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

#include "pet.h"

namespace {

constexpr float kTau = 6.2831853f;

int report(const char* name, bool ok, const char* detail) {
    std::printf("%-30s %s (%s)\n", name, ok ? "ok" : "FAIL", detail);
    return ok ? 0 : 1;
}

uint32_t lcg = 12345u;
float noise() {
    lcg = lcg * 1664525u + 1013904223u;
    return (float)(lcg >> 8) / 8388608.f - 1.f;
}

// A burst of noise reaching the right mic `delay` samples after the left (negative: the left after).
float direction(float delay, float level = 8000.f) {
    const int n = 320, rate = 16000;
    std::vector<float> src(n + 64);
    for (float& v : src) v = noise() * level;
    std::vector<int16_t> st(2 * n);
    for (int i = 0; i < n; i++) {
        auto at = [&](float k) {  // fractional delays: linear between samples
            const float p = (float)i + 32.f - k;
            const int a = (int)std::floor(p);
            const float f = p - (float)a;
            return src[a] * (1.f - f) + src[a + 1] * f;
        };
        st[2 * i] = (int16_t)at(delay < 0.f ? -delay : 0.f);
        st[2 * i + 1] = (int16_t)at(delay > 0.f ? delay : 0.f);
    }
    float x = 0.f, s = 0.f;
    pet_sound_direction(st.data(), n, rate, 0.03f, &x, &s);
    return x;
}

struct Sim {
    pet_t* q;
    double now = 1.8e9;
    explicit Sim(uint32_t seed) : q(pet_create(240, 240, seed)) {
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        pet_param_set(q, pet_param_find("pers.daysleep"), 600.f);
    }
    ~Sim() { pet_destroy(q); }
    template <class F>
    void run(float secs, F f) {
        for (float a = 0; a < secs; a += 1.f / 60.f) {
            now += 1.0 / 60.0;
            pet_feed_time(q, now, 0);
            f(a);
            pet_update(q, 1.f / 60.f);
        }
    }
    pet_state_t state() const {
        pet_state_t s;
        pet_get_state(q, &s);
        return s;
    }
};

// A room with music in it: a kick on every beat, a softer hat between, a little noise.
float musicDb(float a, float bpm) {
    const float beat = 60.f / bpm, ph = std::fmod(a, beat), half = std::fmod(a + 0.5f * beat, beat);
    float db = -52.f + 1.5f * noise();
    if (ph < 0.12f) db = std::max(db, -20.f - 60.f * ph);
    if (half < 0.06f) db = std::max(db, -36.f - 80.f * half);
    return db;
}

// A more realistic song than musicDb: drums (kick, snare on 2 and 4, hats), a bass line, a chord
// pad and a voice, mixed and squashed like mastered music (so the kicks barely stand out), at
// 48 kHz. style: 0 four-on-the-floor, 1 a hip-hop beat (kicks off the beat too), 2 rock (kick on
// 1 and 3).
struct Song {
    float bpm;
    int style;
    float gainDb;  // how loud it's playing
    uint32_t rng = 777u;
    float hp = 0.f, ph[6] = {}, sylEnv = 0.f, sylT = 0.f, sylOn = 0.f;
    double t = 0.0;
    float rnd() {
        rng = rng * 1664525u + 1013904223u;
        return (float)(rng >> 8) / 8388608.f - 1.f;
    }
    float sample() {
        const float dt = 1.f / 48000.f, beat = 60.f / bpm, bt = (float)std::fmod(t, (double)(4.f * beat));  // bt: time into the bar
        auto since = [&](float at) { float a = bt - at * beat; return a < 0.f ? a + 4.f * beat : a; };
        float x = 0.f;
        // kicks
        static const float k0[4] = {0.f, 1.f, 2.f, 3.f}, k1[4] = {0.f, 0.75f, 2.5f, 2.f}, k2[4] = {0.f, 2.f, 2.f, 2.f};
        const float* ks = style == 0 ? k0 : style == 1 ? k1 : k2;
        float kt = 1e9f;
        for (int i = 0; i < 4; i++) kt = std::min(kt, since(ks[i]));
        if (kt < 0.4f) {
            ph[0] += kTau * (45.f + 70.f * std::exp(-kt / 0.04f)) * dt;
            x += 0.9f * std::sin(ph[0]) * std::exp(-kt / 0.16f);
        }
        const float n = rnd();
        const float st = std::min(since(1.f), since(3.f));  // snare
        if (st < 0.3f) x += (0.45f * n + 0.3f * std::sin(kTau * 190.f * st)) * std::exp(-st / 0.1f);
        const float ht = (float)std::fmod((double)bt, (double)(0.5f * beat));  // hats on the eighths
        hp = 0.6f * hp + 0.4f * n;
        x += 0.16f * (n - hp) * std::exp(-ht / 0.035f);
        // bass, on the eighths
        static const float notes[4] = {55.f, 65.4f, 49.f, 73.4f};
        const float bf = notes[(int)(t / (4.0 * beat)) % 4];
        ph[1] += kTau * bf * dt;
        x += 0.35f * std::sin(ph[1]) * (0.55f + 0.45f * std::exp(-ht / 0.12f));
        // a pad: three detuned saws
        for (int i = 0; i < 3; i++) {
            ph[2 + i] += (bf * 4.f * (1.f + 0.25f * (float)i) * (1.f + 0.003f * (float)i)) * dt;
            ph[2 + i] -= std::floor(ph[2 + i]);
            x += 0.07f * (2.f * ph[2 + i] - 1.f);
        }
        // a voice: syllables of random length, some gaps
        sylT -= dt;
        if (sylT <= 0.f) {
            sylOn = rnd() > -0.3f ? 1.f : 0.f;
            sylT = 0.12f + 0.2f * (0.5f + 0.5f * rnd());
        }
        sylEnv += (sylOn - sylEnv) * 0.002f;
        ph[5] += kTau * (210.f + 8.f * std::sin(kTau * 5.f * (float)t)) * dt;
        x += 0.25f * sylEnv * (std::sin(ph[5]) + 0.5f * std::sin(2.f * ph[5]) + 0.3f * std::sin(3.f * ph[5]));
        t += dt;
        const float g = std::pow(10.f, gainDb / 20.f) * 4.f;
        x *= g;
        return x / (1.f + std::fabs(x)) * 0.9f + 0.0012f * rnd();  // soft-clipped like a master, plus a little room hiss
    }
};

// Seconds since 1970 (UTC) at an hour of a calendar day.
double unixAt(int yr, int m, int d, float hour) {
    const int y = m <= 2 ? yr - 1 : yr, era = (y >= 0 ? y : y - 399) / 400;
    const int yoe = y - era * 400, mp = (m + 9) % 12, doy = (153 * mp + 2) / 5 + d - 1;
    const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return ((double)era * 146097.0 + doe - 719468.0) * 86400.0 + 3600.0 * hour;
}

}  // namespace

int listenChecks() {
    int failures = 0;
    char d[256];

    {  // which side: the mic it reaches first
        const float l = direction(1.5f), r = direction(-1.5f), c = direction(0.f), lf = direction(0.6f);
        std::snprintf(d, sizeof d, "from the left %.2f (a little %.2f), the right %.2f, ahead %.2f", l, lf, r, c);
        failures += report("ears: which side", l < -0.4f && r > 0.4f && std::fabs(c) < 0.15f && lf < -0.1f && lf > l, d);
    }

    {  // a small noise over to one side: it turns to look (and the other way, the other way)
        float gx[2] = {0.f, 0.f};
        for (int side = 0; side < 2; side++) {
            Sim s(5 + side);
            s.run(3.f, [&](float) { pet_feed_sound(s.q, -55.f); });
            float most = 0.f;
            s.run(1.6f, [&](float a) {
                const bool noisy = a < 0.15f;
                pet_feed_sound(s.q, noisy ? -45.f : -55.f);
                if (noisy) pet_feed_sound_direction(s.q, side ? 0.8f : -0.8f, 0.6f);
                const float x = s.state().gaze_x;
                if (a < 1.f && std::fabs(x) > std::fabs(most)) most = x;  // (its turn to the sound, not a later look of its own)
            });
            gx[side] = most;
        }
        std::snprintf(d, sizeof d, "looked %.2f for a noise on its left, %.2f on its right", gx[0], gx[1]);
        failures += report("ears: turns toward a sound", gx[0] < -0.25f && gx[1] > 0.25f, d);
    }

    {  // music: it dances, in time, and it's not a noisy room to it (and clatter or talk isn't music)
        Sim s(7);
        s.run(2.f, [&](float) { pet_feed_sound(s.q, -52.f); });
        bool danced = false, anxious = false;
        float errSum = 0.f;
        int beats = 0;
        float lastH = 0.f;
        const float bpm = 120.f, beat = 60.f / bpm;
        s.run(14.f, [&](float a) {
            pet_feed_sound(s.q, musicDb(a, bpm));
            const pet_state_t st = s.state();
            danced = danced || st.dancing;
            anxious = anxious || st.expression == PET_EXPR_ANXIOUS;
            const float h = pet_haptic(s.q);  // he buzzes on each beat he dances to, so a rising buzz marks his beat
            if (st.dancing && a > 6.f && h > 0.05f && lastH <= 0.05f) {
                float e = std::fmod(a, beat);
                if (e > 0.5f * beat) e -= beat;
                errSum += std::fabs(e);
                beats++;
            }
            lastH = h;
        });
        const float err = beats ? errSum / (float)beats : 1.f;
        bool clatterDance = false, talkDance = false;
        {
            Sim c(8);
            float nextClap = 0.7f;
            c.run(14.f, [&](float a) {  // random knocks and claps
                float db = -52.f + 1.5f * noise();
                if (a > nextClap && a < nextClap + 0.08f) db = -24.f;
                if (a > nextClap + 0.08f) nextClap = a + 0.25f + 1.2f * (0.5f + 0.5f * noise());
                pet_feed_sound(c.q, db);
                clatterDance = clatterDance || c.state().dancing;
            });
            Sim k(9);
            float sylEnd = 0.f, gapEnd = 0.f;
            k.run(14.f, [&](float a) {  // talking: syllables of random length, pauses
                if (a > gapEnd && a > sylEnd) {
                    sylEnd = a + 0.12f + 0.15f * (0.5f + 0.5f * noise());
                    gapEnd = sylEnd + 0.05f + (noise() > 0.6f ? 0.5f : 0.08f);
                }
                pet_feed_sound(k.q, a < sylEnd ? -30.f + 4.f * noise() : -50.f + 1.5f * noise());
                talkDance = talkDance || k.state().dancing;
            });
        }
        std::snprintf(d, sizeof d, "danced %d, off the beat by %.0f ms over %d beats, anxious %d; clatter %d, talk %d",
                      danced, 1000.f * err, beats, anxious, clatterDance, talkDance);
        failures += report("music -> it dances, in time", danced && beats >= 8 && err < 0.07f && !anxious &&
                                                             !clatterDance && !talkDance, d);
    }

    {  // real songs, through the ear (pet_ear_process on raw samples, 100 ms at a time, the way a
       // host's mic hands them over): he hears the beat and dances, and loud music isn't a fright
        const struct {
            float bpm;
            int style;
            float gain;
        } songs[] = {{124.f, 0, -28.f}, {92.f, 1, -28.f}, {140.f, 2, -28.f}, {80.f, 1, -28.f}, {165.f, 2, -28.f},
                     {104.f, 0, -14.f}};
        int danced = 0, scared = 0;
        char who[96] = "";
        for (const auto& sg : songs) {
            Sim s(31 + (uint32_t)sg.bpm);
            s.run(3.f, [&](float) { pet_feed_sound(s.q, -58.f); });
            Song song{sg.bpm, sg.style, sg.gain};
            pet_ear_t ear{};
            float lv[16], on[16], buf[4800];
            int frame = 0;
            float danceAt = -1.f;
            bool fright = false;
            s.run(14.f, [&](float a) {
                if (frame++ % 6 == 0) {  // every 6th frame, a 100 ms buffer
                    for (float& v : buf) v = song.sample();
                    const int n = pet_ear_process(&ear, buf, 4800, 48000, lv, on, 16);
                    pet_feed_sound_levels(s.q, lv, on, n, 0.01f);
                }
                const pet_state_t st = s.state();
                if (st.dancing && danceAt < 0.f) danceAt = a;
                fright = fright || st.expression == PET_EXPR_ANXIOUS || st.expression == PET_EXPR_SURPRISED;
            });
            danced += danceAt >= 0.f;
            scared += fright;
            const size_t l = std::strlen(who);
            std::snprintf(who + l, sizeof who - l, "%s%.0f bpm %.1f s", l ? ", " : "", sg.bpm, danceAt);
        }
        int talkDanced = 0;  // and talking, through the same ear, isn't music
        for (uint32_t k = 0; k < 3; k++) {
            Sim s(51 + k);
            pet_ear_t ear{};
            float lv[16], on[16], buf[4800], env = 0.f, sylT = 0.f, sylOn = 0.f, ph = 0.f;
            uint32_t r = 4321u + 77u * k;
            int frame = 0;
            bool dance = false;
            s.run(16.f, [&](float) {
                if (frame++ % 6 == 0) {
                    for (float& v : buf) {
                        r = r * 1664525u + 1013904223u;
                        const float u = (float)(r >> 8) / 16777216.f, n = 2.f * u - 1.f;
                        sylT -= 1.f / 48000.f;
                        if (sylT <= 0.f) {  // syllables, words, pauses
                            sylOn = u > 0.25f ? 1.f : 0.f;
                            sylT = 0.1f + 0.25f * u + (u < 0.1f ? 0.5f : 0.f);
                        }
                        env += (sylOn - env) * 0.003f;
                        ph += kTau * (180.f + 30.f * std::sin(ph * 1e-4f)) / 48000.f;
                        v = 0.05f * env * (std::sin(ph) + 0.6f * std::sin(2.f * ph) + 0.4f * std::sin(3.f * ph) + 0.3f * n) + 0.0012f * n;
                    }
                    const int n = pet_ear_process(&ear, buf, 4800, 48000, lv, on, 16);
                    pet_feed_sound_levels(s.q, lv, on, n, 0.01f);
                }
                dance = dance || s.state().dancing;
            });
            talkDanced += dance;
        }
        std::snprintf(d, sizeof d, "danced to %d of 6 (%s), frightened by %d; danced to talking %d of 3", danced, who,
                      scared, talkDanced);
        failures += report("real songs -> it dances", danced == 6 && scared == 0 && talkDanced == 0, d);
    }

    {  // everyday noise isn't a fright: a cough, a coughing fit, someone talking. A door slamming is.
        auto run = [&](uint32_t seed, float secs, auto level) {
            Sim s(seed);
            s.run(3.f, [&](float) { pet_feed_sound(s.q, -58.f); });
            bool surprised = false, anxious = false;
            s.run(secs, [&](float a) {
                pet_feed_sound(s.q, level(a));
                const pet_state_t st = s.state();
                surprised = surprised || st.expression == PET_EXPR_SURPRISED;
                anxious = anxious || st.expression == PET_EXPR_ANXIOUS;
            });
            return (surprised ? 1 : 0) + (anxious ? 2 : 0);
        };
        const int cough = run(41, 6.f, [](float a) { return a > 1.f && a < 1.35f ? -20.f : -58.f; });
        const int fit = run(42, 8.f, [](float a) {
            const float c = std::fmod(a, 0.7f);
            return a > 1.f && a < 4.f && c < 0.3f ? -18.f : -58.f;
        });
        uint32_t r = 99u;
        float sylEnd = 0.f, gapEnd = 0.f;
        const int talk = run(43, 15.f, [&](float a) {
            if (a > gapEnd && a > sylEnd) {
                r = r * 1664525u + 1013904223u;
                const float u = (float)(r >> 8) / 16777216.f;
                sylEnd = a + 0.12f + 0.15f * u;
                gapEnd = sylEnd + 0.05f + (u > 0.8f ? 0.5f : 0.08f);
            }
            return a < sylEnd ? -26.f : -55.f;
        });
        const int slam = run(44, 3.f, [](float a) { return a > 1.f && a < 1.08f ? -6.f : -58.f; });
        std::snprintf(d, sizeof d, "a cough %s, a coughing fit %s, talking %s; a door slam %s",
                      cough ? "frightened it" : "didn't", fit ? "frightened it" : "didn't", talk ? "frightened it" : "didn't",
                      slam & 1 ? "startled it" : "didn't");
        failures += report("everyday noise isn't a fright", cough == 0 && fit == 0 && talk == 0 && (slam & 1), d);
    }

    {  // asleep, it dreams now and then (and it doesn't wake itself up)
        Sim s(10);
        pet_event(s.q, PET_EVENT_SLEEP, 1.f);
        int spells = 0, dreamFrames = 0;
        bool was = false, stayed = true;
        s.run(240.f, [&](float a) {
            const pet_state_t st = s.state();
            if (a > 12.f) stayed = stayed && st.asleep;
            spells += st.dreaming && !was;
            dreamFrames += st.dreaming;
            was = st.dreaming;
        });
        std::snprintf(d, sizeof d, "%d dreams in 4 min asleep (%.0f s), slept through %d", spells, dreamFrames / 60.f, stayed);
        failures += report("asleep -> it dreams", spells >= 2 && stayed, d);
    }

    {  // holiday eyes on the day (by its own clock), and not the day after; Ramadan and the Eids by the
       // Islamic calendar (Eid's eyes from the day before, in case the new moon's seen early)
        struct Day {
            int y, m, d, want;
        } days[] = {{2027, 1, 1, 1},  {2027, 2, 14, 2},  {2026, 10, 31, 3}, {2026, 12, 25, 4}, {2026, 12, 24, 4},
                    {2026, 11, 1, 0}, {2026, 7, 4, 0},   {2026, 2, 17, 0},  {2026, 2, 18, 5},  {2026, 3, 18, 5},
                    {2026, 3, 19, 6}, {2026, 3, 20, 6},  {2026, 3, 22, 6},  {2026, 3, 23, 0},  {2026, 5, 25, 0},
                    {2026, 5, 26, 7}, {2026, 5, 27, 7},  {2026, 5, 30, 7},  {2026, 5, 31, 0},  {2027, 2, 15, 5},
                    {2027, 3, 9, 6},  {2027, 5, 17, 7},  {2030, 12, 31, 5}, {2031, 1, 1, 1}};
        int wrong = 0;
        int orange = 0;
        std::vector<uint8_t> px(240 * 240 * 4);
        for (const Day& day : days) {
            Sim s(11);
            s.now = unixAt(day.y, day.m, day.d, 12.f);
            s.run(2.f, [&](float) {});
            const pet_state_t st = s.state();
            if (st.holiday != day.want) {
                wrong++;
                std::printf("  %d-%02d-%02d: holiday %d, not %d\n", day.y, day.m, day.d, st.holiday, day.want);
            }
            if (day.want == 3) {  // Halloween: orange pumpkins in its eyes
                pet_render(s.q, px.data(), 240 * 4, 0, 0, 240, 240, PET_FMT_RGBA8888, 0);
                for (int i = 0; i < 240 * 240; i++)
                    orange += px[i * 4] > 200 && px[i * 4 + 1] > 90 && px[i * 4 + 1] < 170 && px[i * 4 + 2] < 80;
            }
        }
        Sim pv(12);
        pet_preview_holiday(pv.q, 4);
        pv.run(0.5f, [&](float) {});
        const int previewed = pv.state().holiday;
        Sim off(13);  // holidays switched off: no holiday eyes
        pet_param_set(off.q, pet_param_find("pers.holidays"), 0.f);
        off.now = unixAt(2026, 12, 25, 12.f);
        off.run(1.f, [&](float) {});
        std::snprintf(d, sizeof d, "%d of %d days wrong; Halloween pumpkin pixels %d; preview %d; switched off %d", wrong,
                      (int)(sizeof(days) / sizeof(days[0])), orange, previewed, off.state().holiday);
        failures += report("holiday eyes", wrong == 0 && orange > 150 && previewed == 4 && off.state().holiday == 0, d);
    }

    {  // Eid (and New Year's Day, Christmas Day): the first time it sees you, a little party; just the once
        auto partied = [&](Sim& s, float secs) {  // someone in front of him; the party ends on a wink, so a wink means it happened
            bool w = false;
            s.run(secs, [&](float a) {
                pet_look_at(s.q, 0.4f * std::sin(a * 1.7f), 0.2f * std::cos(a * 1.3f), 1.f);
                w = w || s.state().expression == PET_EXPR_WINK;
            });
            return w;
        };
        Sim e(14);
        e.now = unixAt(2026, 3, 20, 10.f);
        const bool onEid = partied(e, 10.f);
        e.now += 86400.0;
        const bool nextDay = partied(e, 10.f);
        Sim v(15);  // the day before Eid: from the evening
        v.now = unixAt(2027, 3, 9, 11.f);
        const bool eveDay = partied(v, 10.f);
        v.now = unixAt(2027, 3, 9, 19.f);
        const bool eveNight = partied(v, 10.f);
        Sim x(16);
        x.now = unixAt(2026, 12, 25, 9.f);
        const bool xmas = partied(x, 10.f);
        Sim r(17);
        r.now = unixAt(2026, 3, 1, 20.f);
        const bool ramadan = partied(r, 10.f);
        Sim off(18);
        pet_param_set(off.q, pet_param_find("pers.holidays"), 0.f);
        off.now = unixAt(2026, 5, 27, 10.f);
        const bool offParty = partied(off, 10.f);
        std::snprintf(d, sizeof d, "Eid %d, the next day %d; the eve by day %d, at night %d; Christmas %d; Ramadan %d; off %d",
                      onEid, nextDay, eveDay, eveNight, xmas, ramadan, offParty);
        failures += report("holidays -> a little party, once",
                           onEid && !nextDay && !eveDay && eveNight && xmas && !ramadan && !offParty, d);
    }
    {  // New Year's Eve: asleep, it wakes up for the stroke of midnight, and the first firework bangs
       // right on it (it buzzes with each bang); not on other nights, nor with holidays switched off
        const double midnight = unixAt(2027, 1, 1, 0.f);
        auto show = [&](uint32_t seed, double from, bool on, bool* wokeUp, double* bang) {
            Sim s(seed);
            if (!on) pet_param_set(s.q, pet_param_find("pers.holidays"), 0.f);
            s.now = from;
            s.run(1.f, [&](float) {});
            pet_event(s.q, PET_EVENT_SLEEP, 1.f);
            int most = 0;
            bool asleepAt40 = false, awakeAt55 = false;
            float lastH = 0.f;
            s.run(40.f, [&](float) {
                const pet_state_t st = s.state();
                const double to = midnight - s.now;
                if (to < 20.0 && to > 19.9) asleepAt40 = st.asleep;
                if (to < 5.0 && to > 4.9) awakeAt55 = !st.asleep;
                most = std::max(most, st.fireworks);
                const float h = pet_haptic(s.q);
                if (bang && *bang < -1.0 && to < 0.6 && h > 0.05f && lastH <= 0.05f) *bang = -to;
                lastH = h;
            });
            if (wokeUp) *wokeUp = asleepAt40 && awakeAt55;
            return most;
        };
        bool woke = false;
        double bang = -9.0;
        const int nye = show(19, midnight - 31.0, true, &woke, &bang);
        const int other = show(20, unixAt(2026, 12, 31, 0.f) - 31.0, true, nullptr, nullptr);  // (the night before)
        const int off = show(21, midnight - 31.0, false, nullptr, nullptr);
        std::snprintf(d, sizeof d, "woke up for it %d, the first bang %+.0f ms from midnight, up to %d at once; "
                      "the night before %d, switched off %d", woke, 1000.0 * bang, nye, other, off);
        failures += report("New Year: midnight fireworks", woke && std::fabs(bang) < 0.05 && nye >= 3 && other == 0 && off == 0, d);
    }
    {  // friends: two of them near each other say hello; one's eyes visit the other's screen and come
       // home; they swap eye colours for a bit (and back); one does a trick and the other copies it.
       // Each host tells its engine a friend is near and carries its messages over (pet_friend_*).
        pet_t* a = pet_create(240, 240, 1);
        pet_t* b = pet_create(240, 240, 2);
        pet_memory_new(a, 100);  // their ids: a has the lower one, so a proposes
        pet_memory_new(b, 200);
        pet_param_set(a, pet_param_find("eye.color"), (float)0xFF8040);
        pet_param_set(b, pet_param_find("eye.color"), (float)0x40A0FF);
        for (pet_t* q : {a, b}) pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        std::vector<uint8_t> px(240 * 240 * 4);
        auto pump = [&]() {  // standing in for both hosts: every message carried across, both ways
            char m[160];
            while (pet_friend_outbox(a, m, sizeof m)) pet_friend_inbox(b, m);
            while (pet_friend_outbox(b, m, sizeof m)) pet_friend_inbox(a, m);
        };
        auto eyePixels = [&](pet_t* q, unsigned rgb) {  // how much of the screen is this colour
            pet_render(q, px.data(), 240 * 4, 0, 0, 240, 240, PET_FMT_RGBA8888, 0);
            int n = 0;
            for (int i = 0; i < 240 * 240; i++)
                n += std::abs(px[i * 4] - (int)(rgb >> 16)) < 24 && std::abs(px[i * 4 + 1] - (int)((rgb >> 8) & 255)) < 24 &&
                     std::abs(px[i * 4 + 2] - (int)(rgb & 255)) < 24;
            return n;
        };
        float tt = 0.f;
        auto run = [&](float secs, const std::function<void()>& each = nullptr) {
            for (float k = 0.f; k < secs; k += 1.f / 60.f, tt += 1.f / 60.f) {
                if (std::fmod(tt, 2.f) < 1.f / 60.f) {
                    pet_friend_near(a, pet_friend_id(b), 1);
                    pet_friend_near(b, pet_friend_id(a), 1);
                }
                pump();
                pet_update(a, 1.f / 60.f);
                pet_update(b, 1.f / 60.f);
                if (each) each();
            }
        };
        bool helloA = false, helloB = false;
        run(4.f, [&] {
            pet_state_t sa, sb;
            pet_get_state(a, &sa);
            pet_get_state(b, &sb);
            helloA = helloA || sa.friend_near;
            helloB = helloB || sb.friend_near;
        });
        // a visits b: a's screen empties, b's shows both (b's own blue, a's orange)
        const int bBefore = eyePixels(b, 0xFF8040);
        pet_friend_play(a, PET_PLAY_VISIT);
        int aOrangeAway = 1 << 30, bOrangeMost = 0, bBlueDuring = 0;
        run(6.f, [&] {
            pet_state_t sa;
            pet_get_state(a, &sa);
            if (sa.playing == 1 && tt > 6.f) aOrangeAway = std::min(aOrangeAway, eyePixels(a, 0xFF8040));
            const int bo = eyePixels(b, 0xFF8040);
            if (bo > bOrangeMost) bOrangeMost = bo, bBlueDuring = eyePixels(b, 0x40A0FF);
        });
        run(23.f);  // the games, goodbye, and home again
        auto most = [&](pet_t* q, unsigned rgb) {  // the most over half a second, so a blink can't spoil it
            int m = 0;
            run(0.5f, [&] { m = std::max(m, eyePixels(q, rgb)); });
            return m;
        };
        const int bAfter = eyePixels(b, 0xFF8040), aHome = most(a, 0xFF8040);
        // swap colours
        run(2.f);
        pet_friend_play(a, PET_PLAY_SWAP);
        run(4.f);
        const int aBlue = most(a, 0x40A0FF), bOrange = most(b, 0xFF8040);
        run(10.f);
        const int aBack = most(a, 0xFF8040);
        // copycat
        run(1.f);
        pet_friend_play(a, PET_PLAY_COPY);
        bool bCopied = false;
        run(14.f, [&] {
            pet_state_t sb;
            pet_get_state(b, &sb);
            bCopied = bCopied || (sb.playing == 5 && sb.idle_anim >= 0);
        });
        pet_destroy(a);
        pet_destroy(b);
        std::snprintf(d, sizeof d,
                      "hello %d/%d; visit: a away %d px, b had a's eyes %d px (its own %d), after %d / a home %d; swap: a blue %d, "
                      "b orange %d, a back %d; b copied %d",
                      helloA, helloB, aOrangeAway, bOrangeMost, bBlueDuring, bAfter, aHome, aBlue, bOrange, aBack, bCopied);
        failures += report("friends: hello, visit, swap, copy",
                           helloA && helloB && bBefore < 20 && aOrangeAway < 20 && bOrangeMost > 800 && bBlueDuring > 800 &&
                               bAfter < 20 && aHome > 2000 && aBlue > 2000 && bOrange > 2000 && aBack > 2000 && bCopied, d);
    }
    {  // which side: when they meet one calls out (a ting) and the other hears which way it came from
       // (its two mics), and answers; then the visit leaves out of the facing edge and comes in at the
       // other's facing edge. Here a is on b's RIGHT (not where the ids would put it).
        pet_t* a = pet_create(240, 240, 3);
        pet_t* b = pet_create(240, 240, 4);
        pet_memory_new(a, 100);
        pet_memory_new(b, 200);
        pet_param_set(a, pet_param_find("eye.color"), (float)0xFF8040);
        pet_param_set(b, pet_param_find("eye.color"), (float)0x40A0FF);
        for (pet_t* q : {a, b}) pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        std::vector<uint8_t> px(240 * 240 * 4);
        auto centroid = [&](pet_t* q, unsigned rgb, int& n) {  // where that colour is, across the screen (-1..1)
            pet_render(q, px.data(), 240 * 4, 0, 0, 240, 240, PET_FMT_RGBA8888, 0);
            double sx = 0.0;
            n = 0;
            for (int i = 0; i < 240 * 240; i++)
                if (std::abs(px[i * 4] - (int)(rgb >> 16)) < 30 && std::abs(px[i * 4 + 1] - (int)((rgb >> 8) & 255)) < 30 &&
                    std::abs(px[i * 4 + 2] - (int)(rgb & 255)) < 30)
                    sx += (i % 240) - 119.5, n++;
            return n ? (float)(sx / n / 120.0) : 0.f;
        };
        double heardB = -1.0, heardA = -1.0;  // when each one's mics will hear the other's call (0.2 s after it's sent)
        float tt = 0.f, aLeave = 0.f, bEnter = 2.f;
        bool sawLeave = false, sawEnter = false;
        auto step = [&]() {
            if (std::fmod(tt, 2.f) < 1.f / 60.f) {
                pet_friend_near(a, pet_friend_id(b), 1);
                pet_friend_near(b, pet_friend_id(a), 1);
            }
            char m[160];
            while (pet_friend_outbox(a, m, sizeof m)) {
                if (!std::strncmp(m, "chirp", 5)) heardB = tt + 0.2;
                pet_friend_inbox(b, m);
            }
            while (pet_friend_outbox(b, m, sizeof m)) {
                if (!std::strncmp(m, "chirp", 5)) heardA = tt + 0.2;
                pet_friend_inbox(a, m);
            }
            if (heardB > 0.0 && tt >= heardB) { pet_feed_sound_direction(b, 0.8f, 0.7f); heardB = -1.0; }  // a: on b's right
            if (heardA > 0.0 && tt >= heardA) { pet_feed_sound_direction(a, -0.8f, 0.7f); heardA = -1.0; }  // b: on a's left
            pet_update(a, 1.f / 60.f);
            pet_update(b, 1.f / 60.f);
            tt += 1.f / 60.f;
        };
        while (tt < 6.f) step();
        pet_friend_play(a, PET_PLAY_VISIT);
        while (tt < 9.f) {
            step();
            int n;
            const float x = centroid(a, 0xFF8040, n);  // a's eyes, leaving its own screen
            if (!sawLeave && n > 200 && std::fabs(x) > 0.5f) sawLeave = true, aLeave = x;  // (clearly on its way: idle drift alone reaches ~0.3)
            const float gx = centroid(b, 0xFF8040, n);  // a's eyes, arriving on b's
            if (!sawEnter && n > 30) sawEnter = true, bEnter = gx;
        }
        pet_destroy(a);
        pet_destroy(b);
        std::snprintf(d, sizeof d, "a left its screen toward x %.2f (b's on its left), came in on b's at x %.2f (a's on its right)",
                      aLeave, bEnter);
        failures += report("friends: which side, by ear", sawLeave && aLeave < -0.5f && sawEnter && bEnter > 0.4f, d);
    }
    return failures;
}

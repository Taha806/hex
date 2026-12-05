#pragma once
// Memory and personality, the data side. What it all means for behaviour is
// decided in pet.cpp; this file is what's kept, how it starts out, and how it's
// saved. There are three parts:
//
//  - Temperament: who it is. Rolled once, at its first boot (and again on a
//    factory reset), like a real unit shipping with its own personality.
//  - Bond: how it has come to feel about you: trust, confidence and
//    playfulness. They grow slowly (a day's change is capped, with diminishing
//    returns), petting repairs trust faster than rough handling breaks it, and
//    left alone they drift back toward its temperament.
//  - Memories: totals, the days you've spent together and your streak, when it
//    last saw you, its favourite spot to be petted (3 x 3 over the screen), the
//    hours you're usually around, when you go to bed and get up, milestones,
//    the last holiday it celebrated, and a sulk (seconds left).
//
// The host stores the blob from pet_memory_save() and hands it back with
// pet_memory_load(); the layout is versioned and checksummed. Also here, as
// they're about days: the calendar sums for birthdays and holidays.

#include <cstdint>
#include <cstring>
#include <type_traits>

#include "pet_math.h"

namespace dp {

// Each trait is 0..1, 0.5 being middling.
struct Temperament {
    float cuddly = 0.5f;      // loves being petted: purrs sooner, forgives with petting
    float bold = 0.5f;        // brave: startles less, calms down sooner
    float playful = 0.5f;     // silly idle bits, loves games
    float sociable = 0.5f;    // bigger greetings, watches the door for you
    float sulkMinutes = 3.f;  // how long a one-off sulk lasts, by nature (0.75..6 min)
};

enum Trait { TR_TRUST, TR_CONFIDENCE, TR_PLAY, TR_N };  // the bond

// Everything that's saved. Adding a field: give it a default here, then add it at the very end of
// memFields() with io.tail(), so older blobs still load (they just keep the default).
struct Memory {
    uint32_t seed = 1;
    Temperament temper;
    float trait[TR_N] = {0.45f, 0.5f, 0.5f};
    float todayUp[TR_N] = {}, todayDown[TR_N] = {};  // how far each has moved today, up and down (for the daily cap)
    double born = 0.0, lastSeen = 0.0, savedAt = 0.0;  // UTC seconds (0 = not known)
    float grudge = 0.f, grudgeHurt = 0.f;               // seconds left; how bad it was (0..1)
    uint32_t pets = 0, pokes = 0, shakes = 0, giggles = 0, flicks = 0, scares = 0;
    int32_t days = 0, streak = 0, lastDay = -1, dayDone = -1;  // local day numbers (days since 1970)
    int32_t birthdayYear = 0;                                  // the last birthday it celebrated
    uint32_t milestones = 0;                                   // bit per milestone celebrated
    int32_t partyFor = -1;                                     // the holiday it last celebrated (the day it began)
    // Your nights: the last sign of you (seen, or heard about the room), and when you usually go to
    // bed and get up, learned from the gap overnight (minutes after local midnight; a bedtime past
    // midnight is over 1440). Until it has seen a few nights it guesses 23:30 and 7:30.
    double lastStir = 0.0;
    float bedMin = 1410.f, wakeMin = 450.f;
    int32_t nights = 0;
    uint32_t todayHours = 0;                                   // hours you were around today (bits)
    float spot[9] = {};                                        // seconds petted per spot, top-left first
    float hours[24] = {};                                      // how often you're around at each hour, 0..1
};

inline float traitBase(const Temperament& tp, int i) {  // where a trait settles with nobody around
    switch (i) {
        case TR_TRUST: return 0.35f + 0.2f * tp.cuddly;
        case TR_CONFIDENCE: return 0.25f + 0.5f * tp.bold;
        default: return 0.25f + 0.5f * tp.playful;
    }
}

// A brand-new pet from a seed: the same seed always rolls the same temperament.
inline Memory newMemory(uint32_t seed) {
    Memory m;
    m.seed = seed ? seed : 1u;
    Rng r(m.seed * 2654435761u + 0x6D656D31u);
    auto middling = [&] { return 0.5f * (r.f01() + r.f01()); };  // mostly in-between, now and then extreme (a triangle)
    m.temper.cuddly = middling();
    m.temper.bold = middling();
    m.temper.playful = middling();
    m.temper.sociable = middling();
    m.temper.sulkMinutes = 0.75f * std::pow(8.f, r.f01());  // 0.75 .. 6 min, evenly on a log scale
    for (int i = 0; i < TR_N; i++) m.trait[i] = traitBase(m.temper, i);
    return m;
}

// The calendar date of a day number (days since 1970-01-01), by Howard Hinnant's algorithm.
inline void civilFromDays(int32_t z, int& y, int& mo, int& d) {
    z += 719468;
    const int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    const uint32_t doe = (uint32_t)(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint32_t mp = (5 * doy + 2) / 153;
    d = (int)(doy - (153 * mp + 2) / 5 + 1);
    mo = (int)(mp < 10 ? mp + 3 : mp - 9);
    y = (int)yoe + era * 400 + (mo <= 2);
}

// The Islamic (Hijri) calendar, in its arithmetic form, for Ramadan and Eid:
// 30-year cycles of 12 lunar months, 30 and 29 days by turns, with a leap day
// in 11 years of each cycle (2, 5, 7, 10, 13, 16, 18, 21, 24, 26, 29). It needs
// no tables and no network. Where the month starts by sighting the new moon the
// real day can be one off (most often a day sooner); holidayOn in pet.cpp
// allows for that.
constexpr int32_t kHijriEpoch = -492148;  // 1 Muharram 1 AH (16 July 622, Julian), as a day number
inline int32_t floorDiv(int32_t a, int32_t b) { return (a >= 0 ? a : a - b + 1) / b; }  // rounds down for negatives too (b > 0)
inline int32_t daysFromHijri(int y, int m, int d) {
    return kHijriEpoch + (y - 1) * 354 + floorDiv(3 + 11 * y, 30) + 29 * (m - 1) + (6 * m - 1) / 11 + d - 1;
}
inline void hijriFromDays(int32_t z, int& y, int& m, int& d) {
    y = (int)floorDiv(30 * (z - kHijriEpoch) + 10646, 10631);
    m = (int)((11 * (z - daysFromHijri(y, 1, 1)) + 330) / 325);
    d = (int)(z - daysFromHijri(y, m, 1) + 1);
}

// ---- the blob
// A 12-byte header (the magic "DPM" plus a version byte, the payload size, an FNV-1a checksum of
// the payload), then the payload: memFields() in order, in the CPU's own byte order. It's only ever
// read back by the same device, so that's fine.

constexpr uint32_t kMemMagic = 0x024D5044u;  // 'D' 'P' 'M' 2 (version 1, still read, had hours-long sulks)
constexpr int kMemMax = 512;                 // PET_MEMORY_MAX; the payload is about 300 bytes now

// Bounds-checked byte writer and reader: running off the end clears ok (and a read gets zeros)
// rather than touching memory it shouldn't.
struct MemWriter {
    uint8_t* p;
    int n = 0, cap;
    bool ok = true;
    void raw(const void* v, int k) {
        if (n + k > cap) {
            ok = false;
            return;
        }
        std::memcpy(p + n, v, (size_t)k);
        n += k;
    }
    void u32(uint32_t v) { raw(&v, 4); }
    void i32(int32_t v) { raw(&v, 4); }
    void f32(float v) { raw(&v, 4); }
    void f64(double v) { raw(&v, 8); }
};
struct MemReader {
    const uint8_t* p;
    int n = 0, size;
    bool ok = true;
    void raw(void* v, int k) {
        if (n + k > size) {
            ok = false;
            std::memset(v, 0, (size_t)k);
            return;
        }
        std::memcpy(v, p + n, (size_t)k);
        n += k;
    }
    uint32_t u32() { uint32_t v; raw(&v, 4); return v; }
    int32_t i32() { int32_t v; raw(&v, 4); return v; }
    float f32() { float v; raw(&v, 4); return v; }
    double f64() { double v; raw(&v, 8); return v; }
};

inline uint32_t fnv1a(const uint8_t* d, int n) {
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) h = (h ^ d[i]) * 16777619u;
    return h;
}

template <class IO, class M>
void memFields(IO& io, M& m) {  // one list of fields for both saving and loading, so they can't disagree
    auto F = [&](auto& v) {
        using T = std::remove_reference_t<decltype(v)>;
        if constexpr (sizeof(T) == 8) io.f64var(v);
        else io.var4(v);
    };
    F(m.seed);
    F(m.temper.cuddly), F(m.temper.bold), F(m.temper.playful), F(m.temper.sociable), F(m.temper.sulkMinutes);
    for (int i = 0; i < TR_N; i++) F(m.trait[i]), F(m.todayUp[i]), F(m.todayDown[i]);
    F(m.born), F(m.lastSeen), F(m.savedAt);
    F(m.grudge), F(m.grudgeHurt);
    F(m.pets), F(m.pokes), F(m.shakes), F(m.giggles), F(m.flicks), F(m.scares);
    F(m.days), F(m.streak), F(m.lastDay), F(m.dayDone), F(m.birthdayYear), F(m.milestones), F(m.todayHours);
    for (float& s : m.spot) F(s);
    for (float& h : m.hours) F(h);
    // Fields added later go on the end with tail(): a blob from before just doesn't have them.
    io.tail(m.partyFor);
    io.tail(m.lastStir), io.tail(m.bedMin), io.tail(m.wakeMin), io.tail(m.nights);
}
struct MemOut {
    MemWriter& w;
    template <class T> void var4(const T& v) { w.raw(&v, 4); }
    template <class T> void tail(const T& v) { w.raw(&v, (int)sizeof(T)); }
    void f64var(const double& v) { w.f64(v); }
};
struct MemIn {
    MemReader& r;
    template <class T> void var4(T& v) { r.raw(&v, 4); }
    template <class T> void tail(T& v) {
        if (r.n + (int)sizeof(T) <= r.size) r.raw(&v, (int)sizeof(T));
    }
    void f64var(double& v) { v = r.f64(); }
};

inline int saveMemory(const Memory& m, void* out, int cap) {
    if (!out || cap < 12) return 0;
    uint8_t* b = (uint8_t*)out;
    MemWriter w{b + 12, 0, cap - 12};
    MemOut o{w};
    Memory c = m;
    memFields(o, c);
    if (!w.ok) return 0;
    const uint32_t hdr[3] = {kMemMagic, (uint32_t)w.n, fnv1a(b + 12, w.n)};
    std::memcpy(b, hdr, 12);
    return 12 + w.n;
}

inline bool loadMemory(Memory& m, const void* data, int size) {
    if (!data || size < 12) return false;
    const uint8_t* b = (const uint8_t*)data;
    uint32_t hdr[3];
    std::memcpy(hdr, b, 12);
    const bool v1 = hdr[0] == 0x014D5044u;
    if ((hdr[0] != kMemMagic && !v1) || (int)hdr[1] > size - 12 || fnv1a(b + 12, (int)hdr[1]) != hdr[2]) return false;
    MemReader r{b + 12, 0, (int)hdr[1]};
    MemIn in{r};
    Memory c;
    memFields(in, c);
    if (!r.ok) return false;
    for (float& v : c.trait) v = clampf(v, 0.f, 1.f);  // a checksum isn't proof: keep everything in range
    c.grudge = clampf(c.grudge, 0.f, v1 ? 300.f : 12.f * 3600.f);  // a sulk under version 1's rules: cap it at 5 minutes
    c.temper.sulkMinutes = clampf(c.temper.sulkMinutes, 0.5f, 8.f);
    c.bedMin = clampf(c.bedMin, 720.f, 2160.f);  // bedtime: noon .. noon the next day
    c.wakeMin = clampf(c.wakeMin, -360.f, 1080.f);  // getting up: 18:00 the evening before .. 18:00
    m = c;
    return true;
}

}  // namespace dp

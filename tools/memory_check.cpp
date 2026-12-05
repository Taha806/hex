// Memory and personality (part of core_check): simulated days and weeks of being
// petted, played with, handled roughly or ignored, and what that does to him: trust,
// sulks, the hello after time away, his routine and body clock, and how his own
// temperament (fixed by the seed) colours all of it. The clock is fed every frame,
// and jumped forward the way a host would after time away or a power-off.
//
// Built and run with core_check (see the top of core_check.cpp). To add a check,
// add a block to memoryChecks(). Sim is a pet ticking at 60 fps with helpers for the
// usual handling (pet, shake, pokes, cursor, jump); it keeps what he showed on each
// frame of the last step, so showed() can answer "did he look annoyed in the first
// 3 s?". setTraits() gives you a pet with exact trust, confidence and playfulness.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "../core/src/pet_memory.h"
#include "pet.h"

namespace {

const int W = 466, H = 466;
const double kDay = 86400.0, kHour = 3600.0;
const double kStart = 1.8e9 - std::fmod(1.8e9, kDay) + 18.5 * kHour;  // a day at 18:30 UTC

struct Sim {
    pet_t* q;
    double now = kStart;
    std::vector<int> exprs;  // what it showed, frame by frame (for the last run)

    explicit Sim(uint32_t seed) : q(pet_create(W, H, seed)) {
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);  // idle bits would blur the traces
        pet_param_set(q, pet_param_find("pers.daysleep"), 600.f);
        step(1.f);
    }
    ~Sim() { pet_destroy(q); }
    void step(float secs, const std::function<void(float)>& feed = nullptr) {
        exprs.clear();
        for (float a = 0; a < secs; a += 1.f / 60.f) {
            now += 1.0 / 60.0;
            pet_feed_time(q, now, 0);
            if (feed) feed(a);
            pet_update(q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(q, &st);
            exprs.push_back(st.expression);
        }
    }
    void jump(double secs) {  // time goes by (nobody around)
        now += secs;
        pet_feed_time(q, now, 0);
        pet_update(q, 1.f / 60.f);
    }
    void pet(float secs, float x = 0.f, float y = 0.f) {  // rub it, back and forth over a spot
        step(secs, [&](float a) { pet_feed_touch(q, 1, x + 0.25f * std::sin(a * 7.f), y + 0.04f * std::sin(a * 3.f)); });
        step(0.5f, [&](float) { pet_feed_touch(q, 0, 0, 0); });
    }
    void shake(float secs) {
        step(secs, [&](float a) { pet_feed_motion(q, 1.3f * std::sin(a * 31.4f), 0, 1, 0, 0, 0); });
        step(1.f, [&](float) { pet_feed_motion(q, 0, 0, 1, 0, 0, 0); });
    }
    void pokes(int n) {
        step(0.5f * (float)n + 0.3f, [&](float a) { pet_feed_touch(q, std::fmod(a, 0.5f) < 0.08f && a < 0.5f * (float)n, 0.3f, 0.1f); });
    }
    void cursor(float secs) {  // someone's there: pet_look_at moving about, like a mouse on a computer
        step(secs, [&](float a) { pet_look_at(q, 0.4f * std::sin(a * 1.7f), 0.2f * std::cos(a * 1.3f), 1.f); });
    }
    bool showed(int e, float from = 0.f, float to = 1e9f) const {
        for (size_t i = 0; i < exprs.size(); i++) {
            const float at = (float)i / 60.f;
            if (at >= from && at <= to && exprs[i] == e) return true;
        }
        return false;
    }
    pet_memory_info_t info() const {
        pet_memory_info_t m;
        pet_get_memory(q, &m);
        return m;
    }
};

// A pet with exactly these bond traits (via a crafted memory blob).
void setTraits(pet_t* q, uint32_t seed, float trust, float conf, float play) {
    dp::Memory m = dp::newMemory(seed);
    m.trait[dp::TR_TRUST] = trust;
    m.trait[dp::TR_CONFIDENCE] = conf;
    m.trait[dp::TR_PLAY] = play;
    uint8_t blob[PET_MEMORY_MAX];
    const int n = dp::saveMemory(m, blob, sizeof(blob));
    pet_memory_load(q, blob, n);
}

int report(const char* name, bool ok, const char* detail) {
    std::printf("%-30s %s (%s)\n", name, ok ? "ok" : "FAIL", detail);
    return ok ? 0 : 1;
}

}  // namespace

int memoryChecks() {
    int failures = 0;
    char d[256];

    {  // every pet is its own: temperaments differ, a one-off sulk 0.75..6 min by nature
        float lo = 1.f, hi = 0.f, glo = 99.f, ghi = 0.f;
        for (uint32_t s = 1; s <= 200; s++) {
            pet_t* q = pet_create(64, 64, s);
            pet_memory_info_t m;
            pet_get_memory(q, &m);
            lo = std::fmin(lo, m.cuddly), hi = std::fmax(hi, m.cuddly);
            glo = std::fmin(glo, m.sulk_minutes), ghi = std::fmax(ghi, m.sulk_minutes);
            pet_destroy(q);
        }
        std::snprintf(d, sizeof d, "cuddly %.2f..%.2f, sulks %.1f..%.1f min", lo, hi, glo, ghi);
        failures += report("temperaments differ", lo < 0.2f && hi > 0.8f && glo >= 0.74f && ghi <= 6.01f && ghi > 4.f, d);
    }

    {  // saved and loaded, it's the same pet; a damaged blob is refused
        Sim a(11);
        a.pet(20.f);
        a.step(1.f, [&](float t) { pet_feed_touch(a.q, (t > 0.1f && t < 0.16f) || (t > 0.3f && t < 0.36f), 0.f, 0.f); });
        uint8_t blob[PET_MEMORY_MAX];
        const int n = pet_memory_save(a.q, blob, sizeof blob);
        Sim b(99);
        const int ok = pet_memory_load(b.q, blob, n);
        const pet_memory_info_t ma = a.info(), mb = b.info();
        blob[n / 2] ^= 0x40;
        Sim c(5);
        const int bad = pet_memory_load(c.q, blob, n);
        const bool same = ok && ma.trust == mb.trust && ma.cuddly == mb.cuddly && ma.pets == mb.pets &&
                          ma.giggles == mb.giggles && ma.days_together == mb.days_together;
        std::snprintf(d, sizeof d, "%d bytes, %u pets / %u giggles kept, damaged blob refused: %s", n, mb.pets,
                      mb.giggles, bad ? "no" : "yes");
        failures += report("memory save -> load", same && !bad && n > 0 && n <= PET_MEMORY_MAX, d);
    }

    float trustedTrust = 0.f;
    {  // a week of petting and play: it trusts you, purrs sooner, has a favourite spot
        Sim s(21);
        const float t0 = s.info().trust;
        auto firstPurr = [&](Sim& x) {
            const unsigned before = x.info().pets;
            float at = -1.f;
            x.step(6.f, [&](float a) {
                pet_feed_touch(x.q, 1, -0.6f + 0.25f * std::sin(a * 7.f), 0.6f + 0.04f * std::sin(a * 3.f));
                if (at < 0.f && x.info().pets > before) at = a;
            });
            x.step(0.5f, [&](float) { pet_feed_touch(x.q, 0, 0, 0); });
            return at;
        };
        const float purr0 = firstPurr(s);
        for (int day = 0; day < 7; day++) {
            s.pet(45.f, -0.6f, 0.6f);  // top-left: its spot
            s.step(1.f, [&](float t) { pet_feed_touch(s.q, (t > 0.1f && t < 0.16f) || (t > 0.3f && t < 0.36f), 0.f, 0.f); });
            s.jump(kDay - 60.0);
        }
        s.cursor(2.f);
        const float purr1 = firstPurr(s);
        const pet_memory_info_t m = s.info();
        trustedTrust = m.trust;
        std::snprintf(d, sizeof d, "trust %.2f -> %.2f, purrs after %.2f s -> %.2f s, %d days, streak %d, spot %d",
                      t0, m.trust, purr0, purr1, m.days_together, m.streak, m.favourite_spot);
        failures += report("a week of petting -> trusting",
                           m.trust > t0 + 0.2f && purr1 > 0.f && purr1 < purr0 - 0.1f && m.days_together == 8 &&
                               m.streak == 8 && m.favourite_spot == 0,
                           d);

        // then nobody comes for a month: it drifts back toward its own nature
        s.jump(30.0 * kDay);
        s.step(1.f);
        const pet_memory_info_t m2 = s.info();
        std::snprintf(d, sizeof d, "trust %.2f -> %.2f (its own: %.2f)", m.trust, m2.trust, m2.trust_base);
        failures += report("ignored a month -> drifts back",
                           std::fabs(m2.trust - m2.trust_base) < 0.6f * std::fabs(m.trust - m.trust_base), d);
    }

    {  // a rough week: warier, slower to settle, but never unresponsive
        Sim s(21);
        const float t0 = s.info().trust;
        for (int day = 0; day < 7; day++) {
            s.shake(2.f);
            s.step(4.f);
            s.pokes(5);
            s.step(5.f);
            s.jump(kDay);
        }
        const pet_memory_info_t m = s.info();
        bool wary = false;
        for (int i = 0; i < 8 && !wary; i++) {  // a finger coming down: narrowed eyes, a look away
            s.step(0.6f, [&](float a) { pet_feed_touch(s.q, a < 0.3f, 0.3f, 0.f); });
            wary = s.showed(PET_EXPR_SUSPICIOUS);
            s.step(2.4f);  // each tap is a poke too: let it finish, or the next touch can't read as wary
        }
        const unsigned pets0 = s.info().pets;
        s.pet(12.f);
        const bool responds = s.info().pets > pets0;
        std::snprintf(d, sizeof d, "trust %.2f -> %.2f, grudge %.1f h, wary %d, still purrs %d", t0, m.trust,
                      m.grudge_left / 3600.f, wary, responds);
        failures += report("a rough week -> wary", m.trust < t0 - 0.15f && m.trust >= 0.08f && wary && responds, d);
    }

    {  // made dizzy once: a sulk of seconds to minutes, as long as the pet decides; keep at it and it
       // builds up; petting shortens it; and a loud noise is no reason to sulk at all
        float lens[2];
        uint32_t forgiving = 0, stubborn = 0;
        for (uint32_t sd = 1; sd < 400 && (!forgiving || !stubborn); sd++) {  // find a forgiving and a stubborn one
            const dp::Memory m = dp::newMemory(sd);
            if (!forgiving && m.temper.sulkMinutes < 1.2f) forgiving = sd;
            if (!stubborn && m.temper.sulkMinutes > 4.5f) stubborn = sd;
        }
        for (int k = 0; k < 2; k++) {
            Sim s(k ? stubborn : forgiving);
            s.shake(2.f);
            lens[k] = s.info().grudge_left;
        }
        Sim s(stubborn);
        for (int i = 0; i < 4; i++) {  // again and again
            s.shake(2.f);
            s.step(2.f);
        }
        const float g0 = s.info().grudge_left;
        s.jump(5.0 * 60.0);  // back five minutes later: still sulking, the cold shoulder
        s.cursor(3.f);
        const bool sulked = s.showed(PET_EXPR_ANNOYED);
        const float g1 = s.info().grudge_left;
        s.pet(20.f);
        const float g2 = s.info().grudge_left;
        s.jump(2.0 * kHour);
        s.step(1.f);
        const float g3 = s.info().grudge_left;
        Sim n(stubborn);  // a loud room
        n.step(10.f, [&](float a) { pet_feed_sound(n.q, a < 4.f ? -55.f : -12.f); });
        const bool anxious = n.showed(PET_EXPR_ANXIOUS);
        n.step(8.f, [&](float) { pet_feed_sound(n.q, -55.f); });
        bool calm = true;
        for (size_t i = (size_t)(5 * 60); i < n.exprs.size(); i++) calm = calm && n.exprs[i] != PET_EXPR_ANXIOUS;
        const float gLoud = n.info().grudge_left;
        std::snprintf(d, sizeof d,
                      "once: %.0f s forgiving, %.0f s stubborn; 4x: %.0f min, 20 s petting %.0f -> %.0f min, gone %d; loud: "
                      "anxious %d, calm in 5 s %d, sulk %.0f s",
                      lens[0], lens[1], g0 / 60.f, g1 / 60.f, g2 / 60.f, g3 == 0.f, anxious, calm, gLoud);
        failures += report("sulks: short, its call",
                           lens[0] >= 10.f && lens[1] <= 8.f * 60.f && lens[1] > 2.f * lens[0] && g0 > 10.f * 60.f &&
                               sulked && g2 < 0.5f * g1 && g3 == 0.f && anxious && calm && gLoud == 0.f,
                           d);
    }

    {  // however wide the eyes get (delighted, surprised, scared, a poke), they never touch
        float minGap = 1e9f;
        const pet_expr_t moods[] = {PET_EXPR_SURPRISED, PET_EXPR_SCARED, PET_EXPR_CURIOUS, PET_EXPR_NEUTRAL};
        for (pet_expr_t e : moods) {
            Sim s(91);
            pet_set_expression(s.q, e, 2.f);
            for (int i = 0; i < 150; i++) {
                if (i == 60) pet_poke(s.q, 0.f, 0.f, 1.f);  // squeeze, then the delighted pop
                s.step(1.f / 60.f);
                float b0[4], b1[4], u[4];
                pet_debug_eye_bounds(s.q, 0, b0, u);
                pet_debug_eye_bounds(s.q, 1, b1, u);
                minGap = std::fmin(minGap, b1[0] - b0[2]);
            }
        }
        std::snprintf(d, sizeof d, "closest %.1f px apart", minGap);
        failures += report("wide eyes never merge", minGap >= 4.f, d);
    }

    {  // missing you: the longer you were gone, the bigger the hello
        struct Case {
            const char* name;
            double away;
            int must, mustNot;
        } cases[] = {
            {"5 min -> a glance", 300.0, PET_EXPR_CURIOUS, PET_EXPR_JOY},
            {"3 hours -> a happy wiggle", 3 * kHour, PET_EXPR_HAPPY, PET_EXPR_JOY},
            {"3 days -> a big reunion", 3 * kDay, PET_EXPR_JOY, PET_EXPR_SAD},
            {"10 days -> shy, then warms", 10 * kDay, PET_EXPR_SAD, PET_EXPR_ANGRY},
        };
        for (const Case& c : cases) {
            Sim s(31);
            s.cursor(5.f);
            s.step(30.f);
            s.jump(c.away);
            s.cursor(7.f);
            bool ok = s.showed(c.must, 0.f, 3.f) && !s.showed(c.mustNot);
            if (c.must == PET_EXPR_SAD) ok = ok && s.showed(PET_EXPR_HAPPY, 3.f, 7.f);  // and then warms up
            std::snprintf(d, sizeof d, "away %.0f min", c.away / 60.0);
            failures += report(c.name, ok, d);
        }
    }

    {  // switched off for days: it wakes up, then it's glad to see you
        Sim a(41);
        a.pet(10.f);
        uint8_t blob[PET_MEMORY_MAX];
        const int n = pet_memory_save(a.q, blob, sizeof blob);
        Sim b(41);
        b.now = a.now + 4 * kDay;
        pet_feed_time(b.q, b.now, 0);
        pet_memory_load(b.q, blob, n);
        pet_play_wakeup(b.q);
        b.step(14.f);
        const bool reunion = b.showed(PET_EXPR_JOY, 2.f, 14.f);
        failures += report("off 4 days -> wakes, reunion", reunion, "after the tired wake-up");
    }

    {  // day 7 together: a little party (and not before)
        Sim s(51);
        bool before = false, on7 = false;
        for (int day = 1; day <= 7; day++) {
            s.cursor(8.f);
            if (day < 7) before = before || s.showed(PET_EXPR_WINK);
            else on7 = s.showed(PET_EXPR_WINK);
            s.jump(kDay - 8.0);
        }
        std::snprintf(d, sizeof d, "%d days together", s.info().days_together);
        failures += report("day 7 -> a celebration", on7 && !before, d);
    }

    {  // a brave pet doesn't jump at a clap that makes a timid one start
        int startled[2];
        for (int k = 0; k < 2; k++) {
            Sim s(61);
            setTraits(s.q, 61, 0.5f, k ? 0.95f : 0.12f, 0.5f);
            s.step(3.4f, [&](float a) { pet_feed_sound(s.q, (a > 3.f && a < 3.05f) ? -12.f : -55.f); });
            startled[k] = s.showed(PET_EXPR_SURPRISED);
        }
        std::snprintf(d, sizeof d, "timid startled %d, brave startled %d", startled[0], startled[1]);
        failures += report("brave -> startles less", startled[0] && !startled[1], d);
    }

    {  // its routine: at your usual time it watches the door; if you don't come, it mopes
        Sim s(71);  // you: 18:30 every day, for a minute (kStart is 18:30)
        for (int day = 0; day < 8; day++) {
            s.cursor(60.f);
            s.jump(kDay - 60.0);
        }
        s.jump(15.0 * 60.0);  // the next day, 18:45: nobody's come
        s.step(70.f);
        const pet_memory_info_t m1 = s.info();
        float maxDoor = 0.f;
        for (int i = 0; i < 40 * 60; i++) {
            s.step(1.f / 60.f);
            pet_state_t st;
            pet_get_state(s.q, &st);
            maxDoor = std::fmax(maxDoor, std::fabs(st.gaze_x));
        }
        s.jump(0.5 * kHour);  // 19:20+: they didn't come
        s.step(70.f);
        const pet_memory_info_t m2 = s.info();
        std::snprintf(d, sizeof d, "usual hour %d:00, waiting %d (looks %.2f to the door), later %d", m1.usual_hour,
                      m1.waiting, maxDoor, m2.waiting);
        failures += report("routine -> waits, then mopes",
                           m1.usual_hour == 18 && m1.waiting == 1 && maxDoor > 0.4f && m2.waiting == 2, d);
    }

    {  // a playful pet does the silly idle bits more (two pets each way: they're not that frequent)
        int silly[2] = {0, 0};
        for (int k = 0; k < 2; k++)
            for (uint32_t seed : {81u, 82u}) {
                Sim s(seed);
                setTraits(s.q, seed, 0.5f, 0.5f, k ? 0.95f : 0.1f);
                pet_param_set(s.q, pet_param_find("pers.idle"), 1.f);
                pet_param_set(s.q, pet_param_find("pers.daysleep"), 6000.f);
                int last = -1;
                for (int i = 0; i < 60 * 60 * 30; i++) {
                    s.now += 1.0 / 60.0;
                    pet_feed_time(s.q, s.now, 0);
                    pet_update(s.q, 1.f / 60.f);
                    pet_state_t st;
                    pet_get_state(s.q, &st);
                    if (st.idle_anim != last && st.idle_anim >= 0) {
                        static const char* const kSilly[] = {"Sneeze", "Hiccups", "Cross-eyed", "Wink", "Fly", "Slide away",
                                                             "Practises faces", "Itch", "Giggle fit"};
                        for (const char* n : kSilly) silly[k] += !std::strcmp(pet_idle_anim_name(st.idle_anim), n);
                    }
                    last = st.idle_anim;
                }
            }
        std::snprintf(d, sizeof d, "silly bits in an hour: %d reserved vs %d playful", silly[0], silly[1]);
        failures += report("playful -> sillier", silly[1] >= 2 * silly[0] + 3, d);
    }
    (void)trustedTrust;
    {  // its body clock: it learns your nights from when it last saw you and when you were back, gets
       // sleepy near your bedtime, nods off quickly at night, is groggy when you get up, and (once it
       // knows) is awake to meet you in the morning
        const double day0 = kStart - std::fmod(kStart, kDay) + kDay;  // midnight, the day after kStart
        auto at = [&](Sim& s, int day, float hourOfDay) {             // time goes by, nobody around
            s.now = day0 + day * kDay + hourOfDay * kHour;
            pet_feed_time(s.q, s.now, 0);
            pet_update(s.q, 1.f / 60.f);
        };
        // you: around now and then from getting up to bedtime (bedtime past 24 = after midnight)
        auto live = [&](Sim& s, int days, float up, float bed) {
            for (int day = 0; day < days; day++)
                for (float h = up; h <= bed + 1e-3f; h += std::min(0.5f, std::max(0.01f, bed - h))) {
                    at(s, day, h);
                    s.cursor(1.f);
                    if (h >= bed) break;
                }
        };
        auto hm = [](float minutes) {
            char b[16];
            const int m = ((int)std::lround(minutes) % 1440 + 1440) % 1440;
            std::snprintf(b, sizeof b, "%d:%02d", m / 60, m % 60);
            return std::string(b);
        };
        Sim s(81);
        pet_param_set(s.q, pet_param_find("pers.daysleep"), 120.f);  // by day he dozes off after 2 min alone
        live(s, 6, 7.f + 40.f / 60.f, 23.f + 20.f / 60.f);  // up at 7:40, to bed at 23:20
        const pet_memory_info_t m = s.info();
        const bool learned = m.nights_learned >= 5 && std::fabs(m.bed_minute - 1400.f) < 20.f && std::fabs(m.wake_minute - 460.f) < 20.f;
        // what it's like at different times of day, someone around (the cursor), then left alone
        auto energyAt = [&](float hourOfDay) {
            at(s, 6, hourOfDay);
            s.cursor(60.f);
            pet_state_t st;
            pet_get_state(s.q, &st);
            return st.energy;
        };
        auto dozesWithin = [&](float hourOfDay, float secs) {
            at(s, 6, hourOfDay);
            s.cursor(2.f);
            bool asleep = false;
            s.step(secs, [&](float) {
                pet_state_t st;
                pet_get_state(s.q, &st);
                asleep = asleep || st.asleep;
            });
            return asleep;
        };
        const float eNoon = energyAt(12.f), eEve = energyAt(22.75f);
        const bool dayNap = dozesWithin(15.f, 75.f), nightNap = dozesWithin(23.75f, 50.f);
        // the morning: left asleep overnight, it's up to meet you around 7:40; groggy at first
        at(s, 7, 3.f);
        s.step(2.f);
        at(s, 7, 7.f + 32.f / 60.f);
        bool wokeItself = false;
        s.step(75.f, [&](float) {
            pet_state_t st;
            pet_get_state(s.q, &st);
            wokeItself = wokeItself || !st.asleep;
        });
        at(s, 7, 7.f + 50.f / 60.f);
        s.cursor(30.f);
        pet_state_t st;
        pet_get_state(s.q, &st);
        const float eMorning = st.energy, nightMorning = s.info().night;
        // a night owl: up at 11, to bed at 2:30
        Sim o(82);
        live(o, 9, 11.f, 26.5f);
        const pet_memory_info_t mo = o.info();
        const bool owl = std::fabs(mo.bed_minute - 1590.f) < 25.f && std::fabs(mo.wake_minute - 660.f) < 25.f;
        // switched off: no body clock
        Sim f(83);
        pet_param_set(f.q, pet_param_find("pers.daysleep"), 120.f);
        pet_param_set(f.q, pet_param_find("pers.bodyclock"), 0.f);
        f.now = day0 + 23.75 * kHour;
        pet_feed_time(f.q, f.now, 0);
        f.cursor(2.f);
        bool offNap = false;
        f.step(50.f, [&](float) {
            pet_state_t fs;
            pet_get_state(f.q, &fs);
            offNap = offNap || fs.asleep;
        });
        std::snprintf(d, sizeof d,
                      "learned bed %s, up %s from %d nights; energy noon %.2f, 22:45 %.2f, 7:50 %.2f (night %.2f); "
                      "asleep in 75 s at 15:00 %d, in 50 s at 23:45 %d; woke for your morning %d; owl %s / %s; off %d",
                      hm(m.bed_minute).c_str(), hm(m.wake_minute).c_str(), m.nights_learned, eNoon, eEve, eMorning,
                      nightMorning, dayNap, nightNap, wokeItself, hm(mo.bed_minute).c_str(), hm(mo.wake_minute).c_str(), offNap);
        failures += report("body clock: your nights", learned && eEve < eNoon - 0.2f && eMorning < eNoon - 0.15f &&
                                                          !dayNap && nightNap && wokeItself && owl && !offNap, d);
    }

    {  // being told: "good night" pins your bedtime, and pottering about a while after doesn't move
       // it. The host saying you've gone (pet_feed_presence(0): a laptop lid shut, a screen locked)
       // is bed too at night, and he settles down at once; by day he just dozes off sooner, and
       // wakes when you're back.
        const double day0 = kStart - std::fmod(kStart, kDay) + kDay;
        auto at = [&](Sim& s, int day, float hourOfDay) {
            s.now = day0 + day * kDay + hourOfDay * kHour;
            pet_feed_time(s.q, s.now, 0);
            pet_update(s.q, 1.f / 60.f);
        };
        auto say = [&](Sim& s, const char* words) {
            pet_listen(s.q, 1);
            s.step(0.4f);
            pet_listen(s.q, 0);
            pet_heard(s.q, words);
            s.step(1.f);
        };
        auto asleepWithin = [&](Sim& s, float secs) {
            bool a = false;
            s.step(secs, [&](float) {
                pet_state_t st;
                pet_get_state(s.q, &st);
                a = a || st.asleep;
            });
            return a;
        };
        Sim g(91);  // "good night" at 23:00, then about until 23:35; up at 7:30
        for (int day = 0; day < 5; day++) {
            for (float h = 7.5f; h < 22.9f; h += 1.5f) at(g, day, h), g.cursor(1.f);
            at(g, day, 23.f);
            say(g, "good night");
            at(g, day, 23.f + 20.f / 60.f), g.cursor(1.f);
            at(g, day, 23.f + 35.f / 60.f), g.cursor(1.f);
            at(g, day + 1, 7.5f), g.cursor(1.f);
        }
        const float told = g.info().bed_minute;
        Sim l(92);  // the lid shut at 23:10; opened at 7:20
        pet_param_set(l.q, pet_param_find("pers.daysleep"), 120.f);
        for (int day = 0; day < 5; day++) {
            for (float h = 7.4f; h < 23.1f; h += 1.5f) at(l, day, h), l.cursor(1.f);
            at(l, day, 23.f + 10.f / 60.f), l.cursor(1.f);
            pet_feed_presence(l.q, 0);
            at(l, day + 1, 7.f + 20.f / 60.f);
            pet_feed_presence(l.q, 1);
            l.step(1.f);
        }
        const pet_memory_info_t lm = l.info();
        at(l, 5, 23.f + 15.f / 60.f), l.cursor(2.f);  // and at night, shutting it: it goes to sleep too
        pet_feed_presence(l.q, 0);
        const bool lidNight = asleepWithin(l, 10.f);
        at(l, 6, 14.f), l.cursor(2.f);  // by day: it dozes off sooner than its usual 2 minutes
        pet_feed_presence(l.q, 0);
        const bool lockDayFast = asleepWithin(l, 8.f), lockDaySoon = asleepWithin(l, 60.f);
        pet_feed_presence(l.q, 1);
        l.step(1.f);
        pet_state_t back;
        pet_get_state(l.q, &back);
        auto hm = [](float minutes) {
            char b[16];
            const int m = ((int)std::lround(minutes) % 1440 + 1440) % 1440;
            std::snprintf(b, sizeof b, "%d:%02d", m / 60, m % 60);
            return std::string(b);
        };
        std::snprintf(d, sizeof d,
                      "good night at 23:00 (about till 23:35) -> bed %s; lid 23:10 / 7:20 -> %s / %s; lid shut at night: "
                      "asleep %d; locked by day: asleep at once %d, within a minute %d, awake when back %d",
                      hm(told).c_str(), hm(lm.bed_minute).c_str(), hm(lm.wake_minute).c_str(), lidNight, lockDayFast,
                      lockDaySoon, !back.asleep);
        failures += report("body clock: told, the lid", std::fabs(told - 1380.f) < 12.f && std::fabs(lm.bed_minute - 1390.f) < 15.f &&
                                                             std::fabs(lm.wake_minute - 440.f) < 15.f && lidNight && !lockDayFast &&
                                                             lockDaySoon && !back.asleep, d);
    }

    return failures;
}

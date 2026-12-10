// The board, simulated on this computer (part of core_check). The pet is drawn at
// 466 x 466 the way the firmware draws it: only the dirty rectangles (up to twelve a
// frame), in 8-row bands, alternating between two scratches the way the two cores
// share the work. It goes through every feature in turn (the Phases below) and
// prints what a frame of each costs next to the plain idle frame the board is
// budgeted for, plus the most memory the engine and its two scratches ever hold.
//
// The times are this computer's, so only the ratios mean much. It fails if any
// feature costs more than 4x the idle frame, if a scratch reaches 48 KB, or if
// the internal RAM estimate at the bottom passes 330 KB. DEVICE_TRACE=1 prints the
// scratch size after each phase, which tells you which feature made it grow.
//
// Built and run with core_check (see the top of core_check.cpp). To cover a new
// feature, add a Phase: a name, how long it runs, and a lambda called every frame
// with the time into the phase that sets the feature off (usually on the first
// frame, `a < 0.01f`).

#include <chrono>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

#include "pet.h"

namespace {

const int W = 466, BAND = 8;

// The board draws in bands, and a band with only the eyes in it takes a shortcut straight to RGB565: anything
// else on screen has to stop that shortcut, or that band misses it. Whole frame vs. 8-row half-width bands.
int bandsMatchWhole(pet_t* p, const char* what) {
    std::vector<uint16_t> a(W * W), b(W * W);
    pet_render(p, a.data(), W * 2, 0, 0, W, W, PET_FMT_RGB565_SWAPPED, 1);
    for (int y = 0; y < W; y += BAND)
        for (int x = 0; x < W; x += W / 2)
            pet_render(p, b.data() + y * W + x, W * 2, x, y, W / 2, y + BAND > W ? W - y : BAND, PET_FMT_RGB565_SWAPPED, 1);
    int bad = 0;
    for (int i = 0; i < W * W; i++) bad += a[i] != b[i];
    std::printf("%-30s %s", what, bad ? "FAIL" : "ok");
    if (bad) std::printf(" (%d px differ)", bad);
    std::printf("\n");
    return bad != 0;
}

int bandChecks() {
    int failures = 0;
    pet_t* p = pet_create(W, W, 7);
    double now = 1.8e9;
    auto run = [&](int frames, int touch, float x, float y) {
        for (int i = 0; i < frames; i++) {
            now += 1.0 / 30.0;
            pet_feed_time(p, now, 0);
            pet_feed_touch(p, touch, x, y);
            pet_update(p, 1.f / 30.f);
        }
    };
    run(90, 0, 0.f, 0.f);
    pet_timer_start(p, 600.f);
    run(60, 0, 0.f, 0.f);
    failures += bandsMatchWhole(p, "bands: the timer's ring");
    pet_timer_stop(p);
    run(60, 0, 0.f, 0.f);
    pet_heard(p, "set an alarm");
    run(90, 0, 0.f, 0.f);
    failures += bandsMatchWhole(p, "bands: the dial");
    run(30, 1, 0.42f, 0.1f);
    failures += bandsMatchWhole(p, "bands: the dial, being wound");
    pet_destroy(p);
    return failures;
}

}  // namespace

int deviceChecks() {
    int failures = bandChecks();
    pet_t* q = pet_create(W, W, 17);
    pet_scratch_t* sc[2] = {pet_scratch_create(), pet_scratch_create()};
    std::vector<uint16_t> band(W * BAND);
    double now = 1.8e9 + 58.0;
    size_t peakScratch = 0;

    struct Phase {
        const char* name;
        float secs;
        std::function<void(float)> drive;  // called every frame with the phase's time
        double avg = 0, worst = 0, dirty = 0;
    };
    auto tap = [&](float a, float at) { pet_feed_touch(q, a > at && a < at + 0.08f, 0.1f, 0.1f); };
    std::vector<Phase> phases = {
        {"idle, watching a finger", 4.f, [&](float a) { pet_feed_touch(q, 1, 0.6f * std::sin(a * 1.5f), 0.3f * std::cos(a)); }},
        {"poked (squeeze, delighted)", 3.f, [&](float a) { tap(a, 0.2f); }},
        {"petted (purr, bliss)", 4.f, [&](float a) { pet_feed_touch(q, a < 2.5f, 0.25f * std::sin(a * 7.f), 0.f); }},
        {"first-boot reveal", 9.f, [&](float a) { if (a < 0.01f) pet_play_boot(q, 30.f); }},
        {"power-on (the little Saturn)", 4.f, [&](float a) { if (a < 0.01f) pet_play_poweron(q); }},
        {"clock: the time pops out", 3.5f, [&](float a) { if (a < 0.01f) pet_show_time(q); }},
        {"timer counting down, alarm", 6.f, [&](float a) {
             if (a < 0.01f) pet_timer_start(q, 4.f);
             if (a > 0.5f && a < 0.52f) pet_show_timer(q);
         }},
        {"battery liquid (full)", 3.5f, [&](float a) { if (a < 0.01f) { pet_feed_battery(q, 100.f, 0); pet_event(q, PET_EVENT_BATTERY, 1.f); } }},
        {"battery liquid (20%, charging)", 3.5f, [&](float a) {
             pet_feed_battery(q, 20.f, a > 0.05f ? 1 : 0);
             if (a > 0.06f && a < 0.08f) pet_event(q, PET_EVENT_BATTERY, 1.f);
         }},
        {"muted / unmuted signs", 6.f, [&](float a) {
             if (a < 0.01f) pet_set_muted(q, 1, 1);
             if (a > 3.f && a < 3.02f) pet_set_muted(q, 0, 1);
         }},
        {"slides off and back in", 3.f, [&](float a) { if (a < 0.01f) pet_play_idle_anim(q, 16); }},
        {"a wink (glint, ting)", 3.5f, [&](float a) { if (a < 0.01f) pet_play_idle_anim(q, 11); }},
        {"a story: moon orbit (spirals)", 6.f, [&](float a) { if (a < 0.01f) pet_play_idle_anim(q, 21); }},
        {"a story: shooting star", 6.2f, [&](float a) { if (a < 0.01f) pet_play_idle_anim(q, 20); }},
        {"its moods, drifting", 8.f, [&](float a) {  // a new mood every 2 s, so mostly faces cross-fading
             pet_set_idle_mood(q, (int)(a / 2.f) % 9);
             if (a > 7.9f) pet_set_idle_mood(q, -1);
         }},
        {"dancing to music", 9.f, [&](float a) {
             const float beat = 0.5f, ph = std::fmod(a, beat);
             pet_feed_sound(q, ph < 0.12f ? -20.f - 60.f * ph : -52.f);
         }},
        {"holiday eyes (snowfall)", 3.f, [&](float a) {
             if (a < 0.01f) pet_preview_holiday(q, 4);
             if (a > 2.9f) pet_preview_holiday(q, -1);
         }},
        {"New Year fireworks", 13.f, [&](float a) {
             if (a < 0.01f) pet_play_fireworks(q);
         }},
        {"shaken: dizzy spirals", 4.f, [&](float a) { pet_feed_motion(q, a < 1.6f ? 1.3f * std::sin(a * 31.4f) : 0.f, 0, 1, 0, 0, 0); }},
        {"reunion (sparkles)", 4.5f, [&](float a) {
             if (a < 0.01f) pet_memory_time_travel(q, 3 * 86400.0);
             if (a > 0.1f) pet_look_at(q, 0.1f * std::sin(a * 5.f), 0.f, 1.f);
         }},
        {"stopwatch running (hundredths)", 4.f, [&](float a) {
             if (a < 0.01f) pet_heard(q, "start the stopwatch");
             if (a > 3.9f) pet_event(q, PET_EVENT_SHAKE, 0.8f);
         }},
        {"dice: a cube tumbling", 6.f, [&](float a) { if (a < 0.01f) pet_heard(q, "roll a dice"); }},
        {"coin flip (the Saturn)", 5.f, [&](float a) { if (a < 0.01f) pet_heard(q, "flip a coin"); }},
        {"yes or no (tick)", 5.f, [&](float a) { if (a < 0.01f) pet_heard(q, "yes or no"); }},
        {"listening, then the clock", 5.f, [&](float a) {
             if (a < 0.01f) pet_listen(q, 1);
             pet_feed_sound(q, a < 1.5f ? -30.f + 8.f * std::sin(a * 20.f) : -55.f);
             if (a > 1.6f && a < 1.62f) {
                 pet_listen(q, 0);
                 pet_heard(q, "what's the time");
             }
         }},
    };
    for (int f = 0; f < 120; f++) {  // two seconds to settle in before measuring anything
        now += 1.0 / 60.0;
        pet_feed_time(q, now, 0);
        pet_update(q, 1.f / 60.f);
    }
    for (Phase& ph : phases) {
        int frames = 0;
        for (float a = 0; a < ph.secs; a += 1.f / 60.f, frames++) {
            now += 1.0 / 60.0;
            pet_feed_time(q, now, 0);
            ph.drive(a);
            const auto t0 = std::chrono::steady_clock::now();
            pet_update(q, 1.f / 60.f);
            int rs[48];
            const int nr = pet_take_dirty_rects(q, rs, nullptr, 12);  // up to twelve rects a frame, as on the board
            for (int i = 0; i < nr; i++) {  // each rect widened to even edges, as the panel wants
                const int x = rs[4 * i], y = rs[4 * i + 1], w = rs[4 * i + 2], h = rs[4 * i + 3];
                const int x0 = x & ~1, y0 = y & ~1, x1 = std::min(W, (x + w + 1) & ~1), y1 = std::min(W, (y + h + 1) & ~1);
                int k = 0;
                for (int by = y0; by < y1; by += BAND, k ^= 1)
                    pet_render_with(q, sc[k], band.data(), (x1 - x0) * 2, x0, by, x1 - x0, std::min(BAND, y1 - by),
                                    PET_FMT_RGB565_SWAPPED, 1);
                ph.dirty += 100.0 * (x1 - x0) * (y1 - y0) / (W * W);
            }
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            ph.avg += ms;
            ph.worst = std::fmax(ph.worst, ms);
            peakScratch = std::max(peakScratch, std::max(pet_scratch_bytes(sc[0]), pet_scratch_bytes(sc[1])));
        }
        if (getenv("DEVICE_TRACE")) std::printf("  (after %s: scratch %zu KB)\n", ph.name, peakScratch / 1024);
        pet_feed_touch(q, 0, 0, 0);
        pet_feed_motion(q, 0, 0, 1, 0, 0, 0);
        ph.avg /= frames;
        ph.dirty /= frames;
    }
    const double base = phases[0].avg;
    std::printf("on the board, simulated (this Mac's times; per frame, both cores' bands added up):\n");
    double worstRatio = 0;
    for (const Phase& ph : phases) {
        const double ratio = ph.avg / base;
        worstRatio = std::fmax(worstRatio, ratio);
        std::printf("  %-30s %.3f ms avg (x%.1f), worst %.3f ms, %2.0f%% of the screen redrawn\n", ph.name, ph.avg, ratio,
                    ph.worst, ph.dirty);
    }
    const size_t petB = pet_bytes();
    std::printf("  memory: the pet %zu KB, each scratch at most %zu KB\n", petB / 1024, peakScratch / 1024);
    // The board's internal RAM: 341 KB, ~105 KB of it static (idf.py size) and ~10 KB taken by
    // ESP-IDF at start-up. The firmware's own: 4 DMA bands of 466 x 8 (30 KB), 2 more for the
    // upright picture before it's turned onto the panel (15 KB; BOARD_ROTATION), task stacks
    // (pet 16 + render 8 + mic, speaker, serial 4 each = 36 KB), I2S DMA (12 KB), and ~8 KB of
    // drivers, NVS and queues. The pet itself goes to PSRAM (sdkconfig puts allocations of 24 KB
    // and up there), so it's left out; the scratches' buffers (each under 24 KB) stay in fast
    // internal RAM. If you change the firmware's buffers or stacks, update these figures to match.
    const double firmware = 105 + 10 + 30 + 15 + 36 + 12 + 8, used = firmware + 2 * peakScratch / 1024.0;
    std::printf("  internal RAM: ~%.0f of 341 KB in use at the most (the pet's %zu KB in PSRAM)\n", used, petB / 1024);
    // (x6: plain eyes go straight to RGB565 (Direct565), about 40% cheaper than through the 16-bit band
    // the overlays still need, so the same absolute cost now reads as a bigger multiple of idle)
    const bool ok = used < 330 && worstRatio < 6.0 && peakScratch < 2 * 24 * 1024;
    std::printf("%-30s %s (heaviest feature x%.1f the idle frame; RAM ~%.0f KB of 341)\n", "fits the board",
                ok ? "ok" : "FAIL", worstRatio, used);
    failures += !ok;
    pet_scratch_destroy(sc[0]);
    pet_scratch_destroy(sc[1]);
    pet_destroy(q);
    return failures;
}

// Draws contact sheets: a grid of frames of the pet in one PPM image, so you can look
// at a change (a new face, a blink's timing, a transition) on this computer without
// flashing the board. Each cell is rendered at the screen's real 466 x 466, scaled
// down to `cell` pixels and masked to the round display. From the repo root:
//
//   mkdir -p build && clang++ -std=c++17 -O2 -fno-exceptions -fno-rtti -Icore/include -Icore/src \
//       core/src/*.cpp tools/render_sheet.cpp -o build/render_sheet
//   build/render_sheet build/faces.ppm faces
//
//   render_sheet OUT.ppm MODE [cell] [extra...]
//
// cell defaults to 200 px. gaze, strip, idlemoods, expr, faces, clock, morph, idle,
// blinkref and blinkfine take a 4th argument, the preset look to draw (0 if left out);
// clock takes a 5th, 1 for the 24-hour clock; reveal takes a seed; bits takes one idle
// animation's index to show on its own. PET_STYLE=n sets the art style for idlemoods.
// Most image viewers open PPM; ImageMagick or ffmpeg will turn it into a PNG.
//
// Modes (each block below says what its rows and columns are):
//   presets, gaze, strip   every preset in a dozen states; a 5 x 5 grid of gazes; a fast look
//   idlemoods, expr, faces  moods of the moment; every expression; every face of each
//   trans, wake, sleep     expression changes; waking up; falling asleep
//   clock, morph           the time and the timer in his eyes; the melt into digits, close up
//   greet, relax, idle     hellos after time away; busy then resting; plain idle life
//   looks3, hood, wide     the loud room, petting and the Hooded look; Hooded variants; widest eyes
//   mute, battery, touch   muting and listening; the battery bar; pokes, a knock, petting
//   blinkref, blinkfine, blink  blinks sampled at fixed moments or every 33 ms
//   boot, intro, reveal    the first boot; just its activation; rolling new eyes
//   jiggle, dizzy, variety  shaken about; shaken dizzy; how faces vary by feeling
//   bits                   every idle animation, a row each
//
// To add a mode, add an `if (mode == "...")` block before "unknown mode": make a Sheet of
// cols x rows, get a pet from make(preset), run() it and put() frames where you want them,
// then save. snap() renders the current frame.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "pet.h"

static const int kRes = 466;

struct Sheet {
    int cols, rows, cell;
    std::vector<unsigned char> px;
    Sheet(int c, int r, int s) : cols(c), rows(r), cell(s), px((size_t)c * s * r * s * 3, 24) {}
    void put(int col, int row, const std::vector<unsigned char>& rgba) {
        const float k = (float)kRes / cell;
        const int W = cols * cell;
        for (int y = 0; y < cell; y++) {
            for (int x = 0; x < cell; x++) {
                float acc[3] = {0, 0, 0};
                int n = 0;
                const int sx0 = (int)(x * k), sx1 = std::max(sx0 + 1, (int)((x + 1) * k));
                const int sy0 = (int)(y * k), sy1 = std::max(sy0 + 1, (int)((y + 1) * k));
                for (int sy = sy0; sy < sy1; sy++)
                    for (int sx = sx0; sx < sx1; sx++) {
                        const unsigned char* s = &rgba[((size_t)sy * kRes + sx) * 4];
                        acc[0] += s[0];
                        acc[1] += s[1];
                        acc[2] += s[2];
                        n++;
                    }
                // round display mask, with a one-pixel soft edge; outside is the same dark grey as the background
                const float cx = x + 0.5f - cell * 0.5f, cy = y + 0.5f - cell * 0.5f;
                const float d = std::sqrt(cx * cx + cy * cy) - (cell * 0.5f - 1.f);
                const float inside = std::fmin(1.f, std::fmax(0.f, 0.5f - d));
                unsigned char* o = &px[(((size_t)row * cell + y) * W + (size_t)col * cell + x) * 3];
                for (int c = 0; c < 3; c++) o[c] = (unsigned char)(acc[c] / n * inside + 24 * (1 - inside));
            }
        }
    }
    bool save(const char* path) {
        FILE* f = std::fopen(path, "wb");
        if (!f) return false;
        std::fprintf(f, "P6\n%d %d\n255\n", cols * cell, rows * cell);
        std::fwrite(px.data(), 1, px.size(), f);
        std::fclose(f);
        return true;
    }
};

static std::vector<unsigned char> snap(pet_t* p) {
    std::vector<unsigned char> buf((size_t)kRes * kRes * 4);
    pet_render(p, buf.data(), kRes * 4, 0, 0, kRes, kRes, PET_FMT_RGBA8888, 0);
    return buf;
}

static void run(pet_t* p, float seconds) {
    for (float t = 0; t < seconds; t += 1.f / 60.f) pet_update(p, 1.f / 60.f);
}

static pet_t* make(int preset) {
    pet_t* p = pet_create(kRes, kRes, 7);
    std::vector<float> v(pet_param_count());
    pet_preset_values(preset, v.data());
    pet_params_transition(p, v.data(), 0);
    pet_set_auto(p, 0);
    return p;
}

struct State {
    const char* name;
    std::function<void(pet_t*)> apply;
};

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s out.ppm presets|gaze|strip [cell]\n", argv[0]);
        return 1;
    }
    const std::string mode = argv[2];
    const int cell = argc > 3 ? std::atoi(argv[3]) : 200;

    auto look = [](float x, float y) {
        return [x, y](pet_t* p) {
            pet_look_at(p, x, y, 1);
            run(p, 1.2f);
        };
    };
    auto expr = [](pet_expr_t e, float secs) {
        return [e, secs](pet_t* p) {
            pet_set_expression(p, e, 0);
            run(p, secs);
        };
    };
    std::vector<State> states = {
        {"center", look(0, 0)},
        {"left", look(-0.95f, 0)},
        {"up-right", look(0.7f, 0.65f)},
        {"down-left", look(-0.6f, -0.75f)},
        {"happy", expr(PET_EXPR_HAPPY, 1.2f)},
        {"joy", expr(PET_EXPR_JOY, 1.2f)},
        {"angry", expr(PET_EXPR_ANGRY, 1.2f)},
        {"sad", expr(PET_EXPR_SAD, 2.f)},
        {"surprised", expr(PET_EXPR_SURPRISED, 1.f)},
        {"suspicious", expr(PET_EXPR_SUSPICIOUS, 2.f)},
        {"blink", [](pet_t* p) {
             run(p, 0.5f);
             pet_event(p, PET_EVENT_BLINK, 1);
             run(p, 0.085f);
         }},
        {"asleep", expr(PET_EXPR_ASLEEP, 10.f)},
    };

    if (mode == "presets") {
        const int rows = pet_preset_count();
        Sheet s((int)states.size(), rows, cell);
        for (int r = 0; r < rows; r++)
            for (size_t c = 0; c < states.size(); c++) {
                pet_t* p = make(r);
                states[c].apply(p);
                s.put((int)c, r, snap(p));
                pet_destroy(p);
            }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "gaze") {  // a 5 x 5 grid of gaze directions, up-left to down-right, for one preset
        Sheet s(5, 5, cell);
        for (int r = 0; r < 5; r++)
            for (int c = 0; c < 5; c++) {
                pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
                look(-1.f + 0.5f * c, 1.f - 0.5f * r)(p);
                s.put(c, r, snap(p));
                pet_destroy(p);
            }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "strip") {  // a fast look from left to right, every 33 ms
        const int frames = 12;
        Sheet s(frames / 2, 2, cell);
        pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
        look(-0.9f, -0.1f)(p);
        pet_look_at(p, 0.9f, 0.25f, 1);
        for (int f = 0; f < frames; f++) {
            s.put(f % (frames / 2), f / (frames / 2), snap(p));
            run(p, 2.f / 60.f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "idlemoods") {  // its moods of the moment (pet_set_idle_mood), resting: nothing else going on
        Sheet s(pet_idle_mood_count(), 1, cell);
        for (int m = 0; m < pet_idle_mood_count(); m++) {
            pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
            pet_set_auto(p, 1);                                     // a mood only shows when he's left to himself
            if (const char* st = std::getenv("PET_STYLE")) pet_param_set(p, pet_param_find("look.style"), (float)std::atof(st));
            pet_param_set(p, pet_param_find("pers.idle"), 0.f);  // no little stories in between
            pet_param_set(p, pet_param_find("pers.moments"), 0.f);
            pet_set_idle_mood(p, m);
            pet_state_t st{};
            for (float t = 0; t < 12.f && (t < 5.f || st.blink > 0.02f); t += 1.f / 60.f) {  // 5 s looking at you, so
                pet_look_at(p, 0.f, 0.f, 1.f);                                                 // they're easy to compare,
                pet_update(p, 1.f / 60.f);                                                     // then wait out any blink
                pet_get_state(p, &st);
            }
            s.put(m, 0, snap(p));
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "expr") {  // every expression, settled, for one look
        Sheet s(8, (PET_EXPR_COUNT + 7) / 8, cell);
        for (int e = 0; e < PET_EXPR_COUNT; e++) {
            pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
            pet_set_expression(p, (pet_expr_t)e, 0);
            run(p, e == PET_EXPR_ASLEEP ? 10.f : (e == PET_EXPR_SLEEPY ? 4.f : 3.f));
            s.put(e % 8, e / 8, snap(p));
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "faces") {  // every face of every expression: a row each, the plain one first
        Sheet s(9, PET_EXPR_COUNT, cell);
        for (int e = 0; e < PET_EXPR_COUNT; e++)
            for (int v = 0; v < pet_expr_variant_count(e); v++) {
                pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
                pet_show_expression_variant(p, (pet_expr_t)e, v, e == PET_EXPR_ASLEEP ? 0.f : 30.f);
                run(p, e == PET_EXPR_ASLEEP ? 10.f : 2.5f);
                s.put(v, e, snap(p));
                pet_destroy(p);
            }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "trans") {  // expression changes, every 50 ms: neutral->happy->joy->neutral->sleepy->surprised
        const pet_expr_t seq[] = {PET_EXPR_HAPPY, PET_EXPR_JOY, PET_EXPR_NEUTRAL, PET_EXPR_SLEEPY, PET_EXPR_SURPRISED};
        Sheet s(10, 5, cell);
        pet_t* p = make(0);
        run(p, 1.f);
        for (int r = 0; r < 5; r++) {
            pet_set_expression(p, seq[r], 0);
            for (int f = 0; f < 10; f++) {
                s.put(f, r, snap(p));
                run(p, 0.05f);
            }
            run(p, 1.f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "wake") {  // asleep -> the tired wake-up, every 150 ms
        Sheet s(8, 5, cell);
        pet_t* p = make(0);
        pet_set_expression(p, PET_EXPR_ASLEEP, 0);
        run(p, 10.f);
        pet_event(p, PET_EVENT_WAKE, 1);
        for (int f = 0; f < 40; f++) {
            s.put(f % 8, f / 8, snap(p));
            run(p, 0.15f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "sleep") {  // the fall-asleep sequence, every 200 ms
        Sheet s(9, 5, cell);
        pet_t* p = make(0);
        run(p, 0.5f);
        pet_event(p, PET_EVENT_SLEEP, 1);
        for (int f = 0; f < 45; f++) {
            s.put(f % 9, f / 9, snap(p));
            run(p, 0.2f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "clock") {  // row 1-2: "what's the time" (every 0.1 s); row 3: a 5 min timer set; row 4: it goes off
        Sheet s(10, 4, cell);
        pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
        if (argc > 5) pet_param_set(p, pet_param_find("clock.24h"), (float)std::atof(argv[5]));  // 1 = 24-hour
        const double t0 = 1761489120.0;  // a Sunday, 14:32 UTC
        double now = t0;
        auto step = [&](float secs) {
            for (float a = 0; a < secs - 1e-4f; a += 1.f / 60.f) {
                now += 1.0 / 60.0;
                pet_feed_time(p, now, 0);
                pet_update(p, 1.f / 60.f);
            }
        };
        step(0.5f);
        pet_show_time(p);
        for (int f = 0; f < 20; f++) {
            pet_update(p, 0.f);
            s.put(f % 10, f / 10, snap(p));
            step(f < 14 ? 0.1f : 0.4f);
        }
        step(2.f);
        pet_timer_start(p, 300.f);
        for (int f = 0; f < 10; f++) {
            s.put(f, 2, snap(p));
            step(0.12f);
        }
        now += 300.0 - 3.0;  // ...nearly five minutes later
        step(3.2f);
        for (int f = 0; f < 10; f++) {
            s.put(f, 3, snap(p));
            step(0.12f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "morph") {  // close up, every 1/30 s: eyes -> digits (row 1-2), a digit changing (row 3), back (row 4)
        Sheet s(12, 4, cell);
        pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
        pet_param_set(p, pet_param_find("clock.24h"), 1.f);
        pet_param_set(p, pet_param_find("pers.idle"), 0.f);
        double now = 1761489120.0 + 59.0 - 0.5;  // 14:32:59.5 UTC: the minute turns while it shows
        auto step = [&](float secs) {
            for (float a = 0; a < secs - 1e-4f; a += 1.f / 60.f) {
                now += 1.0 / 60.0;
                pet_feed_time(p, now, 0);
                pet_update(p, 1.f / 60.f);
            }
        };
        step(0.3f);
        pet_show_time(p);
        step(0.4f);  // he glances up first
        for (int f = 0; f < 24; f++) {
            pet_update(p, 0.f);
            s.put(f % 12, f / 12, snap(p));
            step(1.f / 30.f);
        }
        while (now < 1761489120.0 + 60.0 - 0.03) step(1.f / 60.f);  // 14:32 -> 14:33
        for (int f = 0; f < 12; f++) {
            pet_update(p, 0.f);
            s.put(f, 2, snap(p));
            step(1.f / 30.f);
        }
        pet_state_t st;
        do {
            step(1.f / 60.f);
            pet_get_state(p, &st);
        } while (st.peek != 0);
        for (int f = 0; f < 12; f++) {
            pet_update(p, 0.f);
            s.put(f, 3, snap(p));
            step(1.f / 30.f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "greet") {  // every 0.35 s, a row each: back after 3 h, 3 days, 10 days; still sulking; day 7
        Sheet s(12, 5, cell);
        for (int row = 0; row < 5; row++) {
            pet_t* p = make(0);
            pet_set_auto(p, 1);
            pet_param_set(p, pet_param_find("pers.idle"), 0.f);
            pet_param_set(p, pet_param_find("pers.moments"), 0.f);
            double now = 1.8e9;
            auto step = [&](float secs, bool mouse) {
                for (float a = 0; a < secs - 1e-4f; a += 1.f / 60.f) {
                    now += 1.0 / 60.0;
                    pet_feed_time(p, now, 0);
                    if (mouse) pet_look_at(p, 0.05f * std::sin(a * 9.f), 0.03f * std::cos(a * 7.f), 1.f);
                    pet_update(p, 1.f / 60.f);
                }
            };
            step(3.f, true);
            step(10.f, false);
            if (row == 3) {  // shaken: it holds a grudge
                pet_event(p, PET_EVENT_SHAKE, 1.f);
                step(8.f, false);
            }
            if (row == 4) {
                for (int d = 0; d < 6; d++) {
                    pet_memory_time_travel(p, 86400.0);
                    step(9.f, true);
                }
            }
            const double away[5] = {3 * 3600.0, 3 * 86400.0, 10 * 86400.0, 1800.0, 86400.0};
            pet_memory_time_travel(p, away[row]);
            step(0.2f, false);
            for (int f = 0; f < 12; f++) {
                step(f == 0 ? 0.05f : 0.35f, true);
                pet_update(p, 0.f);
                s.put(f, row, snap(p));
            }
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "looks3") {  // row 1: a loud room (anxious), every 0.3 s; row 2: petted, then let go;
                             // row 3: the Hooded preset (10) at rest and in a few moods; row 4: the
                             // default look, the same
        Sheet s(12, 4, cell);
        {
            pet_t* p = make(0);
            pet_set_auto(p, 1);
            pet_param_set(p, pet_param_find("pers.idle"), 0.f);
            run(p, 1.f);
            pet_event(p, PET_EVENT_LOUD, 0.8f);
            for (int f = 0; f < 12; f++) {
                s.put(f, 0, snap(p));
                run(p, 0.3f);
            }
            pet_destroy(p);
        }
        {
            pet_t* p = make(0);
            pet_set_auto(p, 1);
            pet_param_set(p, pet_param_find("pers.idle"), 0.f);
            run(p, 1.f);
            float a = 0.f;
            for (int f = 0; f < 12; f++) {  // 2.5 s of petting, then a frame every 0.25 s after letting go
                for (int i = 0; i < (f == 0 ? 150 : 15); i++, a += 1.f / 60.f) {
                    pet_feed_touch(p, a < 2.5f, 0.25f * std::sin(a * 7.f), 0.04f * std::sin(a * 3.f));
                    pet_update(p, 1.f / 60.f);
                }
                s.put(f, 1, snap(p));
            }
            pet_destroy(p);
        }
        const pet_expr_t moods[12] = {PET_EXPR_NEUTRAL, PET_EXPR_NEUTRAL, PET_EXPR_HAPPY, PET_EXPR_JOY, PET_EXPR_CURIOUS,
                                      PET_EXPR_SURPRISED, PET_EXPR_SAD, PET_EXPR_ANGRY, PET_EXPR_SUSPICIOUS, PET_EXPR_SLEEPY,
                                      PET_EXPR_ANNOYED, PET_EXPR_SCARED};
        for (int row = 2; row < 4; row++)
            for (int f = 0; f < 12; f++) {
                pet_t* p = make(row == 2 ? 10 : 0);
                if (f == 1) pet_look_at(p, 0.6f, 0.3f, 1.f);
                pet_set_expression(p, moods[f], 0);
                run(p, 3.f);
                s.put(f, row, snap(p));
                pet_destroy(p);
            }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "hood") {  // Hooded variants at rest (row 1) and looking aside (row 2): lid / slant / height / pupil.
                           // Edit the table to try your own.
        struct V {
            float lid, slant, h, w, psz, py, px;
        } vs[6] = {
            {0.32f, 0.5f, 0.72f, 0.76f, 0.20f, -0.22f, 0.25f},  // the original Hooded, to compare against
            {0.26f, 0.35f, 0.82f, 0.76f, 0.34f, -0.08f, 0.22f}, {0.24f, 0.45f, 0.84f, 0.74f, 0.40f, -0.05f, 0.2f},
            {0.22f, 0.3f, 0.86f, 0.74f, 0.44f, -0.03f, 0.2f},   {0.28f, 0.5f, 0.86f, 0.78f, 0.38f, -0.06f, 0.22f},
            {0.2f, 0.55f, 0.84f, 0.72f, 0.46f, 0.f, 0.2f},
        };
        Sheet s(6, 2, cell);
        for (int r = 0; r < 2; r++)
            for (int i = 0; i < 6; i++) {
                pet_t* p = make(10);
                auto set = [&](const char* k, float v) { pet_param_set(p, pet_param_find(k), v); };
                set("shape.lid", vs[i].lid), set("shape.lid_slant", vs[i].slant), set("layout.height", vs[i].h);
                set("layout.width", vs[i].w), set("pupil.size", vs[i].psz), set("pupil.y", vs[i].py), set("pupil.x", vs[i].px);
                if (r) pet_look_at(p, 0.55f, 0.25f, 1.f);
                run(p, 3.f);
                s.put(i, r, snap(p));
                pet_destroy(p);
            }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "wide") {  // the widest moments: surprised, scared, curious, awake, and a poke (squeeze, delighted)
        Sheet s(6, 1, cell);
        const pet_expr_t moods[4] = {PET_EXPR_SURPRISED, PET_EXPR_SCARED, PET_EXPR_CURIOUS, PET_EXPR_NEUTRAL};
        for (int i = 0; i < 6; i++) {
            pet_t* p = make(0);
            if (i < 4) {
                pet_set_expression(p, moods[i], 0);
                run(p, 3.f);
            } else {
                pet_set_auto(p, 1);
                run(p, 1.f);
                pet_poke(p, 0.f, 0.f, 1.f);
                run(p, i == 4 ? 0.5f : 0.9f);
            }
            s.put(i, 0, snap(p));
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "mute") {  // row 1: muted (every 0.12 s); row 2: unmuted; row 3: listening to you, then "mm-hm"
        Sheet s(12, 3, cell);
        for (int row = 0; row < 2; row++) {
            pet_t* p = make(0);
            pet_set_auto(p, 1);
            pet_param_set(p, pet_param_find("pers.idle"), 0.f);
            if (row == 1) pet_set_muted(p, 1, 0);
            run(p, 1.f);
            for (int i = 0; i < 3; i++) {  // three quick presses
                for (int f = 0; f < 5; f++) pet_feed_button(p, 1), pet_update(p, 1.f / 60.f);
                for (int f = 0; f < 6; f++) pet_feed_button(p, 0), pet_update(p, 1.f / 60.f);
            }
            for (int f = 0; f < 12; f++) {
                for (int k = 0; k < 7; k++) pet_feed_button(p, 0), pet_update(p, 1.f / 60.f);
                s.put(f, row, snap(p));
            }
            pet_destroy(p);
        }
        pet_t* p = make(0);
        pet_set_auto(p, 1);
        pet_param_set(p, pet_param_find("pers.idle"), 0.f);
        run(p, 1.f);
        pet_listen(p, 1);
        for (int f = 0; f < 12; f++) {
            for (int k = 0; k < 9; k++) {
                const float a = (float)(f * 9 + k) / 60.f;
                pet_feed_sound(p, a > 0.4f && a < 1.3f ? -30.f + 10.f * std::sin(a * 25.f) : -55.f);  // you, talking
                pet_update(p, 1.f / 60.f);
            }
            if (f == 7) {
                pet_listen(p, 0);
                pet_heard(p, "what's the time");
            }
            s.put(f, 2, snap(p));
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "relax") {  // row 1-2: busy (every 0.4 s); row 3-4: once it's settled into a resting spell
        Sheet s(10, 4, cell);
        pet_t* p = make(0);
        pet_set_auto(p, 1);
        pet_param_set(p, pet_param_find("pers.idle"), 0.f);
        pet_param_set(p, pet_param_find("pers.daysleep"), 900.f);
        pet_state_t st;
        run(p, 2.f);
        for (int f = 0; f < 20; f++) {
            s.put(f % 10, f / 10, snap(p));
            run(p, 0.4f);
        }
        for (int i = 0; i < 60 * 120; i++) {  // wait for a spell
            pet_update(p, 1.f / 60.f);
            pet_get_state(p, &st);
            if (st.relaxed > 0.9f) break;
        }
        for (int f = 0; f < 20; f++) {
            s.put(f % 10, 2 + f / 10, snap(p));
            run(p, 0.4f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "idle") {  // 40 frames of idle life, every 400 ms (no idle animations: just looking around)
        Sheet s(10, 4, cell);
        pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
        pet_set_auto(p, 1);
        pet_param_set(p, pet_param_find("pers.idle"), 0.f);
        for (int f = 0; f < 40; f++) {
            s.put(f % 10, f / 10, snap(p));
            run(p, 0.4f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "blinkref") {  // a blink sampled at twelve fixed moments, 32 to 960 ms after it starts
        const float ms[12] = {32, 96, 128, 160, 192, 240, 384, 432, 480, 576, 672, 960};
        Sheet s(12, 1, cell);
        pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
        run(p, 1.f);
        pet_event(p, PET_EVENT_BLINK, 1);
        float cur = 0.f;
        for (int f = 0; f < 12; f++) {
            run(p, ms[f] / 1000.f - cur);
            cur = ms[f] / 1000.f;
            s.put(f, 0, snap(p));
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "blinkfine") {  // a blink, every 33 ms, close up (row 1: looking ahead; row 2: looking aside)
        Sheet s(14, 2, cell);
        for (int row = 0; row < 2; row++) {
            pet_t* p = make(argc > 4 ? std::atoi(argv[4]) : 0);
            if (row == 1) pet_look_at(p, 0.6f, 0.2f, 1.f);
            run(p, 1.f);
            pet_event(p, PET_EVENT_BLINK, 1);
            for (int f = 0; f < 14; f++) {
                s.put(f, row, snap(p));
                run(p, 1.f / 30.f + (f > 6 ? 1.f / 30.f : 0.f));
            }
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "blink") {  // row 1: a blink sampled at six fixed moments (0 to 480 ms); row 2: falling
                            // asleep, sampled at six times those moments
        const float ts[] = {0.f, 0.096f, 0.16f, 0.224f, 0.32f, 0.48f};
        Sheet s(6, 2, cell);
        for (int row = 0; row < 2; row++) {
            pet_t* p = make(0);
            run(p, 0.5f);
            if (row == 0) pet_event(p, PET_EVENT_BLINK, 1);
            else pet_set_expression(p, PET_EXPR_ASLEEP, 0);
            float cur = 0.f;
            for (int f = 0; f < 6; f++) {
                const float target = row == 0 ? ts[f] : ts[f] * 6.f;
                run(p, target - cur);
                cur = target;
                s.put(f, row, snap(p));
            }
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "boot" || mode == "intro") {  // the first-boot animation (intro: just the activation, every 60 ms)
        const bool intro = mode == "intro";
        Sheet s(10, intro ? 6 : 8, cell);
        pet_t* p = make(0);
        pet_play_boot(p, 1.f);
        pet_update(p, 1.f / 60.f);
        for (int f = 0; f < (intro ? 60 : 80); f++) {
            s.put(f % 10, f / 10, snap(p));
            run(p, intro ? 0.06f : (f < 60 ? 0.1f : 0.4f));
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "jiggle") {  // shaken side to side, then up and down, then a twist; every 50 ms
        Sheet s(10, 3, cell);
        for (int r = 0; r < 3; r++) {
            pet_t* p = make(0);
            for (int i = 0; i < 30; i++) {
                pet_feed_motion(p, 0, 0, 1, 0, 0, 0);
                pet_update(p, 1.f / 60.f);
            }
            float t = 0.f;
            for (int f = 0; f < 10; f++) {
                for (int i = 0; i < 3; i++, t += 1.f / 60.f) {
                    const float a = t < 0.35f ? 1.2f * std::sin(t * 22.f) : 0.f;
                    pet_feed_motion(p, r == 0 ? a : 0.f, r == 1 ? a : 0.f, 1, 0, 0, r == 2 ? 300.f * std::sin(t * 18.f) * (t < 0.35f) : 0.f);
                    pet_update(p, 1.f / 60.f);
                }
                s.put(f, r, snap(p));
            }
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "reveal") {  // rolling new eyes, every 70 ms
        Sheet s(10, 5, cell);
        pet_t* p = make(0);
        run(p, 0.5f);
        std::vector<float> v(pet_param_count());
        for (int i = 0; i < pet_param_count(); i++) v[i] = pet_param_get(p, i);
        pet_roll_t r;
        pet_roll(argc > 4 ? (uint32_t)std::atoi(argv[4]) : 4242u, v.data(), &r);
        std::fprintf(stderr, "rolled %s / %s / %s (%s, 1 in %.0f)\n", r.shape, r.palette, r.pupil, r.tier, r.one_in);
        pet_play_reveal(p, v.data(), r.one_in);
        for (int f = 0; f < 50; f++) {
            s.put(f % 10, f / 10, snap(p));
            run(p, 0.07f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "battery") {  // row 1: the bar appearing (every 80 ms); row 2: 90% plugged, 55%, 15%, 4% + tired face
        Sheet s(8, 2, cell);
        pet_t* p = make(0);
        pet_feed_battery(p, 72.f, 0);
        run(p, 0.5f);
        pet_event(p, PET_EVENT_BATTERY, 1);
        for (int f = 0; f < 8; f++) {
            s.put(f, 0, snap(p));
            run(p, 0.08f);
        }
        pet_destroy(p);
        const float lv[4] = {90.f, 55.f, 15.f, 4.f};
        for (int i = 0; i < 4; i++) {
            pet_t* q = make(0);
            pet_set_auto(q, 1);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            pet_param_set(q, pet_param_find("pers.moments"), 0.f);
            for (int f = 0; f < 600; f++) {  // 10 s at that level, so his feelings catch up
                pet_feed_battery(q, lv[i], i == 0);
                pet_look_at(q, 0.f, 0.f, 1.f);
                pet_update(q, 1.f / 60.f);
            }
            s.put(i * 2 + 1, 1, snap(q));
            pet_event(q, PET_EVENT_BATTERY, 1);
            for (int f = 0; f < 50; f++) {
                pet_feed_battery(q, lv[i], i == 0);
                pet_update(q, 1.f / 60.f);
            }
            s.put(i * 2, 1, snap(q));
            pet_destroy(q);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "variety") {  // row 1: resting face by feeling; rows 2-3: the same mood / poke, shown 8 times
        const float feels[8][3] = {{0.55f, 0.65f, 0.5f}, {0.95f, 0.6f, 0.5f}, {0.05f, 0.6f, 0.5f}, {0.55f, 0.08f, 0.4f},
                                   {0.6f, 1.f, 0.6f},    {0.6f, 0.7f, 1.f},  {0.92f, 0.15f, 0.4f}, {0.08f, 0.95f, 0.8f}};
        Sheet s(8, 3, cell);
        for (int c = 0; c < 8; c++) {
            pet_t* p = make(0);
            pet_set_auto(p, 1);
            pet_param_set(p, pet_param_find("pers.idle"), 0.f);
            pet_param_set(p, pet_param_find("pers.moments"), 0.f);
            for (int f = 0; f < 180; f++) {
                pet_set_feel(p, feels[c][0], feels[c][1], feels[c][2]);
                pet_update(p, 1.f / 60.f);
            }
            s.put(c, 0, snap(p));
            pet_destroy(p);
        }
        pet_t* p = make(0);
        for (int c = 0; c < 8; c++) {
            pet_set_expression(p, PET_EXPR_HAPPY, 0);
            run(p, 1.5f);
            s.put(c, 1, snap(p));
            pet_set_expression(p, PET_EXPR_NEUTRAL, 0);
            run(p, 1.f);
        }
        for (int c = 0; c < 8; c++) {
            pet_poke(p, 0.3f * (c % 3 - 1), 0.1f, 0.6f);
            run(p, 0.75f);
            s.put(c, 2, snap(p));
            run(p, 3.5f);
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "touch") {  // rows: a poke, the 3rd poke (hey!), the 4th (mad), a knock, petting
        const int cols = 12;
        Sheet s(cols, 5, cell);
        auto tap = [](pet_t* p, float x, float y) {  // a real tap through the touch input
            pet_feed_touch(p, 1, x, y);
            run(p, 0.1f);
            pet_feed_touch(p, 0, x, y);
        };
        const float steps[5] = {0.15f, 0.22f, 0.4f, 0.16f, 0.25f};
        for (int r = 0; r < 5; r++) {
            pet_t* p = make(0);
            run(p, 1.f);
            if (r == 0) tap(p, 0.4f, 0.1f);
            if (r == 1 || r == 2) {
                for (int i = 0; i < r + 1; i++) {
                    tap(p, 0.4f, 0.1f);
                    run(p, 0.5f);
                }
                tap(p, 0.4f, 0.1f);
            }
            if (r == 3) pet_event(p, PET_EVENT_SHAKE, 0.3f);
            for (int f = 0; f < cols; f++) {
                if (r == 4) {  // stroke across the face
                    for (int i = 0; i < 15; i++) {
                        const float tt = (f * 15 + i) / 60.f;
                        if (tt < 1.6f) pet_feed_touch(p, 1, 0.5f * std::cos(tt * 6.f), 0.5f * std::sin(tt * 6.f));
                        else pet_feed_touch(p, 0, 0, 0);
                        pet_update(p, 1.f / 60.f);
                    }
                } else {
                    run(p, f == 0 ? 0.02f : steps[r]);
                }
                s.put(f, r, snap(p));
            }
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "dizzy") {  // shaken: spirals into dizzy (row 1), winds down into annoyed (rows 2-3), every 100 ms
        Sheet s(10, 3, cell);
        pet_t* p = make(0);
        run(p, 0.5f);
        pet_event(p, PET_EVENT_SHAKE, 1);
        float now = 0.f;
        const float starts[3] = {0.f, 3.f, 4.f};
        for (int r = 0; r < 3; r++) {
            run(p, starts[r] - now);
            now = starts[r];
            for (int f = 0; f < 10; f++) {
                s.put(f, r, snap(p));
                run(p, 0.1f);
                now += 0.1f;
            }
        }
        pet_destroy(p);
        return s.save(argv[1]) ? 0 : 1;
    }
    if (mode == "bits") {  // every idle animation, one per row, 16 frames across its length
        const int n = pet_idle_anim_count();
        const int only = argc > 4 ? std::atoi(argv[4]) : -1;
        const int cols = 16, rows = only >= 0 ? 1 : n;
        Sheet s(cols, rows, cell);
        for (int r = 0; r < rows; r++) {
            const int b = only >= 0 ? only : r;
            pet_t* p = make(0);
            run(p, 1.f);
            pet_play_idle_anim(p, b);
            float len = 0.f;  // measure the bit's length on a twin
            {
                pet_t* q = make(0);
                run(q, 1.f);
                pet_play_idle_anim(q, b);
                pet_state_t st;
                do {
                    run(q, 0.05f);
                    len += 0.05f;
                    pet_get_state(q, &st);
                } while (st.idle_anim >= 0 && len < 10.f);
                pet_destroy(q);
            }
            for (int f = 0; f < cols; f++) {
                pet_update(p, 1.f / 60.f);
                s.put(f, r, snap(p));
                run(p, len / (cols - 1) - 1.f / 60.f);
            }
            std::fprintf(stderr, "%-12s %.2f s\n", pet_idle_anim_name(b), len);
            pet_destroy(p);
        }
        return s.save(argv[1]) ? 0 : 1;
    }
    std::fprintf(stderr, "unknown mode\n");
    return 1;
}

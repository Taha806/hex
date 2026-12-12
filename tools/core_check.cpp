#include <algorithm>
// Portability checks for the device build:
//  1. rendering in horizontal bands (how a microcontroller with little RAM
//     will do it) must match a full-frame render exactly;
//  2. RGB565 output is produced for the panel;
//  3. per-frame cost, to budget for the ESP32-S3.
// Build with embedded-style flags: -fno-exceptions -fno-rtti

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "pet.h"

int memoryChecks();  // memory_check.cpp
int listenChecks();  // listen_check.cpp
int voiceChecks();   // voice_check.cpp
int deviceChecks();  // device_check.cpp

int main() {
    const int W = 466, H = 466, BAND = 16;
    pet_t* p = pet_create(W, H, 42);
    int failures = 0;

    // Every preset look drawn in 16-row bands and as one full frame: they must match pixel for
    // pixel. A mismatch means some shape reads past its band, or keeps state between bands.
    for (int preset = 0; preset < pet_preset_count(); preset++) {
        std::vector<float> v(pet_param_count());
        pet_preset_values(preset, v.data());
        pet_params_transition(p, v.data(), 0);
        pet_look_at(p, 0.6f, 0.4f, 1);
        for (int i = 0; i < 40; i++) pet_update(p, 1.f / 60.f);

        std::vector<uint16_t> full(W * H), banded(W * H);
        pet_render(p, full.data(), W * 2, 0, 0, W, H, PET_FMT_RGB565_SWAPPED, 1);
        for (int y = 0; y < H; y += BAND) {
            const int h = y + BAND > H ? H - y : BAND;
            pet_render(p, banded.data() + y * W, W * 2, 0, y, W, h, PET_FMT_RGB565_SWAPPED, 1);
        }
        int diff = 0;
        for (int i = 0; i < W * H; i++) diff += full[i] != banded[i];
        std::printf("%-11s band-vs-full mismatched pixels: %d\n", pet_preset_name(preset), diff);
        failures += diff != 0;
    }

    {  // the boot spark, the slot-machine colours and the battery bar: drawn in bands, as the board
       // does it, they must match a full-frame render too
        pet_t* q = pet_create(W, H, 4);
        pet_play_boot(q, 1.f);
        int worst = 0;
        const float at[] = {0.7f, 1.2f, 1.9f, 6.f};
        float now = 0.f;
        for (float when : at) {
            while (now < when) {
                pet_update(q, 1.f / 60.f);
                now += 1.f / 60.f;
            }
            if (when > 5.f) {
                pet_event(q, PET_EVENT_BATTERY, 1);
                for (int i = 0; i < 40; i++) pet_update(q, 1.f / 60.f);
            }
            std::vector<uint16_t> full(W * H), banded(W * H);
            pet_render(q, full.data(), W * 2, 0, 0, W, H, PET_FMT_RGB565_SWAPPED, 1);
            for (int y = 0; y < H; y += BAND) {
                const int h = y + BAND > H ? H - y : BAND;
                pet_render(q, banded.data() + y * W, W * 2, 0, y, W, h, PET_FMT_RGB565_SWAPPED, 1);
            }
            int diff = 0;
            for (int i = 0; i < W * H; i++) diff += full[i] != banded[i];
            worst = diff > worst ? diff : worst;
        }
        pet_state_t st;
        for (int i = 0; i < 60 * 8; i++) pet_update(q, 1.f / 60.f);
        pet_get_state(q, &st);
        const bool ok = worst == 0 && !st.asleep;
        std::printf("%-30s %s (band mismatch %d px; awake after: %s)\n", "boot + battery bar in bands", ok ? "ok" : "FAIL",
                    worst, st.asleep ? "no" : "yes");
        failures += !ok;
        pet_destroy(q);
    }

    {  // every later power-on (the little Saturn): the speck, the pop, the Saturn and the snap must
       // match a full-frame render when drawn in bands. The screen stays dark but for them until the
       // eyes land (the speck small, the Saturn near the middle), and then it's awake.
        pet_t* q = pet_create(W, H, 6);
        pet_look_at(q, 0.5f, 0.3f, 1);  // looking off to one side as it's switched on
        pet_play_poweron(q);
        int worst = 0, speckPx = -1, saturnPx = -1, saturnFar = -1, eyesPx = -1;
        const float at[] = {0.1f, 0.7f, 1.1f, 1.5f, 1.9f, 2.3f, 2.5f, 2.8f, 4.2f};
        float now = 0.f;
        for (float when : at) {
            while (now < when) {
                pet_update(q, 1.f / 60.f);
                now += 1.f / 60.f;
            }
            std::vector<uint16_t> full(W * H), banded(W * H);
            pet_render(q, full.data(), W * 2, 0, 0, W, H, PET_FMT_RGB565_SWAPPED, 1);
            for (int y = 0; y < H; y += BAND) {
                const int h = y + BAND > H ? H - y : BAND;
                pet_render(q, banded.data() + y * W, W * 2, 0, y, W, h, PET_FMT_RGB565_SWAPPED, 1);
            }
            int diff = 0, lit = 0, far = 0;
            for (int i = 0; i < W * H; i++) {
                diff += full[i] != banded[i];
                const uint16_t c = (uint16_t)(full[i] >> 8 | full[i] << 8);  // swapped back
                if (((c >> 5) & 63) > 24) {  // counted as lit if its green is above about 40%
                    lit++;
                    const int dx = i % W - W / 2, dy = i / W - H / 2;
                    far += dx * dx + dy * dy > 120 * 120;
                }
            }
            worst = diff > worst ? diff : worst;
            if (when == 0.7f) speckPx = lit;
            if (when == 1.9f) saturnPx = lit, saturnFar = far;
            if (when == 4.2f) eyesPx = lit;
        }
        pet_state_t st;
        pet_get_state(q, &st);
        const bool ok = worst == 0 && speckPx > 0 && speckPx < 200 && saturnPx > 2000 && saturnFar == 0 && eyesPx > 3 * saturnPx &&
                        !st.asleep && st.expression != PET_EXPR_ASLEEP;
        std::printf("%-30s %s (band mismatch %d px; lit: speck %d, Saturn %d (%d far out), eyes %d; %s)\n",
                    "power on -> Saturn -> eyes", ok ? "ok" : "FAIL", worst, speckPx, saturnPx, saturnFar, eyesPx,
                    st.asleep ? "asleep" : "awake");
        failures += !ok;
        pet_destroy(q);
        // the ASCII face has no Saturn: it does the tired wake-up instead
        q = pet_create(W, H, 6);
        pet_param_set(q, pet_param_find("look.style"), 1.f);
        pet_play_poweron(q);
        pet_update(q, 1.f / 60.f);
        pet_get_state(q, &st);
        const bool ok2 = st.expression == PET_EXPR_SLEEPY || st.expression == PET_EXPR_ASLEEP;
        std::printf("%-30s %s (started %s)\n", "power on, ASCII -> wakes up", ok2 ? "ok" : "FAIL", pet_expr_name(st.expression));
        failures += !ok2;
        pet_destroy(q);
    }

    {  // two threads drawing alternate 8-row bands at once, each with its own scratch (how the board
       // uses both cores), must match one full render
        pet_t* q = pet_create(W, H, 6);
        pet_scratch_t* sc[2] = {pet_scratch_create(), pet_scratch_create()};
        std::vector<uint16_t> full(W * H), split(W * H);
        int worst = 0;
        for (int f = 0; f < 240; f++) {
            pet_look_at(q, 0.9f * std::sin(f * 0.05f), 0.5f * std::cos(f * 0.03f), 1);
            if (f == 60) pet_event(q, PET_EVENT_SHAKE, 1.f);   // spirals
            if (f == 150) pet_event(q, PET_EVENT_BATTERY, 1);  // battery bar
            pet_update(q, 1.f / 60.f);
            if (f % 20) continue;
            pet_render(q, full.data(), W * 2, 0, 0, W, H, PET_FMT_RGB565_SWAPPED, 1);
            auto worker = [&](int k) {
                for (int y = k * 8; y < H; y += 16) {
                    const int h = y + 8 > H ? H - y : 8;
                    pet_render_with(q, sc[k], split.data() + y * W, W * 2, 0, y, W, h, PET_FMT_RGB565_SWAPPED, 1);
                }
            };
            std::thread a(worker, 0), b(worker, 1);
            a.join();
            b.join();
            int diff = 0;
            for (int i = 0; i < W * H; i++) diff += full[i] != split[i];
            worst = diff > worst ? diff : worst;
        }
        std::printf("%-30s %s (worst mismatch %d px)\n", "2 cores, alternate bands", worst ? "FAIL" : "ok", worst);
        failures += worst != 0;
        pet_scratch_destroy(sc[0]);
        pet_scratch_destroy(sc[1]);
        pet_destroy(q);
    }

    {  // the clock: the eyes melting into digits, and a digit rolling over, must draw the same in
       // bands; it also prints what a melting frame costs next to a plain one
        pet_t* q = pet_create(W, H, 4);
        pet_param_set(q, pet_param_find("clock.24h"), 1.f);
        pet_scratch_t* sc[2] = {pet_scratch_create(), pet_scratch_create()};
        std::vector<uint16_t> full(W * H), split(W * H);
        int worst = 0, frames = 0;
        double tMorph = 0.0, tEyes = 0.0, now = 1.8e9 + 58.5;
        auto renderFull = [&] {
            const auto t0 = std::chrono::steady_clock::now();
            pet_render(q, full.data(), W * 2, 0, 0, W, H, PET_FMT_RGB565_SWAPPED, 1);
            return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        };
        for (int f = 0; f < 60 * 4; f++) {
            now += 1.0 / 60.0;
            pet_feed_time(q, now, 0);
            if (f == 30) pet_show_time(q);
            pet_update(q, 1.f / 60.f);
            if (f < 20) tEyes += renderFull() / 20.0;
            if (f < 50 || f > 150 || f % 3) continue;
            tMorph += renderFull();
            frames++;
            for (int k = 0; k < 2; k++)
                for (int y = k * 8; y < H; y += 16) {
                    const int h = y + 8 > H ? H - y : 8;
                    pet_render_with(q, sc[k], split.data() + y * W, W * 2, 0, y, W, h, PET_FMT_RGB565_SWAPPED, 1);
                }
            int diff = 0;
            for (int i = 0; i < W * H; i++) diff += full[i] != split[i];
            worst = diff > worst ? diff : worst;
        }
        std::printf("%-30s %s (band mismatch %d px; full frame %.2f ms melting vs %.2f ms as eyes)\n",
                    "clock morph in bands", worst ? "FAIL" : "ok", worst, tMorph / frames, tEyes);
        failures += worst != 0;
        pet_scratch_destroy(sc[0]);
        pet_scratch_destroy(sc[1]);
        pet_destroy(q);
    }

    // Senses: made-up sensor streams and the reaction each should get. The engine decides what the
    // readings mean, so these hold on the board and on any host alike. They run further down, after
    // the idle checks; each is judged on its last frame unless `anytime` is set.
    struct SenseCase {
        const char* name;
        float seconds;
        std::function<void(pet_t*, float)> feed;
        std::function<bool(const pet_state_t&)> pass;
        bool anytime = false;  // pass if true at any frame in the last third
    };
    auto flat = [](pet_t* q) { pet_feed_motion(q, 0, 0, 1, 0, 0, 0); };
    const SenseCase cases[] = {
        {"shake -> dizzy", 1.6f, [](pet_t* q, float t) { pet_feed_motion(q, 1.3f * std::sin(t * 31.4f), 0, 1, 0, 0, 0); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_DIZZY; }},
        {"knock -> startled", 1.2f, [&](pet_t* q, float t) {
             if (t > 1.f && t < 1.02f) pet_feed_motion(q, 0, 0, 2.6f, 0, 0, 0); else flat(q); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_SURPRISED; }},
        {"twist -> dizzy", 1.6f, [](pet_t* q, float t) { pet_feed_motion(q, 0, 0, 1, 0, 0, 700.f * std::sin(t * 25.f)); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_DIZZY; }},
        {"really loud for a while -> anxious", 10.f, [](pet_t* q, float t) { pet_feed_sound(q, t < 4.f ? -55.f : -12.f); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_ANXIOUS; }},
        {"gets used to noise", 90.f, [](pet_t* q, float t) { pet_feed_sound(q, t < 4.f ? -55.f : -12.f); },
         [](const pet_state_t& s) { return s.expression != PET_EXPR_ANXIOUS; }},
        {"shaken -> then annoyed", 7.f, [](pet_t* q, float t) {
             pet_feed_motion(q, t < 1.6f ? 1.3f * std::sin(t * 31.4f) : 0.f, 0, 1, 0, 0, 0); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_ANNOYED; }, true},
        {"clap -> startled", 3.35f, [](pet_t* q, float t) { pet_feed_sound(q, (t > 3.f && t < 3.05f) ? -8.f : -55.f); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_SURPRISED; }},
        {"face down -> asleep", 3.f, [](pet_t* q, float) { pet_feed_motion(q, 0, 0, -1, 0, 0, 0); },
         [](const pet_state_t& s) { return s.asleep != 0; }},
        {"picked up -> awake", 4.f, [](pet_t* q, float t) { pet_feed_motion(q, 0, 0, t < 3.f ? -1.f : 1.f, 0, 0, 0); },
         [](const pet_state_t& s) { return s.asleep == 0; }},
        {"tap -> squeeze, then delighted", 0.9f, [](pet_t* q, float t) { pet_feed_touch(q, t < 0.15f, 0.1f, 0.1f); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_HAPPY; }},
        {"4 quick pokes -> angry", 2.3f, [](pet_t* q, float t) {
             pet_feed_touch(q, std::fmod(t, 0.5f) < 0.1f && t < 1.9f, 0.4f, 0.1f); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_ANGRY; }},
        {"stroke -> pet", 1.5f, [](pet_t* q, float t) {
             pet_feed_touch(q, 1, 0.5f * std::cos(t * 6.f), 0.5f * std::sin(t * 6.f)); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_JOY; }},
        {"held at 45 deg -> looks ahead", 8.f, [](pet_t* q, float) { pet_feed_motion(q, 0, 0.707f, 0.707f, 0, 0, 0); },
         [](const pet_state_t& s) { return std::fabs(s.head_pitch) < 0.2f && std::fabs(s.head_yaw) < 0.35f; }},
        {"tipped -> head turns downhill", 4.8f, [](pet_t* q, float t) {  // (right side dips: he goes right)
             pet_feed_motion(q, t < 4.f ? 0.f : -0.4f, 0, t < 4.f ? 1.f : 0.92f, 0, 0, 0); },
         [](const pet_state_t& s) { return s.head_yaw > 0.25f; }},
        {"tipped -> gets used to it", 16.f, [](pet_t* q, float t) {
             pet_feed_motion(q, t < 4.f ? 0.f : -0.4f, 0, t < 4.f ? 1.f : 0.92f, 0, 0, 0); },
         [](const pet_state_t& s) { return std::fabs(s.head_yaw) < 0.35f; }},
        {"leaned 30 deg -> 3D turn, not 2D", 3.8f, [](pet_t* q, float t) {
             pet_feed_motion(q, t < 3.f ? 0.f : -0.5f, t < 3.f ? 1.f : 0.866f, 0, 0, 0, 0); },
         [](const pet_state_t& s) { return std::fabs(s.head_yaw) > 0.25f && std::fabs(s.head_roll) < 6.f; }},
        {"lying flat -> no leveling", 3.f, [](pet_t* q, float) { pet_feed_motion(q, -0.2f, 0.1f, 0.97f, 0, 0, 0); },
         [](const pet_state_t& s) { return std::fabs(s.head_roll) < 3.f; }},
        {"cold -> sad", 0.5f, [](pet_t* q, float) { pet_feed_temperature(q, 4.f); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_SAD; }},
        {"22C -> 16C drop -> chilly", 240.f, [](pet_t* q, float t) {
             pet_feed_temperature(q, t < 60.f ? 22.f : (t < 120.f ? 22.f - (t - 60.f) * 0.1f : 16.f)); },
         [](const pet_state_t& s) { return s.expression == PET_EXPR_SAD; }, true},
        {"steady 18C: no fuss", 240.f, [](pet_t* q, float) { pet_feed_temperature(q, 18.f); },
         [](const pet_state_t& s) { return s.expression != PET_EXPR_SAD; }},
    };
    {  // googly pupils: a quick tilt swings the pupils, which then settle back
        pet_t* q = pet_create(W, H, 9);
        pet_set_auto(q, 0);
        float rest[4], b[4], swing = 0.f;
        for (int i = 0; i < 90; i++) {
            pet_feed_motion(q, 0, 0, 1, 0, 0, 0);
            pet_update(q, 1.f / 60.f);
        }
        pet_debug_eye_bounds(q, 1, b, rest);
        for (int i = 0; i < 30; i++) {
            pet_feed_motion(q, -0.5f, 0, 0.87f, 0, 0, 0);  // right side dips
            pet_update(q, 1.f / 60.f);
            pet_debug_eye_bounds(q, 1, b, b);
            swing = std::fmax(swing, 0.5f * (b[0] + b[2]) - 0.5f * (rest[0] + rest[2]));
        }
        const bool ok = swing > 6.f;
        std::printf("%-24s %s (pupil swung %.0f px)\n", "tilt -> googly pupils", ok ? "ok" : "FAIL", swing);
        failures += !ok;
        pet_destroy(q);
    }
    {  // a knock shrinks the pupils to dots (shape barely changes); being shaken gives spiral pupils
        float body[4], pu[4], rest = 0, knocked = 0, spiral = 0;
        pet_t* q = pet_create(W, H, 9);
        pet_set_auto(q, 0);
        for (int i = 0; i < 60; i++) pet_update(q, 1.f / 60.f);
        pet_debug_eye_bounds(q, 1, body, pu);
        rest = pu[2] - pu[0];
        pet_event(q, PET_EVENT_SHAKE, 0.3f);
        for (int i = 0; i < 50; i++) pet_update(q, 1.f / 60.f);
        pet_debug_eye_bounds(q, 1, body, pu);
        knocked = pu[2] - pu[0];
        for (int i = 0; i < 180; i++) pet_update(q, 1.f / 60.f);
        pet_event(q, PET_EVENT_SHAKE, 1.f);
        for (int i = 0; i < 60; i++) pet_update(q, 1.f / 60.f);
        pet_debug_eye_bounds(q, 1, body, pu);
        spiral = (pu[2] - pu[0]) / (body[2] - body[0]);
        const bool ok = knocked < 0.45f * rest && spiral > 0.5f;
        std::printf("%-30s %s (pupil %.0f -> %.0f px when knocked, dizzy spiral %.0f%% of the eye)\n",
                    "knock -> dots, dizzy -> spirals", ok ? "ok" : "FAIL", rest, knocked, spiral * 100.f);
        failures += !ok;
        pet_destroy(q);
    }
    {  // after a quiet spell, the gaze target moving again (a host's cursor, say) lights him up: "oh, you're back!"
        pet_t* q = pet_create(W, H, 9);
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        pet_state_t st;
        bool lit = false;
        for (float t = 0; t < 9.f; t += 1.f / 60.f) {
            const bool back = t > 8.f;
            pet_look_at(q, back ? 0.3f + (t - 8.f) : 0.3f, 0.f, 1.f);
            pet_update(q, 1.f / 60.f);
            pet_get_state(q, &st);
            if (back && t < 8.5f && st.expression == PET_EXPR_CURIOUS) lit = true;
        }
        std::printf("%-30s %s\n", "you're back -> lights up", lit ? "ok" : "FAIL");
        failures += !lit;
        pet_destroy(q);
    }
    {  // feelings: petting cheers it up, being left alone tires it, and a tired resting face is heavier-lidded
        pet_t* q = pet_create(W, H, 9);
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        pet_state_t st;
        for (int i = 0; i < 60; i++) pet_update(q, 1.f / 60.f);
        pet_get_state(q, &st);
        const float joy0 = st.joy;
        for (float t = 0; t < 3.f; t += 1.f / 60.f) {
            pet_feed_touch(q, 1, 0.5f * std::cos(t * 6.f), 0.5f * std::sin(t * 6.f));
            pet_update(q, 1.f / 60.f);
        }
        pet_feed_touch(q, 0, 0, 0);
        pet_get_state(q, &st);
        const float joy1 = st.joy;
        float b[4], u[4], hFresh, hTired;
        for (int i = 0; i < 300; i++) pet_update(q, 1.f / 60.f);  // (the after-petting smile and blink first)
        // (the open eye's height: its typical height over two seconds, the middle of them, so a blink
        // or a squint, which squash the eye, don't count, and nor does a look that turns the head)
        auto openHeight = [&] {  // (six seconds: he holds his looks longer now, so two could all be one look)
            float hs[360];
            for (int i = 0; i < 360; i++) {
                pet_update(q, 1.f / 60.f);
                pet_debug_eye_bounds(q, 1, b, u);
                hs[i] = b[3] - b[1];
            }
            std::sort(hs, hs + 360);
            return hs[180];
        };
        pet_set_idle_mood(q, 3);  // mood 3 (content) held still, so only the feelings change the face
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        pet_set_feel(q, 0.55f, 0.9f, 0.5f);
        for (int i = 0; i < 240; i++) pet_update(q, 1.f / 60.f);
        hFresh = openHeight();
        pet_set_feel(q, 0.55f, 0.05f, 0.5f);
        for (int i = 0; i < 120; i++) pet_update(q, 1.f / 60.f);
        hTired = openHeight();
        pet_destroy(q);
        q = pet_create(W, H, 9);
        pet_param_set(q, pet_param_find("pers.daysleep"), 300.f);
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        for (float t = 0; t < 200.f; t += 1.f / 30.f) pet_update(q, 1.f / 30.f);
        pet_get_state(q, &st);
        const float energyIdle = st.energy;
        pet_destroy(q);
        const bool ok = joy1 > joy0 + 0.1f && hTired < 0.85f * hFresh && energyIdle < 0.5f;
        std::printf("%-30s %s (joy %.2f -> %.2f petted; eye height %.0f fresh vs %.0f tired; energy %.2f after 200 s alone)\n",
                    "feelings shape the face", ok ? "ok" : "FAIL", joy0, joy1, hFresh, hTired, energyIdle);
        failures += !ok;
    }
    {  // touch gestures and the button, through the same inputs the board feeds: each one does what it should
        struct G {
            const char* name;
            float secs;
            std::function<void(pet_t*, float)> feed;
            std::function<bool(const pet_state_t&, float)> pass;  // true at any frame counts
        };
        auto tapAt = [](pet_t* q, float t, float t0) { pet_feed_touch(q, t > t0 && t < t0 + 0.08f, 0.1f, 0.1f); };
        const G gs[] = {
            {"double tap -> giggle", 1.2f, [&](pet_t* q, float t) { tapAt(q, t, 0.2f); if (t >= 0.28f) tapAt(q, t, 0.45f); },
             [](const pet_state_t& s, float t) { return t > 0.6f && t < 1.f && s.expression == PET_EXPR_LAUGHING; }},  // the > < giggle
            {"hold still -> battery bar", 1.5f, [](pet_t* q, float t) { pet_feed_touch(q, t > 0.1f && t < 1.3f, 0.f, 0.f); },
             [](const pet_state_t& s, float t) { return t > 1.1f && s.battery_ui > 0.7f; }},
            {"swipe down -> sleeps", 12.f, [](pet_t* q, float t) {
                 pet_feed_touch(q, t > 0.1f && t < 0.3f, 0.f, 0.5f - (t - 0.1f) * 5.f); },
             [](const pet_state_t& s, float t) { return t > 11.f && s.asleep; }},
            {"3 quick swipes -> dizzy", 2.5f, [](pet_t* q, float t) {
                 const float u = std::fmod(t, 0.5f);
                 pet_feed_touch(q, t < 1.5f && u > 0.1f && u < 0.3f, -0.4f + (u - 0.1f) * 5.f, 0.f); },
             [](const pet_state_t& s, float t) { return t > 1.6f && s.expression == PET_EXPR_DIZZY; }},
            {"draw circles -> dizzy", 4.f, [](pet_t* q, float t) {
                 pet_feed_touch(q, t < 3.f, 0.35f * std::cos(t * 9.f), 0.35f * std::sin(t * 9.f)); },
             [](const pet_state_t& s, float t) { return t > 2.f && s.expression == PET_EXPR_DIZZY; }},
            {"button click -> clock in its eyes", 1.4f, [](pet_t* q, float t) { pet_feed_button(q, t > 0.1f && t < 0.2f); },
             [](const pet_state_t& s, float t) { return t > 0.9f && s.peek == 1; }},
            {"click again -> clock away", 2.4f, [](pet_t* q, float t) {
                 pet_feed_button(q, (t > 0.1f && t < 0.2f) || (t > 0.9f && t < 1.f)); },
             [](const pet_state_t& s, float t) { return t > 1.9f && s.battery_ui < 0.1f && s.peek == 0; }},
            {"PWR -> the battery (liquid)", 2.f, [](pet_t* q, float t) {
                 if (t > 0.1f && t < 0.12f) pet_event(q, PET_EVENT_BATTERY, 1.f); },
             [](const pet_state_t& s, float t) { return t > 1.5f && s.battery_ui > 0.7f; }},
            {"PWR at full -> proud of it", 3.f, [](pet_t* q, float t) {
                 pet_feed_battery(q, 100.f, 0);
                 if (t > 0.1f && t < 0.12f) pet_event(q, PET_EVENT_BATTERY, 1.f); },
             [](const pet_state_t& s, float t) { return t > 1.f && t < 2.5f && s.expression == PET_EXPR_PROUD; }},
            {"PWR when low -> pouty", 6.f, [](pet_t* q, float t) {
                 pet_feed_battery(q, 25.f, 0);
                 if (t > 0.1f && t < 0.12f) pet_event(q, PET_EVENT_BATTERY, 1.f); },
             [](const pet_state_t& s, float t) { return t > 4.5f && s.expression == PET_EXPR_POUTY; }},
            {"the liquid stays a while", 7.f, [](pet_t* q, float t) {
                 if (t > 0.1f && t < 0.12f) pet_event(q, PET_EVENT_BATTERY, 1.f); },
             [](const pet_state_t& s, float t) { return t > 6.2f && s.battery_ui > 0.9f; }},
        };
        for (const G& g : gs) {
            pet_t* q = pet_create(W, H, 9);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            pet_state_t st;
            bool seen = false;
            for (float t = 0; t < g.secs; t += 1.f / 60.f) {
                g.feed(q, t);
                pet_update(q, 1.f / 60.f);
                pet_get_state(q, &st);
                if (g.pass(st, t)) seen = true;
            }
            std::printf("%-30s %s\n", g.name, seen ? "ok" : "FAIL");
            failures += !seen;
            pet_destroy(q);
        }
        // The timer rings when it's up and a click silences it. It's run twice, once with the mic
        // hearing nothing and once with his own chime blaring into it, and every frame must come
        // out the same: the alarm mustn't frighten him.
        {
            pet_t* q = nullptr;
            pet_state_t st;
            bool rang = false, silenced = false;
            int differ = 0;
            std::vector<int> trace;
            for (int mic = 0; mic < 2; mic++) {
                q = pet_create(W, H, 9);
                pet_param_set(q, pet_param_find("pers.idle"), 0.f);
                float clickAt = -1.f;
                int frame = 0;
                for (float t = 0; t < 8.f; t += 1.f / 60.f, frame++) {
                    pet_feed_time(q, 1.8e9 + t, 60);
                    if (t > 0.5f && t < 0.52f) pet_timer_start(q, 3.f);
                    pet_get_state(q, &st);
                    pet_feed_sound(q, mic && st.ringing ? -6.f : -55.f);  // its speaker, right next to its mic
                    if (st.ringing && clickAt < 0.f && t > 5.5f) clickAt = t;
                    pet_feed_button(q, clickAt > 0.f && t - clickAt < 0.08f);
                    pet_update(q, 1.f / 60.f);
                    pet_get_state(q, &st);
                    rang |= st.ringing && t > 3.4f && t < 3.7f;
                    silenced |= clickAt > 0.f && t > clickAt + 0.3f && !st.ringing && st.timer < 0.f;
                    const int sig = st.expression * 4 + st.ringing * 2 + st.asleep;
                    if (!mic) trace.push_back(sig);
                    else differ += frame < (int)trace.size() && trace[frame] != sig;
                }
                pet_destroy(q);
            }
            const bool ok = rang && silenced && !differ;
            std::printf("%-30s %s (rang %d, click silenced %d, frames its own chime changed %d)\n",
                        "timer -> rings, click stops", ok ? "ok" : "FAIL", rang, silenced, differ);
            failures += !ok;
            {  // the alarm stopped with a touch on his face: the touch only stops it, no battery bar, no poke
                pet_t* r = pet_create(W, H, 9);
                pet_param_set(r, pet_param_find("pers.idle"), 0.f);
                pet_timer_start(r, 0.5f);
                bool rang2 = false, stopped = false, battery = false, poked = false;
                float touchAt = -1.f;
                for (float t = 0; t < 4.f; t += 1.f / 60.f) {
                    pet_state_t s2;
                    pet_get_state(r, &s2);
                    if (s2.ringing && touchAt < 0.f && t > 1.f) touchAt = t;
                    const bool down = touchAt > 0.f && t - touchAt < 0.2f;  // a tap (or a touch held a moment longer)
                    pet_feed_touch(r, down, 0.1f, 0.1f);
                    pet_update(r, 1.f / 60.f);
                    pet_get_state(r, &s2);
                    rang2 |= s2.ringing;
                    if (touchAt > 0.f && t > touchAt + 0.1f) {
                        stopped |= !s2.ringing;
                        battery |= s2.battery_ui > 0.1f;
                        poked |= s2.expression == PET_EXPR_JOY;  // a poke would squeeze into happy arcs
                    }
                }
                pet_destroy(r);
                const bool ok2 = rang2 && stopped && !battery && !poked;
                std::printf("%-30s %s (stopped %d, battery bar %d, poke %d)\n", "alarm -> a touch stops it", ok2 ? "ok" : "FAIL",
                            stopped, battery, poked);
                failures += !ok2;
            }
            // A timer through a power-off (the firmware saves pet_timer_end() and restores it after
            // boot): still counting if there's time left, rings if it ran out just now, forgotten
            // if it ran out long ago.
            q = pet_create(W, H, 9);
            pet_feed_time(q, 1.8e9, 0);
            pet_timer_start(q, 300.f);
            const double end = pet_timer_end(q);
            pet_destroy(q);
            float left[3];
            int ring[3];
            const double offFor[3] = {100.0, 330.0, 3600.0};
            for (int k = 0; k < 3; k++) {
                q = pet_create(W, H, 9);
                pet_timer_restore(q, end);  // too early: it doesn't know the time yet
                pet_feed_time(q, 1.8e9 + offFor[k], 0);
                pet_timer_restore(q, end);
                pet_update(q, 1.f / 60.f);
                pet_get_state(q, &st);
                left[k] = st.timer;
                ring[k] = st.ringing;
                pet_destroy(q);
            }
            const bool ok2 = end > 0.0 && std::fabs(left[0] - 200.f) < 0.5f && ring[1] && !ring[2] && left[2] < 0.f;
            std::printf("%-30s %s (%.0f s left, rang late %d, forgot %d)\n", "timer survives a power-off",
                        ok2 ? "ok" : "FAIL", left[0], ring[1], !ring[2]);
            failures += !ok2;
        }
        // the button's double click and hold are handed back to the host to act on (on the board a
        // double click rolls new eyes and a hold moves to the next look)
        pet_t* q = pet_create(W, H, 9);
        int dbl = 0, hold = 0, click = 0;
        for (float t = 0; t < 4.f; t += 1.f / 60.f) {
            const bool down = (t > 0.1f && t < 0.18f) || (t > 0.3f && t < 0.38f) || (t > 1.5f && t < 2.8f);
            const pet_button_t b = pet_feed_button(q, down);
            dbl += b == PET_BUTTON_DOUBLE;
            hold += b == PET_BUTTON_HOLD;
            click += b == PET_BUTTON_CLICK;
            pet_update(q, 1.f / 60.f);
        }
        const bool ok = dbl == 1 && hold == 1 && click == 0;
        std::printf("%-30s %s (double %d, hold %d, stray clicks %d)\n", "button double / hold", ok ? "ok" : "FAIL", dbl,
                    hold, click);
        failures += !ok;
        pet_destroy(q);
        // a 4 s hold is cancelled; a 6 s hold is the factory reset (and the eyes shrink while counting down)
        q = pet_create(W, H, 9);
        int longs = 0, others = 0;
        float minW = 1e9f, w0 = 0;
        for (float t = 0; t < 12.f; t += 1.f / 60.f) {
            const bool down = (t > 0.5f && t < 4.5f) || (t > 5.5f && t < 12.f);
            const pet_button_t b = pet_feed_button(q, down);
            longs += b == PET_BUTTON_LONG;
            others += b == PET_BUTTON_HOLD || b == PET_BUTTON_DOUBLE || b == PET_BUTTON_CLICK;
            pet_update(q, 1.f / 60.f);
            float bb[4], u[4];
            pet_debug_eye_bounds(q, 1, bb, u);
            if (t < 0.4f) w0 = bb[2] - bb[0];
            if (t > 9.f && t < 11.4f) minW = std::fmin(minW, bb[2] - bb[0]);
        }
        const bool ok2 = longs == 1 && others == 0 && minW < 0.6f * w0;
        std::printf("%-30s %s (factory resets %d, other gestures %d, eyes shrank to %.0f%%)\n", "hold 6 s -> factory reset",
                    ok2 ? "ok" : "FAIL", longs, others, 100.f * minW / w0);
        failures += !ok2;
        pet_destroy(q);
        // later power-ons: it starts asleep and wakes up (no reveal)
        q = pet_create(W, H, 9);
        pet_play_wakeup(q);
        pet_update(q, 1.f / 60.f);
        pet_state_t st;
        pet_get_state(q, &st);
        const bool startedAsleep = st.expression == PET_EXPR_SLEEPY || st.expression == PET_EXPR_ASLEEP;
        for (int i = 0; i < 60 * 8; i++) pet_update(q, 1.f / 60.f);
        pet_get_state(q, &st);
        const bool ok3 = startedAsleep && !st.asleep && st.expression != PET_EXPR_ASLEEP;  // awake, though maybe pulling a quick face
        std::printf("%-30s %s (started %s, now %s%s)\n", "power on -> wakes up", ok3 ? "ok" : "FAIL",
                    startedAsleep ? "sleepy" : "awake", pet_expr_name(st.expression), st.asleep ? ", asleep" : "");
        failures += !ok3;
        pet_destroy(q);
    }
    {  // battery: low makes it tired and quicker to sleep, plugging in cheers it up
        pet_t* q = pet_create(W, H, 9);
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        pet_state_t st;
        for (float t = 0; t < 60.f; t += 1.f / 30.f) {
            pet_feed_battery(q, 6.f, 0);
            pet_look_at(q, 0.2f * std::sin(t), 0, 1);  // keep it company
            pet_update(q, 1.f / 30.f);
        }
        pet_get_state(q, &st);
        const float energyLow = st.energy;
        bool cheered = false;
        float joyBefore = st.joy;
        bool powered = false;
        for (float t = 0; t < 6.f; t += 1.f / 30.f) {  // plugged in: a jolt of power, star eyes, then the battery bar
            pet_feed_battery(q, 6.f, 1);
            pet_look_at(q, 0.2f * std::sin(t), 0, 1);
            pet_update(q, 1.f / 30.f);
            pet_get_state(q, &st);
            powered = powered || st.expression == PET_EXPR_EXCITED;
            if (powered && st.battery_ui > 0.7f) cheered = true;
        }
        const bool ok = energyLow < 0.4f && cheered && st.joy > joyBefore;
        std::printf("%-30s %s (energy %.2f at 6%%; plugged in: %s, joy %.2f -> %.2f)\n", "battery low -> tired; plug -> yum",
                    ok ? "ok" : "FAIL", energyLow, cheered ? "powered up + bar" : "no", joyBefore, st.joy);
        failures += !ok;
        pet_destroy(q);
    }
    {  // picked up after resting: it wakes up (the device has no cursor to notice you by)
        pet_t* q = pet_create(W, H, 9);
        pet_param_set(q, pet_param_find("pers.daysleep"), 15.f);
        pet_state_t st;
        bool slept = false, woke = false;
        for (float t = 0; t < 45.f; t += 1.f / 30.f) {
            const bool lift = t > 40.f && t < 40.6f;
            pet_feed_motion(q, lift ? 0.3f * std::sin(t * 20.f) : 0.f, lift ? 0.2f : 0.f, 1.f, 0, 0, 0);
            pet_update(q, 1.f / 30.f);
            pet_get_state(q, &st);
            if (st.asleep && t > 30.f && t < 40.f) slept = true;
            if (slept && t > 41.f && !st.asleep) woke = true;
        }
        std::printf("%-30s %s\n", "picked up -> wakes", slept && woke ? "ok" : "FAIL");
        failures += !(slept && woke);
        pet_destroy(q);
    }
    {  // shaken through the IMU, or carried (pet_feed_carried, for a host with no IMU, like a window
       // being dragged): either way the eyes slosh opposite to the motion, then settle
        auto eyeX = [](pet_t* q) {
            float b[4], u[4];
            pet_debug_eye_bounds(q, 1, b, u);
            return 0.5f * (b[0] + b[2]);
        };
        float swing[2] = {0, 0}, after[2] = {0, 0};
        for (int mode = 0; mode < 2; mode++) {
            pet_t* q = pet_create(W, H, 9);
            pet_set_auto(q, 0);
            for (int i = 0; i < 30; i++) {
                pet_feed_motion(q, 0, 0, 1, 0, 0, 0);
                pet_update(q, 1.f / 60.f);
            }
            const float rest = eyeX(q);
            for (float t = 0; t < 2.5f; t += 1.f / 60.f) {
                const float a = t < 0.8f ? 0.7f * std::sin(t * 25.f) : 0.f;
                if (mode == 0) pet_feed_motion(q, a, 0, 1, 0, 0, 0);
                else {
                    pet_feed_motion(q, 0, 0, 1, 0, 0, 0);
                    pet_feed_carried(q, a, 0);
                }
                pet_update(q, 1.f / 60.f);
                const float d = std::fabs(eyeX(q) - rest);
                if (t < 1.f) swing[mode] = std::fmax(swing[mode], d);
                else if (t > 2.2f) after[mode] = std::fmax(after[mode], d);
            }
            pet_destroy(q);
        }
        const bool ok = swing[0] > 15.f && swing[1] > 15.f && after[0] < 3.f && after[1] < 3.f;
        std::printf("%-30s %s (IMU swing %.0f px, carried %.0f px; settled to %.1f / %.1f px)\n", "shaken -> eyes jiggle",
                    ok ? "ok" : "FAIL", swing[0], swing[1], after[0], after[1]);
        failures += !ok;
    }
    {  // rolling new eyes: the reveal lands on exactly the rolled look, even if a poke cuts it short
        bool ok = true;
        for (int cut = 0; cut < 2; cut++) {
            pet_t* q = pet_create(W, H, 9);
            pet_param_set(q, pet_param_find("pers.moments"), 0.f);  // no idle head tilts mid-measurement
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            for (int i = 0; i < 30; i++) pet_update(q, 1.f / 60.f);
            std::vector<float> v(pet_param_count());
            for (int i = 0; i < pet_param_count(); i++) v[i] = pet_param_get(q, i);
            pet_roll_t r;
            pet_roll(777u, v.data(), &r);
            pet_play_reveal(q, v.data(), r.one_in);
            for (float t = 0; t < 4.f; t += 1.f / 60.f) {
                if (cut && t > 0.1f && t < 0.12f) pet_poke(q, 0.f, 0.f, 0.6f);
                pet_update(q, 1.f / 60.f);
            }
            pet_t* ref = pet_create(W, H, 9);  // the same look, set directly
            pet_params_transition(ref, v.data(), 0);
            pet_param_set(ref, pet_param_find("pers.moments"), 0.f);
            pet_param_set(ref, pet_param_find("pers.idle"), 0.f);
            float b1[4], u1[4], b2[4], u2[4];
            for (int i = 0; i < 120; i++) pet_update(ref, 1.f / 60.f);
            pet_set_expression(q, PET_EXPR_NEUTRAL, 0);
            pet_set_auto(q, 0);
            pet_set_auto(ref, 0);
            pet_show_expression_variant(q, PET_EXPR_NEUTRAL, 0, 10.f);  // the same neutral face on both, so the widths compare
            pet_show_expression_variant(ref, PET_EXPR_NEUTRAL, 0, 10.f);
            for (int i = 0; i < 120; i++) {
                pet_update(q, 1.f / 60.f);
                pet_update(ref, 1.f / 60.f);
            }
            pet_debug_eye_bounds(q, 1, b1, u1);
            pet_debug_eye_bounds(ref, 1, b2, u2);
            const float w1 = b1[2] - b1[0], w2 = b2[2] - b2[0];
            ok = ok && std::fabs(w1 - w2) < 3.f;
            pet_destroy(q);
            pet_destroy(ref);
        }
        std::printf("%-30s %s\n", "roll reveal lands on the look", ok ? "ok" : "FAIL");
        failures += !ok;
    }
    {  // haptics: taps, purrs, stutters, reel ticks... and quiet when nothing's happening
        auto run = [&](std::function<void(pet_t*, float)> feed, float secs, float& peak, float& mean, int& pulses) {
            pet_t* q = pet_create(W, H, 9);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            for (int i = 0; i < 30; i++) pet_update(q, 1.f / 60.f);
            pet_haptic(q);
            peak = mean = 0.f;
            pulses = 0;
            bool on = false;
            int n = 0;
            for (float t = 0; t < secs; t += 1.f / 60.f, n++) {
                feed(q, t);
                pet_update(q, 1.f / 60.f);
                const float h = pet_haptic(q);
                peak = std::fmax(peak, h);
                mean += h;
                if (h > 0.15f && !on) pulses++;
                on = h > 0.15f;
            }
            mean /= (float)n;
            pet_destroy(q);
        };
        float pk[5], mn[5];
        int np[5];
        run([](pet_t* q, float t) { pet_feed_touch(q, t > 0.1f && t < 0.18f, 0.1f, 0.1f); }, 0.6f, pk[0], mn[0], np[0]);
        run([](pet_t* q, float t) { pet_feed_touch(q, 1, 0.5f * std::cos(t * 6.f), 0.5f * std::sin(t * 6.f)); }, 2.f, pk[1], mn[1], np[1]);
        run([](pet_t* q, float) { pet_feed_temperature(q, 3.f); }, 2.f, pk[2], mn[2], np[2]);
        run([](pet_t* q, float t) {
            if (t < 0.02f) {
                std::vector<float> v(pet_param_count());
                for (int i = 0; i < pet_param_count(); i++) v[i] = pet_param_get(q, i);
                pet_roll(99u, v.data(), nullptr);
                pet_play_reveal(q, v.data(), 50.f);
            }
        }, 3.f, pk[3], mn[3], np[3]);
        run([](pet_t* q, float t) { pet_look_at(q, 0.2f * std::sin(t), 0, 1); }, 6.f, pk[4], mn[4], np[4]);
        const bool ok = pk[0] > 0.6f && mn[1] > 0.15f && np[2] >= 5 && np[3] >= 6 && pk[3] > 0.7f && pk[4] < 0.05f;
        std::printf("%-30s %s (poke %.2f, purr avg %.2f, cold stutters %d, reveal ticks %d, idle peak %.2f)\n",
                    "haptics", ok ? "ok" : "FAIL", pk[0], mn[1], np[2], np[3], pk[4]);
        failures += !ok;
    }
    {  // dozing off: after the idle timeout it yawns first, then sleeps
        pet_t* q = pet_create(W, H, 9);
        pet_param_set(q, pet_param_find("pers.daysleep"), 10.f);
        pet_state_t st;
        bool yawned = false;
        for (float t = 0; t < 22.f; t += 1.f / 60.f) {
            pet_update(q, 1.f / 60.f);
            pet_get_state(q, &st);
            if (t > 10.5f && t < 14.f && !st.asleep && st.expression == PET_EXPR_SLEEPY) yawned = true;
        }
        const bool ok = yawned && st.asleep;
        std::printf("%-30s %s\n", "idle -> yawns, then sleeps", ok ? "ok" : "FAIL");
        failures += !ok;
        pet_destroy(q);
    }
    {  // no periodic blinks in moods where they'd look odd (joy arcs, surprise...)
        int blinkFrames[2] = {0, 0};
        const pet_expr_t moods[2] = {PET_EXPR_NEUTRAL, PET_EXPR_JOY};
        for (int m = 0; m < 2; m++) {
            pet_t* q = pet_create(W, H, 9);
            pet_set_expression(q, moods[m], 0);
            pet_state_t st;
            for (float t = 0; t < 30.f; t += 1.f / 60.f) {
                pet_look_at(q, 0.1f * std::sin(t), 0, 1);  // keep it company so it doesn't doze off
                pet_update(q, 1.f / 60.f);
                pet_get_state(q, &st);
                if (st.blink > 0.5f) blinkFrames[m]++;
            }
            pet_destroy(q);
        }
        const bool ok = blinkFrames[0] > 20 && blinkFrames[1] == 0;
        std::printf("%-30s %s (neutral %d blink frames, joy %d)\n", "blinks only where they fit", ok ? "ok" : "FAIL",
                    blinkFrames[0], blinkFrames[1]);
        failures += !ok;
    }
    {  // idle bits: left alone it does little things by itself, never the same twice
       // in a row, always back to neutral after; and any attention cuts one short
        pet_t* q = pet_create(W, H, 5);
        pet_state_t st;
        int started = 0, repeats = 0, prev = -1, cur = -1, stuck = 0, offFor = 0;
        bool seenBit[64] = {};
        for (float t = 0; t < 150.f; t += 1.f / 60.f) {
            pet_look_at(q, 0, 0, 0);
            pet_update(q, 1.f / 60.f);
            pet_get_state(q, &st);
            if (st.idle_anim >= 0 && st.idle_anim != cur) {
                started++;
                repeats += st.idle_anim == prev;
                prev = st.idle_anim;
                seenBit[st.idle_anim] = true;
            }
            cur = st.idle_anim;
            // A quick face of his own for a second or two is fine; one that never goes back to
            // neutral isn't.
            offFor = cur < 0 && st.expression != PET_EXPR_NEUTRAL && !st.asleep ? offFor + 1 : 0;
            if (t > 20.f && t < 70.f && offFor > 60 * 45) stuck++;  // a mood spell holds a face up to 40 s, so 45 s is stuck
        }
        int kinds = 0;
        for (bool b : seenBit) kinds += b;
        // a moving cursor (someone's here) ends the bit at once
        pet_play_idle_anim(q, -1);
        pet_destroy(q);
        q = pet_create(W, H, 5);
        for (int i = 0; i < 30; i++) pet_update(q, 1.f / 60.f);
        bool cut = false;
        for (float t = 0; t < 40.f && !cut; t += 1.f / 60.f) {
            pet_get_state(q, &st);
            const bool playing = st.idle_anim >= 0;
            pet_look_at(q, playing ? 0.5f : 0.f, 0, playing ? 1.f : 0.f);
            pet_update(q, 1.f / 60.f);
            pet_get_state(q, &st);
            if (playing) cut = st.idle_anim < 0;
            if (playing && !cut) break;
        }
        const bool ok = started >= 4 && repeats == 0 && kinds >= 4 && stuck < 60 && cut;
        std::printf("%-30s %s (%d bits, %d kinds, %d repeats, attention cuts it: %s)\n", "idle -> little animations",
                    ok ? "ok" : "FAIL", started, kinds, repeats, cut ? "yes" : "no");
        failures += !ok;
        pet_destroy(q);
    }
    for (const auto& c : cases) {
        pet_t* q = pet_create(W, H, 9);
        pet_set_auto(q, 0);
        float t = 0;
        bool seen = false;
        pet_state_t st;
        for (; t < c.seconds; t += 1.f / 60.f) {
            c.feed(q, t);
            pet_update(q, 1.f / 60.f);
            pet_get_state(q, &st);
            if (c.anytime && t > c.seconds * 0.66f && c.pass(st)) seen = true;
        }
        const bool ok = c.anytime ? seen : c.pass(st);
        std::printf("%-30s %s (showing %s%s, gaze x %.2f, roll %.0f)\n", c.name, ok ? "ok" : "FAIL",
                    pet_expr_name(st.expression), st.asleep ? ", asleep" : "", st.gaze_x, st.head_roll);
        failures += !ok;
        pet_destroy(q);
    }

    // timing: 600 frames of idle life with a moving target, full-frame RGB565
    pet_set_auto(p, 1);
    std::vector<uint16_t> fb(W * H);
    double updateMs = 0, renderMs = 0, dirtyPct = 0;
    const int frames = 600;
    for (int f = 0; f < frames; f++) {
        const float t = f / 60.f;
        pet_look_at(p, 0.8f * std::sin(t * 1.3f), 0.5f * std::cos(t * 0.7f), 1);
        auto a = std::chrono::steady_clock::now();
        pet_update(p, 1.f / 60.f);
        auto b = std::chrono::steady_clock::now();
        int x, y, w, h;
        if (pet_take_dirty_rect(p, &x, &y, &w, &h)) {
            pet_render(p, fb.data() + y * W + x, W * 2, x, y, w, h, PET_FMT_RGB565_SWAPPED, 1);
            dirtyPct += 100.0 * w * h / (W * H);
        }
        auto c = std::chrono::steady_clock::now();
        updateMs += std::chrono::duration<double, std::milli>(b - a).count();
        renderMs += std::chrono::duration<double, std::milli>(c - b).count();
    }
    std::printf("per frame: update %.3f ms, render (dirty rect only) %.3f ms, avg dirty area %.0f%%\n",
                updateMs / frames, renderMs / frames, dirtyPct / frames);
    pet_destroy(p);
    {  // animation craft: eye darts that lead the head, two eyes that aren't a copy, blinks that squash
        pet_t* q = pet_create(W, H, 5);
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        pet_param_set(q, pet_param_find("pers.moments"), 0.f);
        pet_set_feel(q, 0.6f, 0.9f, 0.6f);
        for (int i = 0; i < 120; i++) pet_update(q, 1.f / 60.f);
        auto pupilInEye = [&](int e) {
            float b[4], u[4];
            pet_debug_eye_bounds(q, e, b, u);
            return (0.5f * (u[0] + u[2]) - 0.5f * (b[0] + b[2])) / (0.5f * (b[2] - b[0]));
        };
        auto eyeX = [&](int e) {
            float b[4], u[4];
            pet_debug_eye_bounds(q, e, b, u);
            return 0.5f * (b[0] + b[2]);
        };
        const float p0 = pupilInEye(1), q0 = pupilInEye(0), x0 = eyeX(1);
        pet_event(q, PET_EVENT_LOOK_AROUND, 1.f);
        float pAt[8], xAt[8], lag = 0.f;
        for (int f = 0; f < 8; f++) {
            pet_update(q, 1.f / 60.f);
            pAt[f] = pupilInEye(1) - p0;
            xAt[f] = eyeX(1) - x0;
            if (f == 0) {  // the eye on the side it's looking toward moves first
                const float d1 = pupilInEye(1) - p0, d0 = pupilInEye(0) - q0;
                lag = (d1 + d0 > 0.f) ? std::fabs(d1) - std::fabs(d0) : std::fabs(d0) - std::fabs(d1);
            }
        }
        // The dart: most of the way there within 3 frames, while the eye itself (the head) has
        // barely moved. The pupils rarely start centred, so how far they go varies; how quickly
        // they get there doesn't.
        const bool dart = std::fabs(pAt[2]) > 0.8f * std::fabs(pAt[7]) && std::fabs(pAt[7]) > 0.15f && std::fabs(xAt[2]) < 3.f;
        pet_destroy(q);
        // a blink squashes the whole eye (to under half its height halfway), rather than a lid cutting it
        q = pet_create(W, H, 5);
        pet_set_auto(q, 0);
        for (int i = 0; i < 60; i++) pet_update(q, 1.f / 60.f);
        float b[4], u[4];
        pet_debug_eye_bounds(q, 1, b, u);
        const float h0 = b[3] - b[1];
        pet_event(q, PET_EVENT_BLINK, 1);
        float hMin = 1e9f;
        for (int i = 0; i < 20; i++) {
            pet_update(q, 1.f / 60.f);
            pet_debug_eye_bounds(q, 1, b, u);
            hMin = std::fmin(hMin, b[3] - b[1]);
        }
        pet_destroy(q);
        const bool squash = hMin < 0.25f * h0;
        std::printf("%-30s %s (dart %.0f%% of the way in 3 frames, head moved %.1f px; far eye trails %d; blink squashes to %.0f%%)\n",
                    "eye darts, blinks squash", dart && squash && lag > 0.f ? "ok" : "FAIL",
                    100.f * std::fabs(pAt[2]) / std::fmax(std::fabs(pAt[7]), 1e-3f), std::fabs(xAt[2]), lag > 0.f,
                    100.f * hMin / h0);
        failures += !(dart && squash && lag > 0.f);
    }
    {  // thrown: a gentle toss is fun, too high is scary, spinning in the air makes it dizzy, a hard drop scares it
        struct Case {
            const char* name;
            float height, spins;
            int dropped, must, mustNot;
        } cases[] = {
            {"gentle toss -> fun", 0.15f, 0.f, 0, PET_EXPR_JOY, PET_EXPR_SCARED},
            {"high toss -> scared", 0.8f, 0.f, 0, PET_EXPR_SCARED, PET_EXPR_JOY},
            {"spun in the air -> dizzy", 0.15f, 2.f, 0, PET_EXPR_DIZZY, PET_EXPR_SCARED},
            {"dropped hard -> scared", 0.6f, 0.f, 1, PET_EXPR_SCARED, PET_EXPR_JOY},
            {"dropped into a hand -> eek", 0.05f, 0.f, 1, PET_EXPR_SURPRISED, PET_EXPR_SCARED},
        };
        for (const Case& c : cases) {
            pet_t* q = pet_create(W, H, 31);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            for (int f = 0; f < 60; f++) {  // lying flat, still
                pet_feed_motion(q, 0, 0, 1, 0, 0, 0);
                pet_update(q, 1.f / 60.f);
            }
            pet_debug_toss(q, c.height, c.spins, c.dropped);
            bool must = false, mustNot = false, dizzyAfterFun = false;
            for (int f = 0; f < 60 * 4; f++) {
                pet_feed_motion(q, 0, 0, 1, 0, 0, 0);  // the simulated throw overrides this while it lasts
                pet_update(q, 1.f / 60.f);
                pet_state_t st;
                pet_get_state(q, &st);
                must = must || st.expression == c.must;
                mustNot = mustNot || st.expression == c.mustNot;
                dizzyAfterFun = dizzyAfterFun || st.expression == PET_EXPR_DIZZY;
            }
            pet_destroy(q);
            const bool ok = must && !mustNot && (c.spins > 0.f || !dizzyAfterFun);
            std::printf("%-30s %s\n", c.name, ok ? "ok" : "FAIL");
            failures += !ok;
        }
        {  // the push of a throw alone (lifted quickly, no free fall) is at most a knock, never "in the air"
            pet_t* q = pet_create(W, H, 32);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            bool joy = false, scared = false;
            for (int f = 0; f < 60 * 3; f++) {
                const float tt = f / 60.f;
                pet_feed_motion(q, 0, 0, tt > 1.f && tt < 1.12f ? 2.f : 1.f, 0, 0, 0);
                pet_update(q, 1.f / 60.f);
                pet_state_t st;
                pet_get_state(q, &st);
                joy = joy || st.expression == PET_EXPR_JOY;
                scared = scared || st.expression == PET_EXPR_SCARED || st.expression == PET_EXPR_DIZZY;
            }
            pet_destroy(q);
            std::printf("%-30s %s\n", "lifted quickly -> not a throw", !joy && !scared ? "ok" : "FAIL");
            failures += joy || scared;
        }
        {  // shaken hard up and down: every stroke dips under 0.4 g for an instant, but it's a shake: dizzy
            pet_t* q = pet_create(W, H, 33);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            bool dizzy = false, flew = false;
            for (int f = 0; f < 60 * 3; f++) {
                const float tt = f / 60.f;
                pet_feed_motion(q, 0, 0, tt < 2.f ? 1.f + 1.4f * std::sin(tt * 6.2832f * 3.5f) : 1.f, 0, 0, 0);
                pet_update(q, 1.f / 60.f);
                pet_state_t st;
                pet_get_state(q, &st);
                dizzy = dizzy || st.expression == PET_EXPR_DIZZY;
                flew = flew || st.expression == PET_EXPR_JOY || st.expression == PET_EXPR_SCARED;
            }
            pet_destroy(q);
            std::printf("%-30s %s\n", "shaken up and down -> dizzy", dizzy && !flew ? "ok" : "FAIL");
            failures += !(dizzy && !flew);
        }
    }
    {  // left alone, now and then (not often: it's mostly up to something) it just chills: looking straight
       // ahead, a plain face, nothing going on
        pet_t* q = pet_create(W, H, 21);
        pet_param_set(q, pet_param_find("pers.daysleep"), 3000.f);  // puts off dozing, though he still gets drowsy after a few minutes alone
        int chillFrames = 0, offCentre = 0, busy = 0, spells = 0;
        bool was = false;
        float maxOff = 0.f;
        for (int f = 0; f < 60 * 400; f++) {  // nearly seven minutes, before it's drowsy
            pet_update(q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(q, &st);
            const bool now = st.chill > 0.5f;
            spells += now && !was;
            was = now;
            if (!now) continue;
            chillFrames++;
            const float off = std::sqrt(st.gaze_x * st.gaze_x + st.gaze_y * st.gaze_y);
            maxOff = std::fmax(maxOff, off);
            offCentre += off > 0.15f && st.chill > 0.9f && st.blink < 0.3f;  // once settled in, and not mid-blink (a blink dips the pupils)
            busy += st.idle_anim >= 0 || st.expression != PET_EXPR_NEUTRAL;
        }
        pet_destroy(q);
        const float secs = chillFrames / 60.f;
        const bool ok = spells >= 1 && secs > 6.f && secs < 120.f && offCentre < chillFrames / 50 && busy == 0;
        std::printf("%-30s %s (%d spells, %.0f s of 400; gaze at most %.2f off centre, idle bits/moods %d)\n",
                    "alone -> chills, eyes ahead", ok ? "ok" : "FAIL", spells, secs, maxOff, busy);
        failures += !ok;
    }
    {  // its mood of the moment drifts, and it's busy: little stories (sometimes one straight after
       // another), each one playing out and back to its resting face; touch it after it's tried to get
       // your attention and it's overjoyed
        auto bitIndex = [](const char* name) {
            for (int i = 0; i < pet_idle_anim_count(); i++)
                if (!std::strcmp(pet_idle_anim_name(i), name)) return i;
            return -1;
        };
        pet_t* q = pet_create(W, H, 77);
        pet_param_set(q, pet_param_find("pers.daysleep"), 3000.f);
        int changes = 0, lastMood = -1, bits = 0, chains = 0, lastBit = -1;
        bool seenMood[16] = {};
        float endedAt = -10.f;
        int endedBit = -1;
        static const char* const kPairs[][2] = {{"Fly", "Proud moment"},      {"Bug on the glass", "Proud moment"},
                                                {"Dozes off", "Big stretch"}, {"Practises faces", "Wink"},
                                                {"Itch", "Sneeze"},           {"Giggle fit", "Hum"},
                                                {"Grumble", "Eye roll"},      {"Shooting star", "Daydream"}};
        for (int f = 0; f < 60 * 1200; f++) {  // twenty minutes alone (not drowsy yet)
            pet_update(q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(q, &st);
            const float t = f / 60.f;
            if (st.idle_mood != lastMood) {
                changes += lastMood >= 0;
                lastMood = st.idle_mood;
                if (st.idle_mood >= 0 && st.idle_mood < 16) seenMood[st.idle_mood] = true;
            }
            if (st.idle_anim != lastBit) {
                if (lastBit >= 0) {
                    endedAt = t;
                    endedBit = lastBit;
                }
                if (st.idle_anim >= 0) {
                    bits += t < 400.f;
                    if (endedBit >= 0 && t - endedAt < 1.2f)
                        for (auto& pr : kPairs)
                            chains += !std::strcmp(pet_idle_anim_name(endedBit), pr[0]) &&
                                      !std::strcmp(pet_idle_anim_name(st.idle_anim), pr[1]);
                }
                lastBit = st.idle_anim;
            }
        }
        pet_destroy(q);
        int kinds = 0;
        for (bool b : seenMood) kinds += b;
        // every story plays out (either way round) and it's back to its resting face after
        int broken = 0;
        for (int i = bitIndex("Bug on the glass"); i >= 0 && i < pet_idle_anim_count(); i++)
            for (int seed = 1; seed <= 2; seed++) {
                pet_t* r = pet_create(W, H, (uint32_t)(seed * 31 + i));
                pet_param_set(r, pet_param_find("pers.daysleep"), 3000.f);
                for (int k = 0; k < 30; k++) pet_update(r, 1.f / 60.f);
                pet_play_idle_anim(r, i);
                pet_state_t st;
                float t = 0.f;
                for (; t < 12.f; t += 1.f / 60.f) {
                    pet_update(r, 1.f / 60.f);
                    pet_get_state(r, &st);
                    if (st.idle_anim != i) break;
                }
                for (int k = 0; k < 90; k++) pet_update(r, 1.f / 60.f);
                pet_get_state(r, &st);
                if (t >= 12.f || st.asleep) {
                    broken++;
                    std::printf("    %s didn't play out (seed %d)\n", pet_idle_anim_name(i), seed);
                }
                pet_destroy(r);
            }
        // tries to get your attention, and you come: overjoyed (and cheerful)
        pet_t* a = pet_create(W, H, 5);
        pet_param_set(a, pet_param_find("pers.daysleep"), 3000.f);
        for (int k = 0; k < 60; k++) pet_update(a, 1.f / 60.f);
        pet_play_idle_anim(a, bitIndex("Ahem"));
        for (int k = 0; k < 150; k++) pet_update(a, 1.f / 60.f);
        pet_event(a, PET_EVENT_POKE, 1.f);
        bool joyful = false;
        pet_state_t st;
        for (int k = 0; k < 30; k++) {
            pet_update(a, 1.f / 60.f);
            pet_get_state(a, &st);
            joyful = joyful || st.expression == PET_EXPR_HAPPY;
        }
        const bool cheerful = !std::strcmp(pet_idle_mood_name(st.idle_mood), "Cheerful");
        // a mood picked to see it stays put
        pet_set_idle_mood(a, 5);
        for (int k = 0; k < 60 * 90; k++) pet_update(a, 1.f / 60.f);
        pet_get_state(a, &st);
        const bool held = st.idle_mood == 5;
        pet_destroy(a);
        const bool ok = changes >= 3 && kinds >= 4 && bits >= 20 && chains >= 1 && broken == 0 && joyful && cheerful && held;
        std::printf("%-30s %s (in 20 min alone: %d mood changes, %d moods, %d stories in the first 400 s, %d follow-ups; "
                    "%d broken; ahem then a poke: overjoyed %d, cheerful %d; a picked mood held %d)\n",
                    "moods drift, always up to sth", ok ? "ok" : "FAIL", changes, kinds, bits, chains, broken, joyful,
                    cheerful, held);
        failures += !ok;
    }
    {  // a spell in a mood: left alone a good while it settles into a whole face for a while (and back after);
       // plugged in: a charge of power, star eyes, then the battery bar
        pet_t* q = pet_create(W, H, 14);
        pet_param_set(q, pet_param_find("pers.daysleep"), 3000.f);
        int longest = 0, run = 0, spells = 0;
        for (int f = 0; f < 60 * 600; f++) {  // ten minutes alone
            pet_update(q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(q, &st);
            run = st.idle_anim < 0 && st.expression != PET_EXPR_NEUTRAL && !st.asleep ? run + 1 : 0;
            spells += run == 60 * 8;  // a face held 8 s on its own is a spell; quick faces last a second or two
            longest = std::max(longest, run);
        }
        pet_destroy(q);
        q = pet_create(W, H, 15);
        pet_feed_battery(q, 60.f, 0);
        for (int i = 0; i < 120; i++) pet_update(q, 1.f / 60.f);
        pet_feed_battery(q, 60.f, 1);
        bool stars = false, bar = false;
        for (int f = 0; f < 60 * 10; f++) {  // (he's only just booted: the bolts wait for his wake-up, and any little story he's in)
            pet_feed_battery(q, 60.f, 1);
            pet_update(q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(q, &st);
            stars = stars || st.expression == PET_EXPR_EXCITED;
            bar = bar || (f > 60 * 3 && st.battery_ui > 0.5f);
        }
        pet_destroy(q);
        const bool ok = spells >= 2 && longest < 60 * 45 && stars && bar;
        std::printf("%-30s %s (%d spells in 10 min alone, longest %.0f s; plugged in: star eyes %d, battery bar after %d)\n",
                    "mood spells, plugged in", ok ? "ok" : "FAIL", spells, longest / 60.f, stars, bar);
        failures += !ok;
    }
    // plugged in by day: it stays up and busy however long it's left alone; unplugged it naps, and at
    // night it still goes to bed. Plugging it in wakes a nap it took by itself in the day.
    {
        struct Case { const char* name; bool plugged; double tod; bool plugLate; bool wantAsleep; bool boardDoze = false; };
        const Case cs[] = {
            {"day, unplugged", false, 10 * 3600.0, false, true},
            {"day, plugged in", true, 10 * 3600.0, false, false},
            {"night, plugged in", true, 1 * 3600.0, false, true},
            {"day, nap then plugged in", false, 10 * 3600.0, true, false},
            {"day, board dozed him, plugged in", false, 10 * 3600.0, true, false, true},  // (main.c's battery doze)
        };
        bool ok = true;
        std::string out;
        for (const Case& c : cs) {
            pet_t* q = pet_create(W, H, 21);
            pet_param_set(q, pet_param_find("pers.daysleep"), 30.f);
            pet_state_t st;
            int sleepyAtEnd = 0;
            const double day0 = 1.8e9 - std::fmod(1.8e9, 86400.0);  // (a midnight, UTC)
            for (float t = 0; t < 180.f; t += 1.f / 60.f) {
                pet_feed_time(q, day0 + c.tod + t, 0);
                pet_feed_battery(q, 70.f, c.plugged || (c.plugLate && t > 150.f));
                if (c.boardDoze && t > 5.f && t < 5.01f) pet_event(q, PET_EVENT_SLEEP, 1.f);
                pet_update(q, 1.f / 60.f);
                pet_get_state(q, &st);
                if (t > 120.f && t < 150.f) sleepyAtEnd += st.expression == PET_EXPR_SLEEPY && !st.asleep;
            }
            const bool asleep = st.asleep != 0;
            const bool pass = asleep == c.wantAsleep && (c.wantAsleep || c.plugLate || sleepyAtEnd < 60);
            ok = ok && pass;
            char buf[96];
            std::snprintf(buf, sizeof buf, "%s%s: %s%s", out.empty() ? "" : ", ", c.name, asleep ? "asleep" : "awake",
                          pass ? "" : " (!)");
            out += buf;
            pet_destroy(q);
        }
        std::printf("%-30s %s (%s)\n", "plugged in by day: stays up", ok ? "ok" : "FAIL", out.c_str());
        failures += !ok;
    }
    failures += listenChecks();
    failures += memoryChecks();
    failures += voiceChecks();
    failures += deviceChecks();
    std::printf(failures ? "FAIL\n" : "OK\n");
    return failures ? 1 : 0;
}

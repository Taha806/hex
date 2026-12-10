// Renders the pet to raw video frames (RGB24, 60 fps) on stdout, to judge motion
// properly: a still frame can't show whether he feels alive. It runs the real engine
// on this computer, so you can watch a change without flashing the board. Everything
// outside the round screen is filled with dark grey. From the repo root:
//
//   mkdir -p build && clang++ -std=c++17 -O2 -fno-exceptions -fno-rtti -Icore/include -Icore/src \
//       core/src/*.cpp tools/render_video.cpp -o build/render_video
//   build/render_video idle 30 466 | ffmpeg -f rawvideo -pix_fmt rgb24 -s 466x466 -r 60 -i - \
//       -pix_fmt yuv420p -crf 18 build/idle.mp4
//
// The arguments are the scenario, how many seconds to render, and the frame size in
// pixels (466 by default, the board's screen). Give ffmpeg the same size after -s.
//
// Scenarios:
//   idle   nobody around: its own life (looks, darts, micro-saccades, idle bits)
//   watch  someone in front of it, moving the mouse about now and then
//   touch  pokes, a double tap, petting
//   pokes  a boop on the nose, a poke in the eye, a poke off to the side, then petting and letting go
//   faces  every face of every expression in turn
//   greets back after 10 minutes, 3 hours, 3 days, 10 days (6 s each)
//   dizzy  shaken (1.6 s), then it comes to (every 9 s)
//   sleep  dozes off, sleeps a while, then is woken (every 26 s)
//   clock  "what's the time?" as the minute turns, a 12 s timer counting down, its alarm, stopped
//   boot   the first boot: it comes alive, the ball of light splits into its eyes, its first moments
//   poweron  later power-ons: the speck pops, a little Saturn, its ring snaps into the eyes (every 6 s)
//   roll   new eyes, twice: they melt into the ball and it splits into the new look (the second rare)
//   snore  dozes off, sleeps a good while, is woken at 40 s
//   toss   thrown: three gentle tosses (fun), a high one (scared), one spinning (dizzy), a drop
//   battery  the PWR press at full, about half and low, then nearly empty (he brings it up
//          himself), then plugged in (8 s each)
//   dance  music at 118 bpm from 1 s to 15 s (a kick on the beat, a hat between), then quiet
//   dream  asleep a while: dreams (its eyes flicker under the lids, a smile, a twitch, a frown)
//   holidays  each holiday's eyes in turn (4 s each)
//   fireworks New Year's midnight fireworks (as if it were midnight, 6 s in)
//   ears   little noises to its left and right, in turn
//   moods  every expression in turn
//   bits   every idle animation in turn (a 4th argument: the one to start from; a 5th, 1: only that one)
//   look   a look round the room every 5 s (darts, the head following)
//
// PET_PARAMS="d3.yaw=70,d3.pitch=70" sets engine parameters first (any name pet_param_find
// knows). PET_AUDIO=out.raw also records his sounds (mono 16-bit, 48 kHz) to mix in with
// ffmpeg: -f s16le -ar 48000 -ac 1 -i out.raw
//
// To add a scenario, add an `else if (mode == "...")` branch to the frame loop in main():
// it runs once per frame, before pet_update(), with the frame number f and the time t in
// seconds, and feeds whatever inputs the scene needs. Then list it here and in the usage line.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "pet.h"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s idle|watch|touch|pokes|greets|dizzy|sleep|clock|boot|poweron|roll|snore|toss|dance|dream|holidays|fireworks|battery|ears|faces|moods|bits|look seconds [size] > frames.rgb\n", argv[0]);
        return 1;
    }
    const std::string mode = argv[1];
    const float secs = (float)std::atof(argv[2]);
    const int R = argc > 3 ? std::atoi(argv[3]) : 466;
    pet_t* p = pet_create(R, R, 11);
    pet_param_set(p, pet_param_find("pers.daysleep"), 900.f);  // 15 min before dozing off, so he stays up for the video
    if (const char* env = std::getenv("PET_PARAMS")) {  // key=value,key=value
        std::string all = env;
        size_t at = 0;
        while (at < all.size()) {
            const size_t end = std::min(all.find(',', at), all.size()), eq = all.find('=', at);
            if (eq < end) pet_param_set(p, pet_param_find(all.substr(at, eq - at).c_str()), (float)std::atof(all.c_str() + eq + 1));
            at = end + 1;
        }
    }
    std::vector<uint8_t> rgba((size_t)R * R * 4), rgb((size_t)R * R * 3);
    const float c = 0.5f * (float)R, r2 = 0.25f * (float)R * (float)R;
    double now = 1.8e9;
    for (int i = 0; i < 120; i++) pet_update(p, 1.f / 60.f);  // two seconds to settle in, not recorded
    const int frames = (int)(secs * 60.f);
    FILE* audio = std::getenv("PET_AUDIO") ? std::fopen(std::getenv("PET_AUDIO"), "wb") : nullptr;
    std::vector<int16_t> pcm(800);  // one frame's worth at 48 kHz
    int bit = (mode == "bits" && argc > 4) ? std::atoi(argv[4]) : 0;  // bits: which one to start from
    const bool oneBit = mode == "bits" && argc > 5 && std::atoi(argv[5]) != 0;  // bits: just that one, over and over
    for (int f = 0; f < frames; f++) {
        const float t = (float)f / 60.f;
        now += 1.0 / 60.0;
        pet_feed_time(p, now, 0);
        if (mode == "watch") {  // a person: still for a while, then moving the mouse about
            const float ph = std::fmod(t, 9.f);
            if (ph < 3.5f) pet_look_at(p, 0.5f * std::sin(t * 1.3f) + 0.25f * std::sin(t * 3.1f), 0.2f * std::cos(t * 0.9f), 1.f);
            else pet_look_at(p, 0.05f, -0.05f, 1.f);
        } else if (mode == "touch") {
            const float ph = std::fmod(t, 12.f);
            const bool tap1 = ph > 1.f && ph < 1.08f, tap2 = ph > 4.f && ph < 4.08f, tap3 = ph > 4.3f && ph < 4.38f;
            const bool rub = ph > 7.f && ph < 9.5f;
            pet_feed_touch(p, tap1 || tap2 || tap3 || rub, rub ? 0.25f * std::sin(t * 7.f) : 0.15f,
                           rub ? 0.04f * std::sin(t * 3.f) : 0.1f);
        } else if (mode == "pokes") {
            const float ph = std::fmod(t, 14.f);
            struct Tap { float at, x, y; } taps[] = {{0.8f, 0.f, 0.06f}, {3.6f, 0.4f, 0.08f}, {6.4f, 0.75f, -0.55f}};
            bool down = false;
            float x = 0.f, y = 0.f;
            for (const Tap& tp : taps)
                if (ph > tp.at && ph < tp.at + 0.08f) down = true, x = tp.x, y = tp.y;
            if (ph > 9.f && ph < 11.6f) down = true, x = -0.35f + 0.22f * std::sin((ph - 9.f) * 7.f), y = 0.05f;  // petting, on its left
            pet_feed_touch(p, down, x, y);
        } else if (mode == "greets") {
            const double away[] = {600.0, 3 * 3600.0, 3 * 86400.0, 10 * 86400.0};
            const int i = f / 360, k = f % 360;
            if (i < 4 && k == 0) pet_memory_time_travel(p, away[i]);
            if (k > 6) pet_look_at(p, 0.08f * std::sin(t * 2.f), 0.05f, 1.f);  // someone's back in front of him
            else pet_look_at(p, 0.f, 0.f, 0.f);
        } else if (mode == "dizzy") {
            const float ph = std::fmod(t, 9.f);
            pet_feed_motion(p, ph > 0.3f && ph < 1.9f ? 1.3f * std::sin(t * 31.4f) : 0.f, 0, 1, 0, 0, 0);
        } else if (mode == "sleep") {
            const int k = f % (26 * 60);
            if (k == 30) pet_event(p, PET_EVENT_SLEEP, 1.f);
            if (k == 60 * 19) pet_event(p, PET_EVENT_WAKE, 1.f);
        } else if (mode == "clock") {
            if (f == 0) {
                pet_param_set(p, pet_param_find("clock.24h"), 1.f);
                now = 1761489120.0 + 57.5;  // 14:32:57.5: the minute turns while it shows the time
            }
            if (f == 30) pet_show_time(p);
            if (f == 60 * 6) pet_timer_start(p, 12.f);
            if (f == 60 * 6 + 20) pet_show_timer(p);
            if (f == 60 * 13) pet_show_timer(p);  // and again for the last few seconds
            pet_feed_button(p, f >= 60 * 22 && f < 60 * 22 + 5);  // a click stops the alarm
        } else if (mode == "snore") {  // dozes off, sleeps a good while, woken at 40 s
            if (f == 30) pet_event(p, PET_EVENT_SLEEP, 1.f);
            if (f == 60 * 40) pet_event(p, PET_EVENT_WAKE, 1.f);
        } else if (mode == "toss") {  // three gentle tosses, a high one, one with a spin, a drop
            if (f == 60) pet_debug_toss(p, 0.12f, 0.f, 0);
            if (f == 60 * 4) pet_debug_toss(p, 0.15f, 0.f, 0);
            if (f == 60 * 7) pet_debug_toss(p, 0.18f, 0.f, 0);
            if (f == 60 * 10) pet_debug_toss(p, 0.8f, 0.f, 0);
            if (f == 60 * 15) pet_debug_toss(p, 0.18f, 2.f, 0);
            if (f == 60 * 21) pet_debug_toss(p, 0.6f, 0.f, 1);
        } else if (mode == "dance") {
            float db = -52.f + 1.5f * std::sin(t * 97.f);
            if (t > 1.f && t < 15.f) {
                const float beat = 60.f / 118.f, ph = std::fmod(t, beat), half = std::fmod(t + 0.5f * beat, beat);
                if (ph < 0.12f) db = std::max(db, -20.f - 60.f * ph);
                if (half < 0.06f) db = std::max(db, -36.f - 80.f * half);
            }
            pet_feed_sound(p, db);
        } else if (mode == "battery") {  // PWR at full, about half, low; nearly empty (no press: he says so himself); plugged in
            const float pcts[] = {100.f, 55.f, 25.f, 8.f};
            const int i = f / (8 * 60), k = f % (8 * 60);
            if (i < 4) {
                pet_feed_battery(p, pcts[i], 0);
                if (k == 40 && i < 3) pet_event(p, PET_EVENT_BATTERY, 1.f);
            } else {
                pet_feed_battery(p, 30.f, k >= 40 ? 1 : 0);
            }
        } else if (mode == "dream") {
            if (f == 30) pet_event(p, PET_EVENT_SLEEP, 1.f);
        } else if (mode == "fireworks") {
            if (f == 0) pet_preview_holiday(p, 1);
            if (f == 360) pet_play_fireworks(p);
        } else if (mode == "holidays") {
            if (f % 240 == 0) pet_preview_holiday(p, 1 + (f / 240) % (pet_holiday_count() - 1));
        } else if (mode == "ears") {
            const float ph = std::fmod(t, 3.f);
            const bool noisy = t > 1.f && ph < 0.15f;
            pet_feed_sound(p, noisy ? -45.f : -55.f);
            if (noisy) pet_feed_sound_direction(p, ((int)(t / 3.f) % 2) ? 0.8f : -0.8f, 0.6f);
        } else if (mode == "boot") {
            if (f == 0) pet_play_boot(p, 30.f);
        } else if (mode == "poweron") {
            if (f % 360 == 0) pet_play_poweron(p);  // again every 6 s
        } else if (mode == "roll") {
            if (f % 300 == 60) {
                std::vector<float> v(pet_param_count());
                for (int i = 0; i < (int)v.size(); i++) v[i] = pet_param_get(p, i);
                pet_roll_t r;
                pet_roll(1234u + (uint32_t)f, v.data(), &r);
                pet_play_reveal(p, v.data(), (f / 300) % 2 ? 3000.f : r.one_in);
            }
        } else if (mode == "faces") {
            static int ex = 0, v = 0;
            if (f % 100 == 0) {
                pet_show_expression_variant(p, (pet_expr_t)ex, v, 1.55f);
                if (++v >= pet_expr_variant_count(ex)) v = 0, ex = (ex + 1) % PET_EXPR_COUNT;
            }
        } else if (mode == "moods") {
            if (f % 150 == 0) pet_set_expression(p, (pet_expr_t)((f / 150) % PET_EXPR_COUNT), 2.4f);
        } else if (mode == "look") {
            if (f % 300 == 30) pet_event(p, PET_EVENT_LOOK_AROUND, 1.f);
        } else if (mode == "bits") {
            if (f % 330 == 0) pet_play_idle_anim(p, (oneBit ? bit : bit++) % pet_idle_anim_count());
        }
        pet_update(p, 1.f / 60.f);
        if (audio) {
            pet_audio_render(p, pcm.data(), (int)pcm.size(), 48000);
            std::fwrite(pcm.data(), sizeof(int16_t), pcm.size(), audio);
        }
        pet_render(p, rgba.data(), R * 4, 0, 0, R, R, PET_FMT_RGBA8888, 1);
        for (int y = 0; y < R; y++)
            for (int x = 0; x < R; x++) {  // the round screen
                const float dx = (float)x + 0.5f - c, dy = (float)y + 0.5f - c;
                const size_t i = (size_t)y * R + x;
                const bool in = dx * dx + dy * dy <= r2;
                for (int k = 0; k < 3; k++) rgb[i * 3 + k] = in ? rgba[i * 4 + k] : 24;
            }
        std::fwrite(rgb.data(), 1, rgb.size(), stdout);
    }
    if (audio) std::fclose(audio);
    pet_destroy(p);
    return 0;
}

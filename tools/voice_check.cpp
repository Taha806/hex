// Voice commands (part of core_check): the phrase table pet_parse_command() matches
// against, the press-to-talk flow (listening, hearing, then doing it or a puzzled
// "huh?"), "good boy" earning a wiggle or heart eyes, and a month of uptime not
// breaking his blinks or the timer.
//
// The words arrive as text. Recognising speech is the host's job (on the board,
// firmware/main/voice.c), and the engine only works out what a phrase means. To
// teach it a new way of saying something, add the phrase to the `cases` table with
// the command and the seconds it should come to (0 when there aren't any), then
// change the parser in core/ until it passes.
//
// Built and run with core_check (see the top of core_check.cpp). report() prints
// the line and returns 1 on a fail; Run is a pet ticking at 60 fps with the clock fed.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "pet.h"

namespace {

int report(const char* name, bool ok, const char* detail) {
    std::printf("%-30s %s (%s)\n", name, ok ? "ok" : "FAIL", detail);
    return ok ? 0 : 1;
}

struct Run {
    pet_t* q;
    double now = 1.8e9;
    explicit Run(uint32_t seed) : q(pet_create(466, 466, seed)) {
        pet_param_set(q, pet_param_find("pers.idle"), 0.f);
        step(1.f);
    }
    ~Run() { pet_destroy(q); }
    pet_state_t step(float secs, int button = -1) {
        pet_state_t st{};
        for (float a = 0; a < secs; a += 1.f / 60.f) {
            now += 1.0 / 60.0;
            pet_feed_time(q, now, 0);
            if (button >= 0) pet_feed_button(q, button);
            pet_update(q, 1.f / 60.f);
        }
        pet_get_state(q, &st);
        return st;
    }
    pet_button_t presses(int n) {  // n quick presses, then wait for it to decide
        pet_button_t got = PET_BUTTON_NONE;
        for (int i = 0; i < n; i++) {
            for (int f = 0; f < 5; f++) {
                const pet_button_t b = pet_feed_button(q, 1);
                if (b != PET_BUTTON_NONE) got = b;
                pet_update(q, 1.f / 60.f);
            }
            for (int f = 0; f < 6; f++) {
                const pet_button_t b = pet_feed_button(q, 0);
                if (b != PET_BUTTON_NONE) got = b;
                pet_update(q, 1.f / 60.f);
            }
        }
        for (int f = 0; f < 30; f++) {
            const pet_button_t b = pet_feed_button(q, 0);
            if (b != PET_BUTTON_NONE) got = b;
            pet_update(q, 1.f / 60.f);
        }
        return got;
    }
    float loudness(float secs) {  // its speaker: the loudest sample over the next `secs`
        std::vector<int16_t> buf(160);
        int peak = 0;
        for (float a = 0; a < secs; a += 0.01f) {
            pet_update(q, 0.01f);
            pet_audio_render(q, buf.data(), 160, 16000);
            for (int16_t v : buf) peak = std::max(peak, std::abs((int)v));
        }
        return peak / 32768.f;
    }
};

}  // namespace

int voiceChecks() {
    int failures = 0;
    char d[256];

    {  // the command table
        struct C {
            const char* words;
            pet_command_t cmd;
            float secs;
        } cases[] = {
            {"What's the time?", PET_CMD_TIME, 0},
            {"what time is it", PET_CMD_TIME, 0},
            {"Tell me the time", PET_CMD_TIME, 0},
            {"Get a 5 minute timer", PET_CMD_TIMER, 300},
            {"set a timer for 10 minutes", PET_CMD_TIMER, 600},
            {"timer for ninety seconds", PET_CMD_TIMER, 90},
            {"twenty five minute timer", PET_CMD_TIMER, 1500},
            {"start a timer for an hour and a half", PET_CMD_TIMER, 5400},
            {"half an hour timer", PET_CMD_TIMER, 1800},
            {"a minute and a half", PET_CMD_TIMER, 90},
            {"1 hour 30 minutes", PET_CMD_TIMER, 5400},
            {"one and a half minutes", PET_CMD_TIMER, 90},
            {"a couple of minutes", PET_CMD_TIMER, 120},
            {"How long is left?", PET_CMD_TIME_LEFT, 0},
            {"how much time is left on the timer", PET_CMD_TIME_LEFT, 0},
            {"stop", PET_CMD_STOP, 0},
            {"cancel the timer", PET_CMD_STOP, 0},
            {"Be quiet", PET_CMD_MUTE, 0},
            {"unmute", PET_CMD_UNMUTE, 0},
            {"good night", PET_CMD_SLEEP, 0},
            {"Good morning!", PET_CMD_MORNING, 0},
            {"morning", PET_CMD_MORNING, 0},
            {"rise and shine", PET_CMD_MORNING, 0},
            {"Good boy!", PET_CMD_PRAISE, 0},
            {"I love you", PET_CMD_PRAISE, 0},
            {"roll a dice", PET_CMD_DICE, 0},
            {"Roll the dice!", PET_CMD_DICE, 0},
            {"roll a die", PET_CMD_DICE, 0},
            {"flip a coin", PET_CMD_COIN, 0},
            {"heads or tails?", PET_CMD_COIN, 0},
            {"yes or no", PET_CMD_YESNO, 0},
            {"should I get pizza", PET_CMD_YESNO, 0},
            {"start the stopwatch", PET_CMD_STOPWATCH, 0},
            {"start a stop watch", PET_CMD_STOPWATCH, 0},
            {"stop the stopwatch", PET_CMD_STOPWATCH_STOP, 0},
            {"how long has it been", PET_CMD_STOPWATCH_SHOW, 0},
            {"stop the stop watch", PET_CMD_STOPWATCH_STOP, 0},
            {"stopwatch", PET_CMD_STOPWATCH_SHOW, 0},
            {"open the stopwatch", PET_CMD_STOPWATCH_SHOW, 0},
            {"focus", PET_CMD_DIAL, 1},
            {"let's focus for 50 minutes", PET_CMD_FOCUS, 3000},
            {"start a pomodoro", PET_CMD_DIAL, 1},
            {"stop focusing", PET_CMD_STOP, 0},
            {"how long left on my focus", PET_CMD_TIME_LEFT, 0},
            {"take a break", PET_CMD_BREAK, 0},
            {"take a ten minute break", PET_CMD_BREAK, 600},
            {"wake me up at 7", PET_CMD_ALARM, 420},
            {"wake me up at seven thirty", PET_CMD_ALARM, 450},
            {"set an alarm for 6:30 am every day", PET_CMD_ALARM, 390 + 1440 + 2880},
            {"alarm at seven thirty pm", PET_CMD_ALARM, 1170 + 1440},
            {"wake me up at half past seven", PET_CMD_ALARM, 450},
            {"set an alarm for quarter to eight", PET_CMD_ALARM, 465},
            {"set an alarm for 19:45", PET_CMD_ALARM, 1185 + 1440},
            {"wake me up at 730", PET_CMD_ALARM, 450},
            {"set an alarm for seven oh five in the morning", PET_CMD_ALARM, 425 + 1440},
            {"set an alarm for 10 minutes", PET_CMD_TIMER, 600},
            {"wake me up in 20 minutes", PET_CMD_REMIND, 1200},
            {"cancel the alarm", PET_CMD_ALARM_OFF, 0},
            {"turn off the alarm", PET_CMD_ALARM_OFF, 0},
            {"snooze", PET_CMD_SNOOZE, 0},
            {"when is my alarm", PET_CMD_ALARM_SHOW, 0},
            {"remind me in 20 minutes", PET_CMD_REMIND, 1200},
            {"remind me in an hour", PET_CMD_REMIND, 3600},
            {"remind me at 3", PET_CMD_REMIND_AT, 180},
            {"cancel the reminder", PET_CMD_REMIND_OFF, 0},
            {"set a timer", PET_CMD_DIAL, 0},
            {"set an alarm", PET_CMD_DIAL, 2},
            {"wake me up", PET_CMD_DIAL, 2},
            {"set an alarm for every day", PET_CMD_DIAL, 12},
            {"remind me", PET_CMD_DIAL, 3},
            {"my alarms", PET_CMD_ALARMS, 0},
            {"show my alarms", PET_CMD_ALARMS, 0},
            {"when is my alarm", PET_CMD_ALARM_SHOW, 0},
            {"the weather tomorrow", PET_CMD_NONE, 0},
            {"", PET_CMD_NONE, 0},
        };
        int bad = 0;
        const char* first = "";
        for (const C& c : cases) {
            float secs = -1.f;
            const pet_command_t got = pet_parse_command(c.words, &secs);
            if (got != c.cmd || std::fabs(secs - c.secs) > 0.5f) {
                if (!bad) first = c.words;
                bad++;
            }
        }
        std::snprintf(d, sizeof d, "%d phrases, %d wrong%s%s", (int)(sizeof(cases) / sizeof(cases[0])), bad,
                      bad ? ", first: " : "", first);
        failures += report("voice: the command table", bad == 0, d);
    }

    {  // press to talk and he listens. Understood: he does it. Not understood: "huh?", and nothing changes
        Run r(3);
        pet_listen(r.q, 1);
        const pet_state_t s1 = r.step(0.5f);
        pet_listen(r.q, 0);
        const pet_state_t s2 = r.step(0.2f);
        const pet_command_t c = pet_heard(r.q, "get a 5 minute timer");
        const pet_state_t s3 = r.step(1.5f);
        pet_listen(r.q, 1);
        r.step(0.3f);
        pet_listen(r.q, 0);
        const pet_command_t c2 = pet_heard(r.q, "how long is left");
        const pet_state_t s4 = r.step(1.f);
        pet_listen(r.q, 1);
        r.step(0.3f);
        pet_listen(r.q, 0);
        const pet_command_t c3 = pet_heard(r.q, "blah blah weather");
        const pet_state_t s5 = r.step(1.2f);
        pet_listen(r.q, 1);
        r.step(0.3f);
        pet_listen(r.q, 0);
        pet_heard(r.q, "cancel the timer");
        const pet_state_t s6 = r.step(1.f);
        pet_listen(r.q, 1);
        r.step(0.3f);
        pet_listen(r.q, 0);
        const pet_state_t s7 = r.step(3.f);  // nothing heard this time, so he settles back
        const bool ok = s1.listening == 1 && s1.expression == PET_EXPR_CURIOUS && s2.listening == 2 &&
                        c == PET_CMD_TIMER && std::fabs(s3.timer - 298.5f) < 2.f && c2 == PET_CMD_TIME_LEFT &&
                        s4.peek == 2 && c3 == PET_CMD_NONE && s5.timer > 0.f && s6.timer < 0.f && s7.listening == 0;
        std::snprintf(d, sizeof d, "timer %.0f s, time left shown %d, huh kept it %d, cancelled %d, settles %d", s3.timer,
                      s4.peek == 2, s5.timer > 0.f, s6.timer < 0.f, s7.listening == 0);
        failures += report("voice: listen, hear, do", ok, d);
    }

    {  // three presses: the weather it knows (nothing to show yet: a "nope", and it doesn't mute); one and two still do their thing
        Run r(4);
        const pet_button_t t1 = r.presses(3);
        const pet_state_t s1 = r.step(0.4f);
        pet_set_weather(r.q, PET_WEATHER_RAIN, 9.f, 1);
        const pet_button_t t2 = r.presses(3);
        const pet_state_t s2 = r.step(0.6f);
        const pet_button_t dbl = r.presses(2);
        const pet_button_t one = r.presses(1);
        const pet_state_t s3 = r.step(0.6f);
        const bool ok = t1 == PET_BUTTON_TRIPLE && !s1.muted && s1.weather_showing == 0 && t2 == PET_BUTTON_TRIPLE &&
                        s2.weather_showing == PET_WEATHER_RAIN && dbl == PET_BUTTON_DOUBLE && one == PET_BUTTON_CLICK && !s3.muted;
        std::snprintf(d, sizeof d, "unknown: muted %d, showing %d; rain: showing %d, double %d, click %d", s1.muted,
                      s1.weather_showing, s2.weather_showing, dbl == PET_BUTTON_DOUBLE, one == PET_BUTTON_CLICK);
        failures += report("triple BOOT -> the weather", ok, d);
    }
    {  // "good boy": a happy wiggle, or heart eyes (red hearts in its eyes, hearts floating up)
        int loved = 0, wiggled = 0;
        std::vector<uint8_t> px(240 * 240 * 4);
        for (uint32_t seed = 1; seed <= 8; seed++) {
            pet_t* q = pet_create(240, 240, seed);
            pet_param_set(q, pet_param_find("pers.idle"), 0.f);
            for (int f = 0; f < 60; f++) pet_update(q, 1.f / 60.f);
            pet_heard(q, "good boy");
            int red = 0;
            bool happy = false;
            for (int f = 0; f < 60 * 3; f++) {
                pet_update(q, 1.f / 60.f);
                pet_state_t st;
                pet_get_state(q, &st);
                happy = happy || st.expression == PET_EXPR_HAPPY;
                if (f % 20 == 0) {
                    pet_render(q, px.data(), 240 * 4, 0, 0, 240, 240, PET_FMT_RGBA8888, 0);
                    for (int i = 0; i < 240 * 240; i++) red += px[i * 4] > 180 && px[i * 4 + 1] < 90 && px[i * 4 + 2] < 140;
                }
            }
            loved += red > 400;
            wiggled += happy && red == 0;
            pet_destroy(q);
        }
        std::snprintf(d, sizeof d, "of 8: heart eyes %d, a happy wiggle %d", loved, wiggled);
        failures += report("good boy -> wiggle or hearts", loved >= 2 && wiggled >= 2 && loved + wiggled == 8, d);
    }
    {  // a month of uptime (a desk pet stays plugged in): it still blinks, its timers still keep time
        Run r(5);
        pet_debug_age(r.q, 30.0 * 86400.0 + 1234.5);
        r.step(2.f);
        int blinkFrames = 0;
        for (int f = 0; f < 60 * 20; f++) {
            r.now += 1.0 / 60.0;
            pet_feed_time(r.q, r.now, 0);
            pet_update(r.q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(r.q, &st);
            blinkFrames += st.blink > 0.5f;
        }
        pet_timer_start(r.q, 3.f);
        float rangAt = -1.f;
        for (int f = 0; f < 60 * 5 && rangAt < 0.f; f++) {
            r.now += 1.0 / 60.0;
            pet_feed_time(r.q, r.now, 0);
            pet_update(r.q, 1.f / 60.f);
            pet_state_t st;
            pet_get_state(r.q, &st);
            if (st.ringing) rangAt = (float)(f + 1) / 60.f;
        }
        pet_timer_stop(r.q);
        pet_show_time(r.q);
        const pet_state_t s = r.step(1.f);
        std::snprintf(d, sizeof d, "after 30 days: %d blink frames in 20 s, a 3 s timer rang at %.2f s, clock %d", blinkFrames,
                      rangAt, s.peek == 1);
        failures += report("a month of uptime", blinkFrames > 20 && std::fabs(rangAt - 3.f) < 0.05f && s.peek == 1, d);
    }
    return failures;
}

// Checks for the board's power saving and its turned screen (firmware/main/power.c and
// orient.c), compiled for this computer and run against the real engine:
//  1. the picture drawn in turned bands, as main.c does it, lands on the panel exactly turned;
//     a touch maps back to the same upright pixel; the motion sensor's axes turn the same way;
//  2. on battery: 30 fps while he only breathes, 60 when anything moves, 20 asleep; he naps a
//     minute after falling asleep, and never on USB or with the timer about to ring;
//  3. napping: being picked up wakes him, walking about (or stopping a moment) doesn't;
//  4. left alone on battery: motion off after ten minutes, very dim after an hour (naps count);
//     a touch, the BOOT button or a hard shake brings both back; walking or running isn't a
//     hard shake, awake or napping.
//
// It isn't part of core_check, because it needs those two firmware files built as C. From the
// repo root:
//
//   mkdir -p build
//   cc -c -std=gnu17 -O2 -Icore/include firmware/main/power.c -o build/pc_power.o
//   cc -c -std=gnu17 -O2 firmware/main/orient.c -o build/pc_orient.o
//   clang++ -std=c++17 -O2 -Icore/include -Ifirmware/main core/src/*.cpp tools/power_check.cpp \
//       build/pc_power.o build/pc_orient.o -o build/power_check && build/power_check
//
// (-fno-exceptions -fno-rtti -Icore/src can be added to the clang++ line, as for the others.)
// Each part is a *_checks() function called from main(). CHECK(cond, fmt, ...) prints the
// message and counts a failure when cond is false, and main() prints OK if nothing failed.
// To add a check, write another function and call it from main(). The limits tested against
// (POWER_NAP_AFTER_S, POWER_MOTION_OFF_S, POWER_DIM_AFTER_S...) come from power.h, so retuning
// them there doesn't break these.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

extern "C" {
#include "orient.h"
#include "pet.h"
#include "power.h"
}

static int fails = 0;
#define CHECK(cond, ...)                 \
    do {                                 \
        if (!(cond)) {                   \
            fails++;                     \
            std::printf("  FAIL: ");     \
            std::printf(__VA_ARGS__);    \
            std::printf("\n");           \
        }                                \
    } while (0)

static const int N = 466, BAND = 8;

// Where the upright pixel (x, y) should land on the panel, worked out by hand for each turn,
// so orient.c is checked against something it didn't compute itself.
static void expect(int rot, int x, int y, int* px, int* py) {
    if (rot == 90) *px = N - 1 - y, *py = x;
    else if (rot == 180) *px = N - 1 - x, *py = N - 1 - y;
    else if (rot == 270) *px = y, *py = N - 1 - x;
    else *px = x, *py = y;
}

static void rotation_checks(pet_t* pet) {
    std::vector<uint16_t> up((size_t)N * N);
    pet_render(pet, up.data(), N * 2, 0, 0, N, N, PET_FMT_RGB565_SWAPPED, 1);
    for (int rot : {0, 90, 180, 270}) {
        std::vector<uint16_t> panel((size_t)N * N, 0xDEAD), band((size_t)N * BAND), turned((size_t)N * BAND);
        bool even = true;
        for (int by = 0; by < N; by += BAND) {  // main.c's bands: the full width, 8 rows, and a short last one
            const int h = std::min(BAND, N - by), x0 = 0, w = N;
            pet_render(pet, band.data(), w * 2, x0, by, w, h, PET_FMT_RGB565_SWAPPED, 1);
            orient_pixels(rot, band.data(), w, h, turned.data());
            int px, py, pw, ph;
            orient_rect(N, rot, x0, by, w, h, &px, &py, &pw, &ph);
            even = even && !(px & 1) && !(py & 1) && !(pw & 1) && !(ph & 1);
            for (int r = 0; r < ph; r++)
                for (int c = 0; c < pw; c++) panel[(size_t)(py + r) * N + px + c] = turned[(size_t)r * pw + c];
        }
        int wrong = 0;
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++) {
                int px, py;
                expect(rot, x, y, &px, &py);
                if (panel[(size_t)py * N + px] != up[(size_t)y * N + x]) wrong++;
            }
        CHECK(wrong == 0, "turned %d: %d pixels in the wrong place", rot, wrong);
        CHECK(even, "turned %d: a panel window isn't even-aligned", rot);
        // a small window off to one side, too (the dirty rect is rarely the full width)
        {
            const int x0 = 120, y0 = 200, w = 64, h = 8;
            std::vector<uint16_t> b2((size_t)w * h), t2((size_t)w * h);
            pet_render(pet, b2.data(), w * 2, x0, y0, w, h, PET_FMT_RGB565_SWAPPED, 1);
            orient_pixels(rot, b2.data(), w, h, t2.data());
            int px, py, pw, ph;
            orient_rect(N, rot, x0, y0, w, h, &px, &py, &pw, &ph);
            int bad = 0;
            for (int r = 0; r < ph; r++)
                for (int c = 0; c < pw; c++) {
                    int ux, uy;
                    orient_from_panel(N, rot, px + c, py + r, &ux, &uy);
                    if (t2[(size_t)r * pw + c] != up[(size_t)uy * N + ux]) bad++;
                }
            CHECK(bad == 0, "turned %d: a window at (%d, %d) is off by %d pixels", rot, x0, y0, bad);
        }
        // touch: the panel's pixel comes back to the upright one
        int lost = 0;
        for (int y = 0; y < N; y += 7)
            for (int x = 0; x < N; x += 5) {
                int px, py, ux, uy;
                expect(rot, x, y, &px, &py);
                orient_from_panel(N, rot, px, py, &ux, &uy);
                if (ux != x || uy != y) lost++;
            }
        CHECK(lost == 0, "turned %d: %d touches land in the wrong place", rot, lost);
        // the motion sensor: "up" in the picture (10 px higher) is up once its axes are turned
        int ax, ay, bx, by;
        expect(rot, 233, 233, &ax, &ay);
        expect(rot, 233, 223, &bx, &by);
        float ux, uy;
        orient_vector(rot, (float)(bx - ax), (float)-(by - ay), &ux, &uy);  // negated because panel rows run down
        CHECK(std::fabs(ux) < 1e-3f && std::fabs(uy - 10.f) < 1e-3f, "turned %d: up reads (%.0f, %.0f)", rot, ux, uy);
    }
    std::printf("turned screen: bands, windows, touch and motion axes checked at 0/90/180/270\n");
}

struct Run {
    double s[4] = {};  // seconds at 60, 30, 20 fps, napping
    double napAt = -1.0, asleepAt = -1.0;
};

// He lies still on a desk on battery (or USB) for `secs`; nothing touches him.
static Run lie_still(uint32_t seed, double secs, bool usb, float timer_s = -1.f) {
    pet_t* p = pet_create(N, N, seed);
    pet_play_wakeup(p);
    pet_feed_time(p, 1.7e9 + 14 * 3600, 0);  // (2 pm)
    if (timer_s > 0.f) pet_timer_start(p, timer_s);
    power_reset();
    Run r;
    const float dt = 1.f / 60.f;
    for (double t = 0.0; t < secs; t += dt) {
        pet_feed_time(p, 1.7e9 + 14 * 3600 + t, 0);
        pet_feed_motion(p, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f);
        pet_feed_touch(p, 0, 0.f, 0.f);
        pet_feed_battery(p, 80.f, usb);
        pet_update(p, dt);
        pet_state_t st;
        pet_senses_t sn;
        pet_get_state(p, &st);
        pet_get_senses(p, &sn);
        power_plan_t plan;
        power_step(&st, &sn, pet_screen_motion(p), false, dt, &plan);
        if (plan.doze) pet_event(p, PET_EVENT_SLEEP, 1.f);  // as main.c does: left alone, he's told to doze off
        if (st.asleep && r.asleepAt < 0.0) r.asleepAt = t;
        if (plan.nap) {
            r.napAt = t;
            break;
        }
        r.s[plan.fps == POWER_FPS ? 0 : plan.fps == POWER_FPS_STILL ? 1 : 2] += dt;
    }
    pet_destroy(p);
    return r;
}

static void frame_rate_checks() {
    double awake60 = 0.0, awake30 = 0.0;
    for (uint32_t seed : {1u, 2u, 3u, 4u}) {
        const Run r = lie_still(seed, 600.0, false);
        awake60 += r.s[0];
        awake30 += r.s[1];
        CHECK(r.asleepAt > 0.0, "seed %u: never fell asleep on the desk", seed);
        CHECK(r.napAt > 0.0, "seed %u: never napped", seed);
        if (r.napAt > 0.0 && r.asleepAt > 0.0)
            CHECK(std::fabs(r.napAt - r.asleepAt - POWER_NAP_AFTER_S) < 8.0,
                  "seed %u: napped %.0f s after falling asleep (want ~%.0f)", seed, r.napAt - r.asleepAt,
                  POWER_NAP_AFTER_S);
        std::printf("  seed %u: asleep at %.0f s, napping at %.0f s; awake %.0f%% of the time at 30 fps\n", seed,
                    r.asleepAt, r.napAt, 100.0 * r.s[1] / std::max(1e-9, r.s[0] + r.s[1]));
    }
    const double still = awake30 / (awake60 + awake30);
    // His lively idle keeps him on the move, and anything moving fast stays at 60 fps, so expect a
    // good share of frames at 30, not all of them.
    CHECK(still > 0.2 && still < 0.97, "awake on battery, %.0f%% of frames at 30 fps (want a good share, not all)",
          100.0 * still);
    std::printf("battery, awake: %.0f%% of the time at 30 fps, the rest at 60\n", 100.0 * still);

    const Run usb = lie_still(1, 600.0, true);
    CHECK(usb.napAt < 0.0, "napped on USB");
    CHECK(usb.s[1] == 0.0, "dropped to 30 fps on USB");
    for (float timer_s : {170.f, 185.f, 200.f}) {  // the timer rings about when he'd nap
        const Run timer = lie_still(1, 400.0, false, timer_s);
        CHECK(!(timer.napAt > timer_s - 30.0 && timer.napAt < timer_s), "napped %.0f s before the timer rang",
              timer_s - timer.napAt);  // (after it's rung and stopped, he can)
    }
    std::printf("on USB: always 60 fps and no nap; the timer: no nap in its last 30 s\n");
}

// A touch, a blink: 60 fps straight away.
static void liveliness_checks() {
    pet_t* p = pet_create(N, N, 7);
    pet_play_wakeup(p);
    power_reset();
    const float dt = 1.f / 60.f;
    power_plan_t plan;
    pet_state_t st;
    pet_senses_t sn;
    auto step = [&](int down) {
        pet_feed_motion(p, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f);
        pet_feed_touch(p, down, 0.2f, 0.1f);
        pet_feed_battery(p, 80.f, 0);
        pet_update(p, dt);
        pet_get_state(p, &st);
        pet_get_senses(p, &sn);
        power_step(&st, &sn, pet_screen_motion(p), false, dt, &plan);
    };
    for (int i = 0; i < 60 * 20; i++) step(0);  // get past the wake-up first
    int blinks = 0, slow = 0;
    float was = st.blink;
    for (int i = 0; i < 60 * 60; i++) {
        step(0);
        if (st.blink > 0.3f && was <= 0.3f && !st.asleep) {
            blinks++;
            if (plan.fps != POWER_FPS) slow++;
        }
        was = st.blink;
        if (st.asleep) break;
    }
    CHECK(blinks > 0, "no blinks to check");
    CHECK(slow == 0, "%d of %d blinks drawn at 30 fps", slow, blinks);
    step(1);
    CHECK(plan.fps == POWER_FPS, "touched, still %d fps", plan.fps);
    std::printf("blinks (%d) and touches: 60 fps\n", blinks);
    pet_destroy(p);
}

// Napping: lying still, then picked up; walking about; stopping at a crossing for 8 s.
static void nap_checks() {
    srand(5);
    auto noise = [](float a) { return a * (2.f * (float)rand() / (float)RAND_MAX - 1.f); };
    const float dt = 0.4f;  // seconds between readings while napping: main.c's NAP_CHECK_MS
    {
        power_nap_t n;
        power_nap_start(&n, true);
        float a[3] = {0.f, 0.f, 1.f};
        bool woke = false;
        for (int i = 0; i < 50; i++) woke |= power_nap_moved(&n, a, dt);  // 20 s on the desk
        CHECK(!woke, "woke lying still");
        const float up[3] = {0.f, 0.7f, 0.7f};  // lifted toward you
        woke = power_nap_moved(&n, up, dt);
        CHECK(woke, "picking him up didn't wake him");
    }
    {
        power_nap_t n;
        power_nap_start(&n, true);  // a slow tilt, a little each check
        bool woke = false;
        for (int i = 0; i < 40 && !woke; i++) {
            const float t = i < 20 ? 0.f : (float)(i - 20) * 0.035f;
            const float a[3] = {0.f, std::sin(t), std::cos(t)};
            woke = power_nap_moved(&n, a, dt);
        }
        CHECK(woke, "a slow pick-up didn't wake him");
    }
    {
        power_nap_t n;
        power_nap_start(&n, false);  // in a pocket: walking, a stop at a crossing, walking on
        bool woke = false;
        for (int i = 0; i < 300; i++) {
            const bool stopped = i >= 100 && i < 120;  // 8 s
            const float j = stopped ? 0.01f : 0.25f;
            const float a[3] = {0.1f + noise(j), 0.95f + noise(j), 0.2f + noise(j)};
            woke |= power_nap_moved(&n, a, dt);
        }
        CHECK(!woke, "walking about woke him");
    }
    std::printf("napping: picked up wakes him (quick or slow); walking with a stop doesn't\n");
}

// Left alone on battery. Only the power rules run here (he's kept busy, so he's never told to doze
// off, except in the last part), with the clock in half seconds.
static void left_alone_checks() {
    pet_state_t st{};
    pet_senses_t sn{};
    st.battery = 80.f;
    st.timer = -1.f;
    st.ringing = 1;
    power_plan_t plan{};
    auto run = [&](float secs) {
        for (float t = 0.f; t < secs; t += 0.5f) power_step(&st, &sn, 0.f, false, 0.5f, &plan);
    };
    auto fresh = [&](const char* what) {
        CHECK(plan.motion, "%s: motion still off", what);
        CHECK(plan.brightness == POWER_BRIGHTNESS_BATTERY, "%s: brightness %d", what, plan.brightness);
    };
    power_reset();
    run(POWER_MOTION_OFF_S - 5.f);
    CHECK(plan.motion, "motion off before ten minutes");
    run(10.f);
    CHECK(!plan.motion, "motion still on after ten minutes alone");
    CHECK(plan.brightness == POWER_BRIGHTNESS_BATTERY, "dimmed after ten minutes (%d)", plan.brightness);
    run(POWER_DIM_AFTER_S - POWER_MOTION_OFF_S - 10.f);
    CHECK(plan.brightness == POWER_BRIGHTNESS_BATTERY, "dimmed before an hour (%d)", plan.brightness);
    run(10.f);
    CHECK(plan.brightness == POWER_BRIGHTNESS_DIM, "not dim after an hour alone (%d)", plan.brightness);
    sn.touching = 1;
    power_step(&st, &sn, 0.f, false, 0.5f, &plan);
    sn.touching = 0;
    fresh("touched");
    run(POWER_DIM_AFTER_S + 5.f);
    power_shaken();
    power_step(&st, &sn, 0.f, false, 0.5f, &plan);
    fresh("a hard shake");
    run(POWER_DIM_AFTER_S + 5.f);
    power_step(&st, &sn, 0.f, true, 0.5f, &plan);
    fresh("BOOT");

    st.plugged_in = 1;  // on USB: neither
    power_reset();
    run(POWER_DIM_AFTER_S + 60.f);
    CHECK(plan.motion && plan.brightness == POWER_BRIGHTNESS, "on USB: motion %d, brightness %d", plan.motion,
          plan.brightness);
    st.plugged_in = 0;

    power_reset();  // a long nap counts as being left alone, unless it was you who woke him
    run(300.f);
    power_after_nap(false, POWER_DIM_AFTER_S);
    power_step(&st, &sn, 0.f, false, 0.5f, &plan);
    CHECK(!plan.motion && plan.brightness == POWER_BRIGHTNESS_DIM, "after a long nap the timer ended: motion %d, %d",
          plan.motion, plan.brightness);
    power_after_nap(true, POWER_DIM_AFTER_S);
    power_step(&st, &sn, 0.f, false, 0.5f, &plan);
    fresh("woken by you");

    st.ringing = 0;  // not busy: told to doze off at ten minutes and every 30 s after, and the clock runs on
    power_reset();
    int dozes = 0;
    for (float t = 0.f; t < POWER_DIM_AFTER_S + 30.f; t += 0.5f) {
        power_step(&st, &sn, 0.f, false, 0.5f, &plan);
        dozes += plan.doze;
    }
    CHECK(dozes > 50, "asked to doze off %d times", dozes);
    CHECK(!plan.motion && plan.brightness == POWER_BRIGHTNESS_DIM, "asking him to doze stopped the clock");
    std::printf("left alone on battery: motion off at %.0f min, dim at %.0f min; touch, BOOT, a hard shake undo both\n",
                POWER_MOTION_OFF_S / 60.f, POWER_DIM_AFTER_S / 60.f);
}

// Hard shakes against pocket motion: awake (every frame, accelerometer and gyro) and napping
// (one reading every check, a closer look when it seems hard).
static void hard_shake_checks() {
    const float pi2 = 6.2831853f;
    auto walk = [&](float t, float* a, float* g) {
        a[0] = 0.1f + 0.3f * std::sin(pi2 * 2.f * t);
        a[1] = 0.95f + 0.3f * std::sin(pi2 * 2.f * t + 1.f);
        a[2] = 0.2f;
        g[0] = 100.f * std::sin(pi2 * 2.f * t);
        g[1] = g[2] = 0.f;
    };
    auto jog = [&](float t, float* a, float* g) {  // a footstep jolt of 1.8 g, 2.8 times a second
        const float s = std::max(0.f, std::sin(pi2 * 2.8f * t));
        a[0] = 0.15f * std::sin(pi2 * 1.4f * t);
        a[1] = 1.f + 1.8f * s * s * s * s;
        a[2] = 0.1f;
        g[0] = 250.f * std::sin(pi2 * 1.4f * t);
        g[1] = g[2] = 0.f;
    };
    auto shake = [&](float t, float* a, float* g) {  // shaken hard by hand: ±3 g at 5 Hz
        a[0] = 3.f * std::sin(pi2 * 5.f * t);
        a[1] = 1.f;
        a[2] = 0.f;
        g[2] = 700.f * std::sin(pi2 * 5.f * t + 0.5f);
        g[0] = g[1] = 0.f;
    };
    auto awake = [&](float secs, auto motion) -> float {  // when it's noticed, or -1
        power_shake_t d{};
        const float dt = 1.f / 60.f;
        for (float t = 0.f; t < secs; t += dt) {
            float a[3], g[3];
            motion(t, a, g);
            if (power_shake_step(&d, a, g, dt)) return t;
        }
        return -1.f;
    };
    CHECK(awake(300.f, walk) < 0.f, "walking is a hard shake");
    CHECK(awake(300.f, jog) < 0.f, "jogging is a hard shake");
    const float t = awake(5.f, shake);
    CHECK(t > 0.f && t < 1.2f, "a hard shake noticed after %.2f s", t);

    srand(9);  // napping: checks 0.4 s apart at any phase; a closer look is 5 readings 50 ms apart
    auto napping = [&](float secs, auto motion) -> int {  // how many times it would wake
        int wakes = 0;
        for (float t = 0.4f * (float)rand() / (float)RAND_MAX; t < secs; t += 0.4f) {
            float a[POWER_LOOK_N][3], g[3];
            motion(t, a[0], g);
            if (!power_nap_hard(a[0])) continue;
            for (int i = 1; i < POWER_LOOK_N; i++) motion(t + i * POWER_LOOK_MS / 1000.f, a[i], g);
            if (power_nap_shaken(a, POWER_LOOK_N)) wakes++;
            t += (POWER_LOOK_N - 1) * POWER_LOOK_MS / 1000.f;
        }
        return wakes;
    };
    CHECK(napping(1800.f, walk) == 0, "napping: a walk woke him");
    const int jogs = napping(1800.f, jog);
    CHECK(jogs == 0, "napping: a 30 min jog woke him %d times", jogs);
    int quick = 0;
    for (int i = 0; i < 20; i++) {  // real hands: 4 to 6 shakes a second, 2.5 to 3.5 g
        const float f = 4.f + 2.f * (float)rand() / (float)RAND_MAX, amp = 2.5f + (float)rand() / (float)RAND_MAX;
        auto hand = [&](float t, float* a, float* g) {
            a[0] = amp * std::sin(pi2 * f * t);
            a[1] = 1.f;
            a[2] = 0.f;
            g[2] = 700.f * std::sin(pi2 * f * t + 0.5f);
            g[0] = g[1] = 0.f;
        };
        quick += napping(2.f, hand) > 0;
    }
    CHECK(quick >= 18, "napping: 2 s of hard shaking woke him %d times in 20", quick);
    std::printf("hard shake: noticed awake in %.2f s and napping within 2 s (%d/20); walking and jogging never\n", t,
                quick);
}

int main() {
    pet_t* pet = pet_create(N, N, 11);
    pet_play_wakeup(pet);
    for (int i = 0; i < 240; i++) pet_update(pet, 1.f / 60.f);
    rotation_checks(pet);
    pet_destroy(pet);
    liveliness_checks();
    frame_rate_checks();
    nap_checks();
    left_alone_checks();
    hard_shake_checks();
    std::printf(fails ? "%d FAILED\n" : "OK\n", fails);
    return fails ? 1 : 0;
}

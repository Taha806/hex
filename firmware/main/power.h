// How hard the board works, frame by frame. Plain C on top of the engine's state (no ESP-IDF), so
// the host tests (tools/power_check.cpp) run it too; main.c does what it says. All the numbers
// are the #defines below, so battery life against liveliness is tuned here.
//  - Frames: on USB always 60. On battery 60 while anything moves fast (or your finger's on him), 30
//    while he only drifts, 20 asleep. Every frame costs his whole update, so this is most of the saving.
//  - Brightness: 200 on USB, 130 on battery, 40 asleep, less when the battery's low.
//  - The nap: asleep on battery and left alone for a minute (face-down: a few seconds), the screen
//    fades to very dim (it stays on, holding the picture of him asleep) and the chip sleeps. A
//    touch, BOOT, being picked up, USB power or the timer running out wakes him (main.c).
//  - In a pocket, being jiggled keeps him from dozing off, so after five minutes on battery with
//    no touch he's told to doze off anyway.
//  - Left alone on battery (no touch, no BOOT; naps count): after ten minutes he stops feeling
//    motion (senses.c stops feeding him the IMU, and being picked up no longer ends a nap), and
//    after an hour the screen goes very dim. A touch, BOOT or a hard shake brings both back.
#pragma once

#include <stdbool.h>

#include "pet.h"

#define POWER_FPS 60
#define POWER_FPS_STILL 30   // on battery, while he barely moves (below POWER_STILL_PX_S it looks the same)
#define POWER_FPS_ASLEEP 20  // on battery, asleep (before the nap)
#define POWER_BRIGHTNESS 200  // on USB, 0..255
#define POWER_BRIGHTNESS_BATTERY 130
#define POWER_BRIGHTNESS_ASLEEP 40
#define POWER_BRIGHTNESS_DIM 12     // napping, or left alone for an hour
#define POWER_STILL_PX_S 120.f      // below this (px/s, pet_screen_motion), 30 fps looks the same as 60
#define POWER_NAP_AFTER_S 60.f      // asleep this long on battery: nap
#define POWER_DOZE_AFTER_S 300.f    // awake, on battery and untouched this long: doze off (he's in a bag or a pocket)
#define POWER_MOTION_OFF_S 600.f    // untouched this long: he stops feeling motion
#define POWER_DIM_AFTER_S 3600.f    // untouched this long: the screen goes very dim

typedef struct {
    int fps;         // frames a second to draw
    int brightness;  // where the screen should head, 0..255 (main.c eases it there)
    bool nap;        // nap once the screen has faded to dim
    bool doze;       // tell him to doze off (pet_event PET_EVENT_SLEEP)
    bool motion;     // feed him the IMU (when off, only a hard shake gets through: power_shake_step)
} power_plan_t;

void power_reset(void);  // at start-up
// After a nap: woken by you (a touch, BOOT, being picked up, a hard shake) or not (the timer, USB),
// and how long it lasted (it counts as being left alone).
void power_after_nap(bool by_you, float napped_s);
void power_shaken(void);  // a hard shake: counts as a touch
// Every frame, with his state and senses after pet_update, pet_screen_motion(), and whether BOOT is down.
void power_step(const pet_state_t* st, const pet_senses_t* sn, float motion, bool button, float dt,
                power_plan_t* out);

// A hard shake, the one motion he still feels once motion is off. Fed every IMU reading (g and
// deg/s, any axes), it returns true when the movement is well past pocket jiggles, walking or
// running: how far the reading is from 1 g, plus the twisting (400 deg/s counts as 1 g, as in the
// engine), smoothed over a quarter second, has to stay above POWER_SHAKE_G for POWER_SHAKE_S.
// Raise either if he wakes in a bag; lower them if a real shake doesn't get through. Tune on the board.
#define POWER_SHAKE_G 1.5f
#define POWER_SHAKE_S 0.4f
typedef struct {
    float e, t;
} power_shake_t;
bool power_shake_step(power_shake_t* d, const float accel_g[3], const float gyro_dps[3], float dt);

// Napping: at every check, fed what the accelerometer reads (g, any axes) and the seconds since the
// last check. True once he's been picked up, meaning moved after lying still for at least
// POWER_PICKUP_STILL_S, so walking about with him in a pocket, or stopping at a crossing, doesn't
// wake him. still: he was already lying still as the nap started (pet_senses_t.shake about 0).
#define POWER_PICKUP_STILL_S 15.f
typedef struct {
    float base[3], last[3];
    float still;
    bool have;
} power_nap_t;
void power_nap_start(power_nap_t* n, bool still);
bool power_nap_moved(power_nap_t* n, const float accel_g[3], float dt);

// Napping with motion off, only a hard shake wakes him. One reading per check can't tell a shake
// from a jolt (a footstep while running is over in about 60 ms), so a reading more than
// POWER_NAP_SHAKE_G off 1 g gets a closer look: POWER_LOOK_N readings POWER_LOOK_MS apart, and
// it's a shake if at least 3 of them are that far off too.
#define POWER_NAP_SHAKE_G 1.f
#define POWER_LOOK_N 5
#define POWER_LOOK_MS 50
bool power_nap_hard(const float accel_g[3]);                   // this reading: worth a closer look?
bool power_nap_shaken(const float (*accel_g)[3], int count);  // the closer look

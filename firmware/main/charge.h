// Charging kindly, and keeping count on battery.
//
// Overnight charging, like a phone's: a LiPo wears fastest sitting full, so on USB at night he
// charges only to about 80% (4.0 V) and holds it there, gently (200 mA), then finishes to full in
// the two hours before you usually get up (he learns when that is: pet_memory_info_t.wake_minute).
// By day, or before he's learned your mornings (3 nights), he charges to full as usual. If the
// board gets warm (the motion sensor's temperature, beside the battery: past 50 °C) he slows to
// 100 mA, and pauses past 57 °C. The times, currents and temperatures are at the top of charge.c.
//
// The battery report: while he's on battery he keeps a tally (how long, how much of the battery,
// awake or napping, his average frame rate), saved every 10 minutes, and logs it once he's plugged
// in again (and at start-up), so you can see what a day out actually cost.
#pragma once

#include "pet.h"

void charge_start(void);                                   // at start-up (logs the last report)
void charge_step(pet_t* pet, const pet_state_t* st, float dt, int fps);  // every frame
void charge_napped(float seconds);                         // after a nap, with how long it was

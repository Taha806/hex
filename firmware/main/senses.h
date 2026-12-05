// Reads the board's sensors once a frame and feeds them to the engine as raw values: touch, IMU,
// sound levels and direction, temperature, battery, and the BOOT and PWR buttons.
// All the "what does this mean" logic (tap, stroke, shake, knock, flip, tilt,
// loud room, sudden noise, cold) lives in the engine (core/), so the board reacts exactly
// the same as the engine does in the host tests and tools.
#pragma once

#include <stdbool.h>

#include "pet.h"

// IMU axes to the board's screen axes as it comes (x right, y up, z out of the
// glass towards you); senses.c then turns x and y by BOARD_ROTATION, as the case
// holds it. The log prints gravity every 3 s, which is how to check these on a new board:
// lying face-up it should read z ~ +1 g, and standing upright in its case y ~ +1 g. If not,
// swap or negate the axes here. Measured on this board: the QMI8658 sits turned on it, with
// its x and y swapped and its z pointing into the glass (upright in the Saturn case it read
// y = +1, face-up z = -1).
#define IMU_SCREEN_X(v) ((v)[1])
#define IMU_SCREEN_Y(v) ((v)[0])
#define IMU_SCREEN_Z(v) (-(v)[2])

// Temperature. The board heats itself (CPU, screen, charging), so readings run
// high. Ambient is estimated as
//     ambient = sensor - K * (chip - sensor) + OFFSET
// where "chip" is the ESP32's own die temperature (the heat source). To
// calibrate: leave the pet on for 15 minutes next to a thermometer, read
// "sensor" and "chip" from the log, then K = (sensor - true) / (chip - sensor).
// OFFSET is for any fixed error left over after that.
#define TEMP_EXT_K 0.10f     // external SHT4x on a short lead, outside the enclosure
#define TEMP_EXT_OFFSET 0.0f
#define TEMP_IMU_K 0.60f     // fallback: the IMU sits right next to the heat
#define TEMP_IMU_OFFSET 0.0f

void senses_init(void);
void senses_quiet(void);  // wait out a sensor read in progress (before a nap)
void senses_update(pet_t* pet, float dt);  // every frame, before pet_update
// Motion off (power.h, left alone on battery): the IMU is still read, but he only gets it again
// after a hard shake, which senses_take_shake() then reports once.
void senses_set_motion(bool on);
bool senses_take_shake(void);

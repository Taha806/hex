// Its eyes and its memories at power-on. The first boot of its life rolls a new personality and
// plays the eye reveal, which picks its eyes: at random, unless pet_look.h sets PET_LOOK_CUSTOM to
// 1, in which case it wears the look written there. Every later boot it powers on wearing the eyes
// it saved (the little Saturn, pet_play_poweron), and remembering you. A factory reset makes the
// next start a first boot again.
#pragma once

#include "pet.h"

void look_power_on(pet_t* pet);
void look_factory_reset(pet_t* pet);  // forget the eyes and power off (the next start is a first boot)
void power_off_now(void);             // in main.c: blanks the screen, then powers off
void look_roll(pet_t* pet);           // brand-new random eyes, with the reveal animation, and saved

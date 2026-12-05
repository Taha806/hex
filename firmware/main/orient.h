// Which way up the board sits in its case. Plain C (no ESP-IDF), so the host tests build it too.
#pragma once

#include <stdint.h>

// How far the picture is turned on the panel, clockwise in degrees (0, 90, 180 or 270), so it's
// upright as the case holds it. The Saturn case holds the board turned 90° counter-clockwise
// (USB-C at the bottom), so its picture is turned 90° clockwise. A case that holds the board
// the way it comes wants 0. Change the 90 below (or define BOARD_ROTATION in the build) to suit
// your case; touch and the motion sensor are turned to match (board.c, senses.c).
#ifndef BOARD_ROTATION
#define BOARD_ROTATION 90
#endif

// Mapping between the upright picture and the (square, n x n) panel. Even rectangles stay even, as
// the panel wants. The engine now draws ready-turned itself (pet_set_screen_turn), so the firmware
// only uses orient_from_panel and orient_vector; the other two are kept for the host tests.
// A rectangle of the upright picture to the panel window it lands in.
void orient_rect(int n, int rot, int x, int y, int w, int h, int* px, int* py, int* pw, int* ph);
// A point on the panel (where a touch landed) to the upright picture.
void orient_from_panel(int n, int rot, int px, int py, int* x, int* y);
// A w x h block of the upright picture to its pixels in the order the panel window wants them.
void orient_pixels(int rot, const uint16_t* src, int w, int h, uint16_t* dst);
// A vector in the board's own screen axes (x right, y up as it comes) to upright screen axes.
void orient_vector(int rot, float x, float y, float* ux, float* uy);

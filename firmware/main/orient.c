// Turning between the upright picture and the panel (see orient.h).
#include "orient.h"

// Turned 90° clockwise, the upright pixel (x, y) is drawn at panel (n-1-y, x): the picture's top
// edge runs down the panel's right side. 270 is the other way; 180 is upside down. Anything else
// is treated as 0.

void orient_rect(int n, int rot, int x, int y, int w, int h, int* px, int* py, int* pw, int* ph) {
    switch (rot) {
        case 90: *px = n - (y + h), *py = x, *pw = h, *ph = w; break;
        case 180: *px = n - (x + w), *py = n - (y + h), *pw = w, *ph = h; break;
        case 270: *px = y, *py = n - (x + w), *pw = h, *ph = w; break;
        default: *px = x, *py = y, *pw = w, *ph = h; break;
    }
}

void orient_from_panel(int n, int rot, int px, int py, int* x, int* y) {
    switch (rot) {
        case 90: *x = py, *y = n - 1 - px; break;
        case 180: *x = n - 1 - px, *y = n - 1 - py; break;
        case 270: *x = n - 1 - py, *y = px; break;
        default: *x = px, *y = py; break;
    }
}

void orient_pixels(int rot, const uint16_t* src, int w, int h, uint16_t* dst) {
    switch (rot) {
        case 90:  // panel row r is upright column r, read bottom to top
            for (int r = 0; r < w; r++)
                for (int c = 0; c < h; c++) dst[r * h + c] = src[(h - 1 - c) * w + r];
            break;
        case 180:
            for (int i = 0, n = w * h; i < n; i++) dst[i] = src[n - 1 - i];
            break;
        case 270:  // panel row r is upright column w-1-r, read top to bottom
            for (int r = 0; r < w; r++)
                for (int c = 0; c < h; c++) dst[r * h + c] = src[c * w + (w - 1 - r)];
            break;
        default:
            for (int i = 0, n = w * h; i < n; i++) dst[i] = src[i];
            break;
    }
}

void orient_vector(int rot, float x, float y, float* ux, float* uy) {
    switch (rot) {  // the board is turned the opposite way to the picture: at 90 its own "right" points up
        case 90: *ux = -y, *uy = x; break;
        case 180: *ux = -x, *uy = -y; break;
        case 270: *ux = y, *uy = -x; break;
        default: *ux = x, *uy = y; break;
    }
}

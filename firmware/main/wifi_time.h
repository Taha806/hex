// Wi-Fi, used for one thing only: setting the clock from internet time (SNTP). He remembers up to
// 5 networks (store.h) and, at start-up and then once a day, joins the strongest one in range just
// long enough to fetch the time, then switches Wi-Fi off again. Keeping it off the rest of the time
// saves battery and frees the internal RAM the display needs.
//
// Setting it up: hold BOOT and touch the screen (or type `wifi setup` on the console). He starts a
// little access point of his own and shows its QR code. A phone's camera joins it, and a page pops
// up by itself, the way hotel Wi-Fi does, listing the networks he can see. Pick one, type its
// password, and the page sends that plus the phone's time zone. He joins it and shows you the time.
// Pressing BOOT again, or 5 minutes going by, gives up.
#pragma once

#include <stdbool.h>

typedef enum {
    WIFI_SETUP_OFF = 0,
    WIFI_SETUP_SHOWING,  // his access point is up and the QR code is on the screen
    WIFI_SETUP_JOINING,  // the phone sent a network and he's trying to join it
} wifi_setup_t;

void wifi_time_start(void);          // call once the pet task is running; starts the start-up and daily syncs
void wifi_setup_begin(void);         // BOOT + touch
void wifi_setup_cancel(void);        // BOOT again
wifi_setup_t wifi_setup_state(void);
const char* wifi_setup_qr(void);     // the QR code's text: his network's name and password
// How the last setup went, reported once: 1 joined (and the time is set), -1 couldn't join,
// 0 nothing new since you last asked
int wifi_setup_result(void);
// The weather, when a new reading's come in (pet_weather_t, °C, day or night): for pet_set_weather
bool wifi_weather_take(int* kind, float* temp_c, int* is_day);

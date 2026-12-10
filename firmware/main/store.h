// Everything kept in flash (NVS, namespace "deskpet") across power-offs.
//
// A pet gets its eyes once: the first power-on plays the eye reveal and lands on a randomly rolled
// look (or on the look in pet_look.h, if PET_LOOK_CUSTOM is 1), and that look is saved. After that
// it always wakes up with the same eyes, until they're rolled again or it's factory reset.
//
// Settings are saved by parameter key rather than by position, so a firmware update that adds or
// reorders parameters keeps them. There are two groups: the look (layout, shape, colours, pupil)
// and everything else (motion, personality, senses, clock, sound). The second group comes
// from pet_look.h until you change any of it with `set` over the console (link.h); from then on
// the saved copy is used.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pet.h"

void store_init(void);
bool store_load_look(pet_t* pet);   // applies the saved look; false if there is none
void store_save_look(const pet_t* pet);
bool store_revealed(void);          // has the first-boot reveal happened?
void store_set_revealed(void);
uint32_t store_custom_hash(void);   // hash of the pet_look.h look last applied (0 = none, see look.c)
void store_set_custom_hash(uint32_t h);
void store_factory_reset(void);     // forget the eyes and memories: the next start is a first boot again

// The settings you changed with `set` (everything that isn't the look: personality, senses, clock,
// sound and so on), by key. They win over pet_look.h, and they survive a factory reset.
bool store_load_settings(pet_t* pet);  // false: none saved
void store_save_settings(const pet_t* pet);

// Its memories and personality, as the engine's own opaque blob (see pet_memory_save()).
bool store_load_memory(pet_t* pet);  // false: none saved
void store_save_memory(pet_t* pet);

// The device's own settings. A factory reset starts a new pet, but it's still your desk, so these stay.
bool store_get_tz(char* out, size_t size);  // POSIX TZ rule, e.g. "GMT0BST,M3.5.0/1,M10.5.0"
void store_set_tz(const char* tz);
int store_get_24h(void);                    // 1 / 0, or -1 if never set (then pet_look.h decides)
void store_set_24h(int on);
double store_get_timer(void);               // a running timer's end, UTC seconds (0 = none)
void store_set_timer(double unix_end);
int store_get_alarms(pet_alarm_t* out, int max);  // the alarm clock's list (how many)
void store_set_alarms(const pet_alarm_t* a, int n);
// The Wi-Fi networks it knows (for the time and the weather), newest first, up to STORE_WIFI_MAX
#define STORE_WIFI_MAX 5
typedef struct {
    char ssid[33];
    char pass[65];
} store_wifi_t;
int store_get_wifis(store_wifi_t out[STORE_WIFI_MAX]);  // how many
void store_add_wifi(const char* ssid, const char* pass);  // (to the front; one of the same name is replaced)
// Where it is, for the weather (from the town typed in at Wi-Fi setup)
bool store_get_place(float* lat, float* lon, char* name, size_t name_size);
void store_set_place(float lat, float lon, const char* name);
// Anything else of the device's own, as a blob by key (false: none of that size saved)
bool store_get_blob(const char* key, void* out, size_t size);
void store_set_blob(const char* key, const void* data, size_t size);
bool store_get_muted(void);                 // muted (triple-press BOOT)
void store_set_muted(bool muted);

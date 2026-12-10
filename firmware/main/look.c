// What happens to the eyes and memories at power-on (see look.h and pet_look.h). The order in
// look_power_on() is what decides who wins: pet_look.h first, then the settings saved from `set`,
// then (on a normal boot) the saved look.
#include "look.h"

#include <string.h>

#include "esp_log.h"
#include "esp_random.h"
#include "pet_look.h"
#include "store.h"

static const char* TAG = "look";

#ifndef PET_LOOK_CUSTOM
#define PET_LOOK_CUSTOM 0
#endif

static bool is_look_key(const char* key) {
    const int idx = pet_param_find(key);
    if (idx < 0) return false;
    const char* g = pet_param_info(idx)->group;
    return !strcmp(g, "Layout") || !strcmp(g, "Shape") || !strcmp(g, "Color") || !strcmp(g, "Pupil");
}

// Apply every entry of pet_look.h, look and tuning alike. The clock format saved from the last
// clock sync (or `set clock.24h`) then wins over the file's.
static void apply_flashed(pet_t* pet) {
    for (size_t i = 0; i < sizeof(kPetLook) / sizeof(kPetLook[0]); i++) {
        const int idx = pet_param_find(kPetLook[i].key);
        if (idx >= 0) pet_param_set(pet, idx, kPetLook[i].value);
        else ESP_LOGW(TAG, "pet_look.h: unknown key %s", kPetLook[i].key);
    }
    const int h24 = store_get_24h();
    if (h24 >= 0) pet_param_set(pet, pet_param_find("clock.24h"), (float)h24);
}

// Identifies the look in pet_look.h: an FNV-1a hash over its look entries' keys and values, or 0
// when PET_LOOK_CUSTOM is off. Stored after it's applied, so a changed file is spotted at boot.
// Only the look entries count, so editing a tuning value doesn't replace the eyes.
static uint32_t flashed_look_hash(void) {
    if (!PET_LOOK_CUSTOM) return 0;
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < sizeof(kPetLook) / sizeof(kPetLook[0]); i++) {
        if (!is_look_key(kPetLook[i].key)) continue;
        for (const char* c = kPetLook[i].key; *c; c++) h = (h ^ (uint8_t)*c) * 16777619u;
        uint32_t bits;
        memcpy(&bits, &kPetLook[i].value, 4);
        h = (h ^ bits) * 16777619u;
    }
    return h ? h : 1;  // never 0, which means "none"
}

static void first_boot(pet_t* pet) {
    pet_memory_new(pet, esp_random());  // a brand-new personality, rolled now from a hardware random seed
    {
        pet_memory_info_t m;
        pet_get_memory(pet, &m);
        ESP_LOGI(TAG, "its temperament: cuddly %.2f, bold %.2f, playful %.2f, sociable %.2f, sulks ~%.1f min", m.cuddly,
                 m.bold, m.playful, m.sociable, m.sulk_minutes);
    }
    store_save_memory(pet);
    float one_in = 1.f;
    if (!PET_LOOK_CUSTOM) {  // its eyes are chosen now, at random, once; one_in is how rare they are
        const int n = pet_param_count();
        float v[128];
        if (n <= 128) {
            for (int i = 0; i < n; i++) v[i] = pet_param_get(pet, i);
            pet_roll_t r;
            pet_roll(esp_random(), v, &r);
            pet_params_transition(pet, v, 0);
            one_in = r.one_in;
            ESP_LOGI(TAG, "first boot: its eyes are %s / %s / %s pupil (%s, 1 in %.0f)", r.shape, r.palette, r.pupil,
                     r.tier, r.one_in);
        }
    } else {
        ESP_LOGI(TAG, "first boot: wearing the look exported from the studio");
    }
    store_save_look(pet);
    store_set_custom_hash(flashed_look_hash());
    store_set_revealed();
    pet_play_boot(pet, one_in);
}

void look_power_on(pet_t* pet) {
    store_init();
    apply_flashed(pet);
    store_load_settings(pet);  // what you changed with `set` wins over pet_look.h
    if (!store_revealed()) {
        first_boot(pet);
        return;
    }
    const uint32_t flashed = flashed_look_hash();
    if (flashed && flashed != store_custom_hash()) {  // a newly flashed studio look replaces the saved eyes
        ESP_LOGI(TAG, "new look from the studio");
        store_save_look(pet);
        store_set_custom_hash(flashed);
    } else if (!store_load_look(pet)) {
        store_save_look(pet);
    }
    if (!store_load_memory(pet)) store_save_memory(pet);  // no memories saved yet (older firmware): start them now
    pet_play_poweron(pet);  // the speck pops, a little Saturn, and its ring snaps into its eyes
}

void look_factory_reset(pet_t* pet) {
    store_factory_reset();  // the next start is a first boot, and the reveal picks new eyes then
    (void)pet;
    power_off_now();  // press PWR, or unplug and plug in again, to start it
}

void look_roll(pet_t* pet) {
    const int n = pet_param_count();
    float v[128];
    if (n > 128) return;
    for (int i = 0; i < n; i++) v[i] = pet_param_get(pet, i);  // pet_roll only changes the look; the rest stays
    pet_roll_t r;
    pet_roll(esp_random(), v, &r);
    ESP_LOGI(TAG, "rolled %s / %s / %s pupil  (%s, 1 in %.0f)", r.shape, r.palette, r.pupil, r.tier, r.one_in);
    pet_play_reveal(pet, v, r.one_in);
    store_save_look(pet);  // it keeps these eyes through power-offs
}

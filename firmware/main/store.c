// Saved state in NVS (see store.h). Each thing has its own key in one namespace; the two settings
// groups are arrays of {key, value} pairs, so they can be read back into a firmware with a
// different parameter list. Every write is committed straight away, which is fine because writes
// only happen when something actually changes.
#include "store.h"

#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char* TAG = "store";
static nvs_handle_t s_nvs;
static bool s_ok;

typedef struct {
    char key[28];
    float value;
} saved_param_t;

// The parameter groups that make up the look (pet_params.h). The same list is in look.c and link.c.
static bool is_look_group(const char* g) {
    return !strcmp(g, "Layout") || !strcmp(g, "Shape") || !strcmp(g, "Color") || !strcmp(g, "Pupil");
}

void store_init(void) {
    if (s_ok) return;
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {  // unreadable: start it afresh
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    s_ok = err == ESP_OK && nvs_open("deskpet", NVS_READWRITE, &s_nvs) == ESP_OK;
    if (!s_ok) ESP_LOGW(TAG, "no NVS: its eyes won't survive a power-off");
}

bool store_load_look(pet_t* pet) {
    if (!s_ok) return false;
    saved_param_t saved[64];
    size_t size = sizeof(saved);
    if (nvs_get_blob(s_nvs, "look", saved, &size) != ESP_OK) return false;
    const int n = (int)(size / sizeof(saved_param_t));
    float v[128];
    const int count = pet_param_count();
    if (count > 128) return false;
    for (int i = 0; i < count; i++) v[i] = pet_param_get(pet, i);  // start from what it has, so keys not saved stay put
    for (int i = 0; i < n; i++) {
        const int idx = pet_param_find(saved[i].key);
        if (idx >= 0) v[idx] = saved[i].value;  // keys this firmware doesn't know are skipped
    }
    pet_params_transition(pet, v, 0);  // 0 s: straight on, no animation
    ESP_LOGI(TAG, "wearing its saved eyes (%d settings)", n);
    return n > 0;
}

void store_save_look(const pet_t* pet) {
    if (!s_ok) return;
    saved_param_t saved[64];
    int n = 0;
    for (int i = 0; i < pet_param_count() && n < 64; i++) {
        const pet_param_info_t* info = pet_param_info(i);
        if (!is_look_group(info->group)) continue;
        strncpy(saved[n].key, info->key, sizeof(saved[n].key) - 1);
        saved[n].key[sizeof(saved[n].key) - 1] = 0;
        saved[n].value = pet_param_get(pet, i);
        n++;
    }
    if (nvs_set_blob(s_nvs, "look", saved, (size_t)n * sizeof(saved_param_t)) == ESP_OK) nvs_commit(s_nvs);
}

static saved_param_t s_settings[96];  // static: at 32 bytes each it's too big for the stack. Raise 96 if
                                      // the engine grows more non-look parameters than that.

bool store_load_settings(pet_t* pet) {
    if (!s_ok) return false;
    size_t size = sizeof(s_settings);
    if (nvs_get_blob(s_nvs, "settings", s_settings, &size) != ESP_OK) return false;
    const int n = (int)(size / sizeof(saved_param_t));
    int used = 0;
    for (int i = 0; i < n; i++) {
        s_settings[i].key[sizeof(s_settings[i].key) - 1] = 0;
        const int idx = pet_param_find(s_settings[i].key);
        if (idx < 0 || is_look_group(pet_param_info(idx)->group)) continue;
        pet_param_set(pet, idx, s_settings[i].value);
        used++;
    }
    ESP_LOGI(TAG, "its settings from the Studio (%d)", used);
    return used > 0;
}

void store_save_settings(const pet_t* pet) {
    if (!s_ok) return;
    int n = 0;
    for (int i = 0; i < pet_param_count() && n < 96; i++) {
        const pet_param_info_t* info = pet_param_info(i);
        if (is_look_group(info->group)) continue;
        strncpy(s_settings[n].key, info->key, sizeof(s_settings[n].key) - 1);
        s_settings[n].key[sizeof(s_settings[n].key) - 1] = 0;
        s_settings[n].value = pet_param_get(pet, i);
        n++;
    }
    if (nvs_set_blob(s_nvs, "settings", s_settings, (size_t)n * sizeof(saved_param_t)) == ESP_OK) nvs_commit(s_nvs);
}

bool store_revealed(void) {
    uint8_t v = 0;
    return s_ok && nvs_get_u8(s_nvs, "revealed", &v) == ESP_OK && v;
}

void store_set_revealed(void) {
    if (s_ok && nvs_set_u8(s_nvs, "revealed", 1) == ESP_OK) nvs_commit(s_nvs);
}

uint32_t store_custom_hash(void) {
    uint32_t h = 0;
    if (s_ok) nvs_get_u32(s_nvs, "custom", &h);
    return h;
}

void store_set_custom_hash(uint32_t h) {
    if (s_ok && nvs_set_u32(s_nvs, "custom", h) == ESP_OK) nvs_commit(s_nvs);
}

void store_factory_reset(void) {
    if (!s_ok) return;
    char tz[64];
    const bool has_tz = store_get_tz(tz, sizeof(tz));
    const int h24 = store_get_24h();
    const double timer = store_get_timer();
    pet_alarm_t alarms[PET_ALARMS_MAX];
    const int nalarms = store_get_alarms(alarms, PET_ALARMS_MAX);  // (your alarms stay too)
    const bool muted = store_get_muted();
    store_wifi_t wifis[STORE_WIFI_MAX];  // the Wi-Fi networks belong to the device, like the time zone
    const int nwifi = store_get_wifis(wifis);
    float lat, lon;
    char place[48];
    const bool has_place = store_get_place(&lat, &lon, place, sizeof(place));
    size_t settings = sizeof(s_settings);  // (your settings from the Studio stay too)
    if (nvs_get_blob(s_nvs, "settings", s_settings, &settings) != ESP_OK) settings = 0;
    nvs_erase_all(s_nvs);
    nvs_commit(s_nvs);
    if (settings && nvs_set_blob(s_nvs, "settings", s_settings, settings) == ESP_OK) nvs_commit(s_nvs);
    if (has_tz) store_set_tz(tz);  // put back everything that isn't part of the pet
    if (h24 >= 0) store_set_24h(h24);
    if (timer > 0.0) store_set_timer(timer);
    if (nalarms > 0) store_set_alarms(alarms, nalarms);
    if (muted) store_set_muted(true);
    if (nwifi && nvs_set_blob(s_nvs, "wifis", wifis, sizeof(store_wifi_t) * nwifi) == ESP_OK) nvs_commit(s_nvs);
    if (has_place) store_set_place(lat, lon, place);
    ESP_LOGI(TAG, "factory reset: eyes forgotten");
}

bool store_load_memory(pet_t* pet) {
    if (!s_ok) return false;
    uint8_t blob[PET_MEMORY_MAX];
    size_t size = sizeof(blob);
    if (nvs_get_blob(s_nvs, "mem", blob, &size) != ESP_OK) return false;
    const bool ok = pet_memory_load(pet, blob, (int)size);
    if (ok) {
        pet_memory_info_t m;
        pet_get_memory(pet, &m);
        ESP_LOGI(TAG, "it remembers you: %d days together, trust %.2f, confidence %.2f, playfulness %.2f%s",
                 m.days_together, m.trust, m.confidence, m.playfulness, m.grudge_left > 0.f ? ", still sulking" : "");
    } else {
        ESP_LOGW(TAG, "saved memories unreadable: starting fresh");
    }
    return ok;
}

void store_save_memory(pet_t* pet) {
    if (!s_ok) return;
    uint8_t blob[PET_MEMORY_MAX];
    const int n = pet_memory_save(pet, blob, sizeof(blob));
    if (n > 0 && nvs_set_blob(s_nvs, "mem", blob, (size_t)n) == ESP_OK) nvs_commit(s_nvs);
}

int store_get_wifis(store_wifi_t out[STORE_WIFI_MAX]) {
    if (!s_ok) return 0;
    size_t size = sizeof(store_wifi_t) * STORE_WIFI_MAX;
    if (nvs_get_blob(s_nvs, "wifis", out, &size) == ESP_OK) {
        int n = (int)(size / sizeof(store_wifi_t));
        for (int i = 0; i < n; i++) out[i].ssid[32] = out[i].pass[64] = 0;
        return n;
    }
    // Older firmware kept a single network under these two keys; read it as a list of one.
    size_t a = sizeof(out[0].ssid), b = sizeof(out[0].pass);
    if (nvs_get_str(s_nvs, "wifi_ssid", out[0].ssid, &a) != ESP_OK || !out[0].ssid[0]) return 0;
    if (nvs_get_str(s_nvs, "wifi_pass", out[0].pass, &b) != ESP_OK) out[0].pass[0] = 0;
    return 1;
}

void store_add_wifi(const char* ssid, const char* pass) {
    if (!s_ok || !ssid[0]) return;
    store_wifi_t old[STORE_WIFI_MAX], now[STORE_WIFI_MAX];
    const int n = store_get_wifis(old);
    int k = 0;
    memset(now, 0, sizeof(now));
    strlcpy(now[k].ssid, ssid, sizeof(now[k].ssid));
    strlcpy(now[k].pass, pass, sizeof(now[k].pass));
    k++;
    for (int i = 0; i < n && k < STORE_WIFI_MAX; i++)
        if (strcmp(old[i].ssid, ssid)) now[k++] = old[i];
    if (nvs_set_blob(s_nvs, "wifis", now, sizeof(store_wifi_t) * k) == ESP_OK) nvs_commit(s_nvs);
}

typedef struct {
    float lat, lon;
    char name[48];
} place_t;

bool store_get_place(float* lat, float* lon, char* name, size_t name_size) {
    place_t pl;
    size_t size = sizeof(pl);
    if (!s_ok || nvs_get_blob(s_nvs, "place", &pl, &size) != ESP_OK || size != sizeof(pl)) return false;
    *lat = pl.lat, *lon = pl.lon;
    pl.name[sizeof(pl.name) - 1] = 0;
    if (name) strlcpy(name, pl.name, name_size);
    return true;
}

void store_set_place(float lat, float lon, const char* name) {
    if (!s_ok) return;
    place_t pl = {lat, lon, {0}};
    strlcpy(pl.name, name, sizeof(pl.name));
    if (nvs_set_blob(s_nvs, "place", &pl, sizeof(pl)) == ESP_OK) nvs_commit(s_nvs);
}

bool store_get_muted(void) {
    uint8_t v = 0;
    return s_ok && nvs_get_u8(s_nvs, "mute", &v) == ESP_OK && v;
}

bool store_get_blob(const char* key, void* out, size_t size) {
    size_t n = size;
    return s_ok && nvs_get_blob(s_nvs, key, out, &n) == ESP_OK && n == size;
}

void store_set_blob(const char* key, const void* data, size_t size) {
    if (s_ok && nvs_set_blob(s_nvs, key, data, size) == ESP_OK) nvs_commit(s_nvs);
}

void store_set_muted(bool muted) {
    if (s_ok && nvs_set_u8(s_nvs, "mute", muted ? 1 : 0) == ESP_OK) nvs_commit(s_nvs);
}

bool store_get_tz(char* out, size_t size) {
    size_t n = size;
    return s_ok && nvs_get_str(s_nvs, "tz", out, &n) == ESP_OK && out[0];
}

void store_set_tz(const char* tz) {
    if (s_ok && nvs_set_str(s_nvs, "tz", tz) == ESP_OK) nvs_commit(s_nvs);
}

int store_get_24h(void) {
    uint8_t v = 0;
    return (s_ok && nvs_get_u8(s_nvs, "h24", &v) == ESP_OK) ? (v != 0) : -1;
}

void store_set_24h(int on) {
    if (s_ok && nvs_set_u8(s_nvs, "h24", on ? 1 : 0) == ESP_OK) nvs_commit(s_nvs);
}

double store_get_timer(void) {
    double v = 0.0;
    size_t n = sizeof(v);
    return (s_ok && nvs_get_blob(s_nvs, "timer", &v, &n) == ESP_OK && n == sizeof(v)) ? v : 0.0;
}

int store_get_alarms(pet_alarm_t* out, int max) {
    size_t n = sizeof(pet_alarm_t) * (size_t)max;
    if (!s_ok || nvs_get_blob(s_nvs, "alarms", out, &n) != ESP_OK || n % sizeof(pet_alarm_t)) return 0;
    return (int)(n / sizeof(pet_alarm_t));
}

void store_set_alarms(const pet_alarm_t* a, int n) {
    if (!s_ok) return;
    esp_err_t err = n > 0 ? nvs_set_blob(s_nvs, "alarms", a, sizeof(pet_alarm_t) * (size_t)n) : nvs_erase_key(s_nvs, "alarms");
    if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) nvs_commit(s_nvs);
}

void store_set_timer(double unix_end) {
    if (!s_ok) return;
    esp_err_t err = unix_end > 0.0 ? nvs_set_blob(s_nvs, "timer", &unix_end, sizeof(unix_end))
                                   : nvs_erase_key(s_nvs, "timer");
    if (err == ESP_OK) nvs_commit(s_nvs);
}

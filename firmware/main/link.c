// The USB serial console (see link.h). Parsing happens on the serial reader task; the commands
// run on the pet task, and changed settings are written to flash from console_update().
#include "link.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "look.h"
#include "radio.h"
#include "store.h"

static const char* TAG = "link";
static int64_t s_look_dirty = -1, s_settings_dirty = -1;  // when (us) a change wants saving
static int64_t s_near_at = -10000000;  // when (us) the Mac on the cable last said its Hex is near

static void send(const char* fmt, ...) {  // one whole line at a time, so the log can't split it
    char line[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line) - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(line) - 2) n = (int)sizeof(line) - 2;
    line[n++] = '\n';
    fwrite(line, 1, (size_t)n, stdout);
    fflush(stdout);
}

// The settings that make up his look (saved with his eyes) as opposed to how he behaves. Keep this
// list in step with store.c and look.c.
static bool is_look(int idx) {
    const char* g = pet_param_info(idx)->group;
    return !strcmp(g, "Layout") || !strcmp(g, "Shape") || !strcmp(g, "Color") || !strcmp(g, "Pupil");
}

bool link_parse(const char* s, link_cmd_t* out) {
    memset(out, 0, sizeof(*out));
    if (!strcmp(s, "hello")) out->kind = LINK_HELLO;
    else if (!strcmp(s, "get")) out->kind = LINK_GET;
    else if (!strcmp(s, "state")) out->kind = LINK_STATE;
    else if (!strcmp(s, "roll")) out->kind = LINK_ROLL;
    else if (!strcmp(s, "battery")) out->kind = LINK_BATTERY;
    else if (!strncmp(s, "mute ", 5)) {
        out->kind = LINK_MUTE;
        out->value = (float)atoi(s + 5);
    } else if (!strncmp(s, "near ", 5)) {
        out->kind = LINK_NEAR;
        out->id = (uint32_t)strtoul(s + 5, NULL, 10);
    } else if (!strncmp(s, "friend ", 7)) {
        out->kind = LINK_FRIEND;
        strncpy(out->text, s + 7, sizeof(out->text) - 1);
    } else if (!strncmp(s, "set ", 4)) {
        // "set <key> <value>": split off the key, then read the number after it
        const char* k = s + 4;
        while (*k == ' ') k++;
        const char* e = k;
        while (*e && *e != ' ') e++;
        const size_t n = (size_t)(e - k);
        char* end;
        const float v = strtof(e, &end);
        if (!n || n >= sizeof(out->key) || end == e) {
            send("@hex err set: set <key> <value>");
            return false;
        }
        out->kind = LINK_SET;
        memcpy(out->key, k, n);
        out->value = v;
    } else {
        return false;
    }
    return true;
}

void link_handle(pet_t* pet, const link_cmd_t* c) {
    switch (c->kind) {
        case LINK_HELLO:
            send("@hex hello 1 %d Hex", pet_param_count());
            break;
        case LINK_GET:
            for (int i = 0; i < pet_param_count(); i++) send("@hex p %s %.9g", pet_param_info(i)->key, pet_param_get(pet, i));  // (9 digits: colours exact)
            send("@hex end");
            break;
        case LINK_SET: {
            const int idx = pet_param_find(c->key);
            if (idx < 0) {
                send("@hex err unknown setting %s", c->key);
                break;
            }
            pet_param_set(pet, idx, c->value);
            const float v = pet_param_get(pet, idx);
            send("@hex ok %s %.9g", c->key, v);
            if (!strcmp(c->key, "clock.24h")) store_set_24h(v >= 0.5f);
            if (is_look(idx)) s_look_dirty = esp_timer_get_time();
            else s_settings_dirty = esp_timer_get_time();
            break;
        }
        case LINK_STATE: {
            pet_state_t s;
            pet_memory_info_t m;
            pet_get_state(pet, &s);
            pet_get_memory(pet, &m);
            send("@hex state mood=%s asleep=%d battery=%.0f plugged=%d muted=%d holiday=%d days=%d nights=%d bed=%.0f "
                 "wake=%.0f id=%u friend=%d playing=%d",
                 pet_expr_name(s.expression), s.asleep, s.battery, s.plugged_in, s.muted, s.holiday, m.days_together,
                 m.nights_learned, m.bed_minute, m.wake_minute, (unsigned)pet_friend_id(pet), s.friend_near, s.playing);
            break;
        }
        case LINK_BATTERY:  // (as PWR does)
            pet_event(pet, PET_EVENT_BATTERY, 1.f);
            send("@hex ok battery");
            break;
        case LINK_ROLL:
            look_roll(pet);
            send("@hex ok roll");
            break;
        case LINK_NEAR:
            s_near_at = esp_timer_get_time();
            pet_friend_near(pet, c->id, 1);
            break;
        case LINK_FRIEND:
            pet_friend_inbox(pet, c->text);
            break;
        case LINK_MUTE:
#if HEX_NO_AUDIO
            send("@hex ok mute 1");  // (no speaker: always silent)
#else
            pet_set_muted(pet, c->value != 0.f, 1);
            store_set_muted(c->value != 0.f);
            send("@hex ok mute %d", c->value != 0.f);
#endif
            break;
    }
}

bool link_cable_friend(void) { return esp_timer_get_time() - s_near_at < 6000000; }

void link_update(pet_t* pet) {
    const int64_t now = esp_timer_get_time();
    char msg[164];
    while (pet_friend_outbox(pet, msg, sizeof(msg)))  // (for the friend: over Bluetooth, or at the cable's other end)
        if (link_cable_friend() || !radio_send(msg)) send("@hex friend %s", msg);
    if (s_look_dirty >= 0 && now - s_look_dirty > 1500000) {  // (a slider being dragged: once it's let go)
        s_look_dirty = -1;
        store_save_look(pet);
        ESP_LOGI(TAG, "saved its look");
    }
    if (s_settings_dirty >= 0 && now - s_settings_dirty > 1500000) {
        s_settings_dirty = -1;
        store_save_settings(pet);
        ESP_LOGI(TAG, "saved its settings");
    }
}

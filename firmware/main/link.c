// The USB serial console (see link.h). Parsing happens on the serial reader task; the commands
// run on the pet task, and changed settings are written to flash from console_update().
#include "link.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "look.h"
#include "pack.h"
#include "radio.h"
#include "store.h"

static const char* TAG = "link";
static int64_t s_look_dirty = -1, s_settings_dirty = -1;  // when (us) a change wants saving
static int64_t s_near_at = -10000000;  // when (us) the Mac on the cable last said its Hex is near
// The studio holding him still (a pose, a paused timeline, an animation ended paused): the app asks for his state
// every 1.5 s while it's open, so if it goes quiet (quit, cable out) he lets go by himself instead of staying frozen.
static bool s_studio = false;
static int64_t s_heard_at = 0;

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
    } else if (!strncmp(s, "play ", 5)) {
        out->kind = LINK_PLAY;  // play <clip> [from seconds]
        char* e;
        out->value = (float)strtol(s + 5, &e, 10);
        out->id = (uint32_t)(int32_t)lroundf(1000.f * (*e ? strtof(e, NULL) : 0.f));  // (ms in)
    } else if (!strncmp(s, "seek ", 5)) {
        out->kind = LINK_SEEK;  // seek <clip> <seconds>: paused there (the studio's timeline)
        char* e;
        out->value = (float)strtol(s + 5, &e, 10);
        out->id = (uint32_t)(int32_t)lroundf(1000.f * (*e ? strtof(e, NULL) : 0.f));
    } else if (!strcmp(s, "stop")) {
        out->kind = LINK_STOP;
    } else if (!strncmp(s, "trigger ", 8)) {
        char* e;
        out->kind = LINK_TRIGGER;
        out->value = (float)strtol(s + 8, &e, 10);
        out->id = (uint32_t)(*e ? strtol(e, NULL, 10) : -1);
    } else if (!strncmp(s, "hold ", 5)) {
        out->kind = LINK_HOLD;
        if (!strcmp(s + 5, "off")) out->value = 0.f;
        else if (pack_unb64(s + 5, (uint8_t*)out->text, 96) == 96) out->value = 1.f;
        else {
            send("@hex err hold: off, or 48 values (base64 of int16 x 500)");
            return false;
        }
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
    s_heard_at = esp_timer_get_time();
    if (c->kind == LINK_PLAY || c->kind == LINK_SEEK || (c->kind == LINK_HOLD && c->value > 0.f)) s_studio = true;
    if (c->kind == LINK_STOP || (c->kind == LINK_HOLD && c->value <= 0.f)) s_studio = false;
    switch (c->kind) {
        case LINK_HELLO:
            send("@hex hello 3 %d Hex", pet_param_count());  // (2: Hex packs, pack.h; 3: seek)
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
        case LINK_PACK:
            pack_apply(pet);
            break;
        case LINK_PLAY:
            send(pet_custom_play_from(pet, (int)c->value, (float)(int32_t)c->id / 1000.f) ? "@hex ok play %d"
                                                                                          : "@hex err play %d: no such animation",
                 (int)c->value);
            break;
        case LINK_SEEK:  // (quiet on success: it comes often while scrubbing)
            if (!pet_custom_seek(pet, (int)c->value, (float)(int32_t)c->id / 1000.f)) send("@hex err seek %d: no such animation", (int)c->value);
            break;
        case LINK_STOP:
            pet_custom_stop(pet);
            send("@hex ok stop");
            break;
        case LINK_HOLD:
            if (c->value > 0.f) {
                float pose[48];
                for (int i = 0; i < 48; i++) {
                    int16_t q;
                    memcpy(&q, c->text + 2 * i, 2);
                    pose[i] = (float)q / 500.f;
                }
                pet_custom_hold(pet, pose);
            } else {
                pet_custom_hold(pet, NULL);
            }
            break;
        case LINK_TRIGGER:
            send("@hex ok trigger %d %d", (int)c->value, pet_custom_trigger(pet, (int)c->value, (int)(int32_t)c->id));
            break;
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
    if (s_studio && now - s_heard_at > 10000000) {  // (10 s without a word from the app)
        s_studio = false;
        pet_custom_hold(pet, NULL);
        pet_custom_stop(pet);
    }
    pack_update(pet);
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

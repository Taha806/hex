// The USB serial console (see console.h). Parsing happens on the serial reader task; the commands
// run on the pet task, and changed settings are written to flash from console_update().
#include "console.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "look.h"
#include "store.h"

static const char* TAG = "console";

// When (in microseconds) a `set` last changed something that still needs saving, or -1.
// We wait until things go quiet before writing to flash, so a script sending a burst of
// `set` lines causes one write instead of fifty.
static int64_t s_look_dirty = -1, s_settings_dirty = -1;
#define SAVE_AFTER_US 1500000

// Print one whole line in a single write. The log runs on other tasks and shares the port, and
// printing piece by piece lets a log line land in the middle of ours.
static void reply(const char* fmt, ...) {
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
    return !strcmp(g, "Layout") || !strcmp(g, "Shape") || !strcmp(g, "Color") || !strcmp(g, "Pupil") ||
           !strcmp(g, "Shine");
}

bool console_parse(const char* s, console_cmd_t* out) {
    memset(out, 0, sizeof(*out));
    if (!strcmp(s, "help")) out->kind = CON_HELP;
    else if (!strcmp(s, "get")) out->kind = CON_GET;
    else if (!strcmp(s, "state")) out->kind = CON_STATE;
    else if (!strcmp(s, "roll")) out->kind = CON_ROLL;
    else if (!strcmp(s, "battery")) out->kind = CON_BATTERY;
    else if (!strncmp(s, "mute ", 5)) {
        out->kind = CON_MUTE;
        out->value = (float)atoi(s + 5);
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
            reply("@hex err usage: set <key> <value>");
            return false;
        }
        out->kind = CON_SET;
        memcpy(out->key, k, n);
        out->value = v;
    } else {
        return false;
    }
    return true;
}

void console_handle(pet_t* pet, const console_cmd_t* c) {
    switch (c->kind) {
        case CON_HELP:
            reply("@hex commands: get | set <key> <value> | state | roll | battery | mute 0|1");
            reply("@hex           time <unix> <POSIX TZ> [12|24] | timer <minutes> | boot | wifi setup");
            break;
        case CON_GET:
            // %.9g so colours (stored as floats) come back exactly
            for (int i = 0; i < pet_param_count(); i++)
                reply("@hex p %s %.9g", pet_param_info(i)->key, pet_param_get(pet, i));
            reply("@hex end");
            break;
        case CON_SET: {
            const int idx = pet_param_find(c->key);
            if (idx < 0) {
                reply("@hex err unknown setting %s", c->key);
                break;
            }
            pet_param_set(pet, idx, c->value);
            const float v = pet_param_get(pet, idx);  // (read back: the engine clamps to the range)
            reply("@hex ok %s %.9g", c->key, v);
            if (!strcmp(c->key, "clock.24h")) store_set_24h(v >= 0.5f);
            if (is_look(idx)) s_look_dirty = esp_timer_get_time();
            else s_settings_dirty = esp_timer_get_time();
            break;
        }
        case CON_STATE: {
            pet_state_t s;
            pet_memory_info_t m;
            pet_get_state(pet, &s);
            pet_get_memory(pet, &m);
            reply("@hex state mood=%s asleep=%d battery=%.0f plugged=%d muted=%d holiday=%d days=%d nights=%d "
                  "bed=%.0f wake=%.0f playing=%d",
                  pet_expr_name(s.expression), s.asleep, s.battery, s.plugged_in, s.muted, s.holiday,
                  m.days_together, m.nights_learned, m.bed_minute, m.wake_minute, s.playing);
            break;
        }
        case CON_BATTERY:
            pet_event(pet, PET_EVENT_BATTERY, 1.f);
            reply("@hex ok battery");
            break;
        case CON_ROLL:
            look_roll(pet);
            reply("@hex ok roll");
            break;
        case CON_MUTE:
#if HEX_NO_AUDIO
            reply("@hex ok mute 1");  // built without sound: he's always quiet
#else
            pet_set_muted(pet, c->value != 0.f, 1);
            store_set_muted(c->value != 0.f);
            reply("@hex ok mute %d", c->value != 0.f);
#endif
            break;
    }
}

void console_update(pet_t* pet) {
    const int64_t now = esp_timer_get_time();
    if (s_look_dirty >= 0 && now - s_look_dirty > SAVE_AFTER_US) {
        s_look_dirty = -1;
        store_save_look(pet);
        ESP_LOGI(TAG, "saved his look");
    }
    if (s_settings_dirty >= 0 && now - s_settings_dirty > SAVE_AFTER_US) {
        s_settings_dirty = -1;
        store_save_settings(pet);
        ESP_LOGI(TAG, "saved his settings");
    }
}

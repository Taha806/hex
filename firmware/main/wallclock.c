// The clock (see wallclock.h). The serial reader task turns each line from USB into a clock_cmd_t
// and queues it; wallclock_update() drains the queue on the pet task, so nothing here touches the
// pet from another task. Once the time is known it's fed to the engine every frame, with the UTC
// offset worked out again each minute.
#include "wallclock.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "board.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "console.h"
#include "store.h"
#include "wifi_time.h"

static const char* TAG = "clock";

typedef struct {
    bool is_console; // a console command (console.h) in `con`; otherwise one of the below
    double unix;     // > 0: set the clock to this...
    char tz[64];     // ...and this time zone ("" = keep the one it has)
    int h24;         // ...and this clock format (-1 = keep)
    float timer_s;   // unix == 0: start a timer this long (0 = stop it)
    bool quiet;      // when setting the clock, don't show the time afterwards
    bool boot;       // replay the first boot (with the eyes he has now)
    console_cmd_t con;
} clock_cmd_t;

static bool s_valid, s_show;
static int s_offset_min;
static int64_t s_offset_minute = -1;  // the minute the UTC offset was worked out for
static double s_saved_timer = -1.0;
static QueueHandle_t s_cmds;

// Days since 1970-01-01 of a calendar date (proleptic Gregorian, Howard Hinnant's algorithm).
// With tm_as_utc() it's a portable timegm(): a broken-down time to seconds as if it were UTC,
// without going through TZ.
static int64_t days_from_civil(int y, int m, int d) {
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const int yoe = (int)(y - era * 400);
    const int doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

static int64_t tm_as_utc(const struct tm* t) {
    return days_from_civil(t->tm_year + 1900, t->tm_mon + 1, t->tm_mday) * 86400 + t->tm_hour * 3600 + t->tm_min * 60 +
           t->tm_sec;
}

// The UTC offset right now, by the TZ rule (so it moves with summer time).
static int utc_offset_min(time_t now) {
    struct tm local;
    localtime_r(&now, &local);
    return (int)((tm_as_utc(&local) - (int64_t)now) / 60);
}

static bool valid_tz(const char* tz, size_t n) {
    if (!n || (!isalpha((unsigned char)tz[0]) && tz[0] != '<')) return false;
    for (size_t i = 0; i < n; i++)
        if (!isalnum((unsigned char)tz[i]) && !strchr("+-,./:<>", tz[i])) return false;
    return true;
}

static void apply_tz(const char* tz) {
    setenv("TZ", tz, 1);
    tzset();
    s_offset_minute = -1;
}

static void log_time(const char* what) {
    const time_t now = time(NULL);
    struct tm local;
    localtime_r(&now, &local);
    ESP_LOGI(TAG, "%s: %04d-%02d-%02d %02d:%02d:%02d %s (UTC%+d:%02d)", what, local.tm_year + 1900, local.tm_mon + 1,
             local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec, getenv("TZ"), utc_offset_min(now) / 60,
             abs(utc_offset_min(now)) % 60);
}

void wallclock_init(i2c_master_bus_handle_t bus) {
    store_init();
    char tz[64];
    apply_tz(store_get_tz(tz, sizeof(tz)) ? tz : "UTC0");
    const bool rtc = board_rtc_init(bus) == ESP_OK;
    struct tm utc;
    if (rtc && board_rtc_read(&utc) && utc.tm_year >= 124) {  // 2024 or later means someone set it
        const struct timeval tv = {.tv_sec = (time_t)tm_as_utc(&utc)};
        settimeofday(&tv, NULL);
        s_valid = true;
        log_time("clock");
    } else if (!rtc && time(NULL) > 1700000000) {  // no RTC chip, but the time survived a soft reset
        s_valid = true;
        log_time("clock (no RTC chip: it's lost at power-off)");
    } else {
        ESP_LOGW(TAG, "%s: it doesn't know the time. Set it up on Wi-Fi (BOOT + touch), or run scripts/sync_clock.py over USB",
                 rtc ? "the RTC was never set or lost power" : "no RTC chip found");
    }
}

// --------------------------------------------------- serial commands (USB-C)

static void parse_line(char* s) {
    while (*s == ' ') s++;
    {  // the console's commands (console.h) first
        clock_cmd_t c = {.is_console = true, .h24 = -1};
        if (console_parse(s, &c.con)) {
            if (xQueueSend(s_cmds, &c, pdMS_TO_TICKS(50)) != pdTRUE) ESP_LOGW(TAG, "too many commands at once");
            return;
        }
    }
    if (!strcmp(s, "boot")) {  // see the first boot again without a factory reset
        const clock_cmd_t c = {.h24 = -1, .boot = true};
        xQueueSend(s_cmds, &c, 0);
        return;
    }
    if (!strcmp(s, "wifi setup")) {  // same as BOOT + touch
        wifi_setup_begin();
        return;
    }
    if (!strncmp(s, "timer ", 6)) {  // for trying the timer (and the speaker) without voice commands
        char* p;
        const double minutes = strtod(s + 6, &p);
        if (p == s + 6 || minutes < 0.0 || minutes > 24 * 60) {
            ESP_LOGW(TAG, "timer: minutes, e.g. timer 5 (timer 0 stops it)");
            return;
        }
        const clock_cmd_t c = {.h24 = -1, .timer_s = (float)(minutes * 60.0)};
        xQueueSend(s_cmds, &c, 0);
        return;
    }
    if (strncmp(s, "time ", 5) != 0) {
        if (*s) ESP_LOGI(TAG, "commands: time <unix seconds> <POSIX TZ> [12|24] | timer <minutes> | help | get | set <key> <value> | state | roll | battery | mute 0|1 | wifi setup | boot");
        return;
    }
    clock_cmd_t c = {.h24 = -1};
    char* p;
    c.unix = strtod(s + 5, &p);
    if (p == s + 5 || c.unix < 1.6e9 || c.unix > 4.0e9) {
        ESP_LOGW(TAG, "time: that's not a unix time");
        return;
    }
    while (*p == ' ') p++;
    const char* tz = p;
    while (*p && *p != ' ') p++;
    const size_t n = (size_t)(p - tz);
    if (n && (n >= sizeof(c.tz) || !valid_tz(tz, n))) {
        ESP_LOGW(TAG, "time: that's not a POSIX TZ rule");
        return;
    }
    memcpy(c.tz, tz, n);
    c.tz[n] = 0;
    while (*p == ' ') p++;
    if (!strcmp(p, "24")) c.h24 = 1;
    else if (!strcmp(p, "12")) c.h24 = 0;
    xQueueSend(s_cmds, &c, 0);  // the pet task applies it
}

static void serial_task(void* arg) {
    static char line[200];  // longer lines are cut short (the longest command is well under this)
    int n = 0;
    for (;;) {
        char ch;
        if (usb_serial_jtag_read_bytes(&ch, 1, portMAX_DELAY) != 1) continue;
        if (ch != '\n' && ch != '\r') {
            if (n < (int)sizeof(line) - 1) line[n++] = ch;
            continue;
        }
        line[n] = 0;
        n = 0;
        parse_line(line);
    }
}

static void set_clock(pet_t* pet, const clock_cmd_t* c) {
    const struct timeval tv = {.tv_sec = (time_t)c->unix, .tv_usec = (suseconds_t)((c->unix - floor(c->unix)) * 1e6)};
    settimeofday(&tv, NULL);
    s_valid = true;
    struct tm utc;
    gmtime_r(&tv.tv_sec, &utc);
    const bool kept = board_rtc_write(&utc);
    if (c->tz[0]) {
        apply_tz(c->tz);
        store_set_tz(c->tz);
    }
    if (c->h24 >= 0) {
        pet_param_set(pet, pet_param_find("clock.24h"), (float)c->h24);
        store_set_24h(c->h24);
    }
    const int h24 = pet_param_get(pet, pet_param_find("clock.24h")) >= 0.5f;
    log_time(kept ? "clock set" : "clock set (no RTC chip: until power-off)");
    ESP_LOGI(TAG, "showing %s-hour time", h24 ? "24" : "12");
    if (!c->quiet) s_show = true;  // feed_time() shows it, once the engine has the new time
}

static void feed_time(pet_t* pet) {
    if (s_valid) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        if (tv.tv_sec / 60 != s_offset_minute) {  // offsets only change on the minute, so check once a minute
            s_offset_min = utc_offset_min(tv.tv_sec);
            s_offset_minute = tv.tv_sec / 60;
        }
        pet_feed_time(pet, (double)tv.tv_sec + tv.tv_usec * 1e-6, s_offset_min);
        if (s_show) {
            s_show = false;
            pet_show_time(pet);
        }
    }
}

void wallclock_update(pet_t* pet) {
    static clock_cmd_t cmd;  // static to keep it off the pet task's stack
    // Up to a whole queue's worth per frame, so a script sending a burst of `set` lines is
    // applied in one go rather than one per frame.
    for (int k = 0; k < 24 && s_cmds && xQueueReceive(s_cmds, &cmd, 0) == pdTRUE; k++) {
        if (cmd.is_console) {
            console_handle(pet, &cmd.con);
        } else if (cmd.boot) {
            pet_play_boot(pet, 1.f);
        } else if (cmd.unix > 0.0) {
            set_clock(pet, &cmd);
        } else if (cmd.timer_s > 0.f) {
            pet_timer_start(pet, cmd.timer_s);
            ESP_LOGI(TAG, "timer: %.0f s", cmd.timer_s);
        } else {
            pet_timer_stop(pet);
            ESP_LOGI(TAG, "timer stopped");
        }
    }
    console_update(pet);
    feed_time(pet);
    // A running timer is kept in flash, so it survives a power-off. It's only written when the end
    // time changes (a timer started or stopped), not every frame.
    const double end = pet_timer_end(pet);
    if (end != s_saved_timer) {
        store_set_timer(end);
        s_saved_timer = end;
    }
}

bool wallclock_valid(void) { return s_valid; }

void wallclock_set(double unix, const char* tz, bool show) {
    clock_cmd_t c = {.h24 = -1, .unix = unix, .quiet = !show};
    if (tz && tz[0] && strlen(tz) < sizeof(c.tz) && valid_tz(tz, strlen(tz))) strcpy(c.tz, tz);
    if (s_cmds) xQueueSend(s_cmds, &c, 0);  // the pet task applies it
}

void wallclock_start(pet_t* pet) {
    feed_time(pet);  // the time first (the clock format was already applied with the look)...
    const double saved = store_get_timer();
    if (saved > 0.0) pet_timer_restore(pet, saved);  // ...then a timer it was running, if it hasn't run out
    s_saved_timer = saved;

    s_cmds = xQueueCreate(24, sizeof(clock_cmd_t));
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (s_cmds && usb_serial_jtag_driver_install(&cfg) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();  // the log (and printf) keep going out the same port
        xTaskCreatePinnedToCore(serial_task, "serial", 4096, NULL, 3, NULL, 0);
    } else {
        ESP_LOGW(TAG, "no USB serial: the clock can't be set");
    }
}

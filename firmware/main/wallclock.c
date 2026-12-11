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
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "link.h"
#include "pack.h"
#include "store.h"
#include "wifi_time.h"

static const char* TAG = "clock";

typedef struct {
    bool is_link;    // a Studio command (link.h), or:
    double unix;     // > 0: set the clock...
    char tz[64];     // "" = keep
    int h24;         // -1 = keep
    float timer_s;   // ...or else start a timer (0 = stop it)
    bool quiet;      // (setting the clock: don't show it)
    bool boot;       // or: play the first boot again (on its eyes as they are)
    char say[64];    // or: words, as if he'd heard them ("say set an alarm")
    link_cmd_t link;
} clock_cmd_t;

static bool s_valid, s_show;
static volatile bool s_hold;      // (internet time on its way: the RTC is about to be stale)
static int64_t s_checked_us = -1;  // when the clock was last checked against the RTC
static int s_offset_min;
static int64_t s_offset_minute = -1;  // the minute the UTC offset was worked out for
static double s_saved_timer = -1.0;
static pet_alarm_t s_saved_alarms[PET_ALARMS_MAX];
static int s_saved_nalarms = -1;
static pet_alarm_t s_pending_alarms[PET_ALARMS_MAX];  // (saved alarms it couldn't take yet: it didn't know the time)
static int s_pending_n = 0;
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
        ESP_LOGW(TAG, "%s: it doesn't know the time. Plug it into the Mac and run scripts/sync_clock.sh",
                 rtc ? "the RTC was never set or lost power" : "no RTC chip found");
    }
}

// --------------------------------------------------- serial commands (USB-C)

static void parse_line(char* s) {
    while (*s == ' ') s++;
    {  // Hex packs arriving (pack.h): the data lines never go through the queue
        bool ready;
        if (pack_line(s, &ready)) {
            if (ready) {
                clock_cmd_t c = {.is_link = true, .h24 = -1};
                c.link.kind = LINK_PACK;
                xQueueSend(s_cmds, &c, pdMS_TO_TICKS(50));
            }
            return;
        }
    }
    {  // the Studio's commands (link.h)
        clock_cmd_t c = {.is_link = true, .h24 = -1};
        if (link_parse(s, &c.link)) {
            if (xQueueSend(s_cmds, &c, pdMS_TO_TICKS(50)) != pdTRUE) ESP_LOGW(TAG, "too many commands at once");
            return;
        }
    }
    if (!strcmp(s, "boot")) {  // see the first boot again without a factory reset
        const clock_cmd_t c = {.h24 = -1, .boot = true};
        xQueueSend(s_cmds, &c, 0);
        return;
    }
    if (!strncmp(s, "say ", 4)) {  // for trying voice commands without the mic
        clock_cmd_t c = {.h24 = -1};
        strncpy(c.say, s + 4, sizeof(c.say) - 1);
        xQueueSend(s_cmds, &c, 0);
        return;
    }
    if (!strcmp(s, "wifi setup")) {  // (as BOOT + touch does)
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
        if (*s) ESP_LOGI(TAG, "commands: time <unix seconds> <POSIX TZ> [12|24] | timer <minutes> | say <words> | hello | get | set <key> <value> | state | roll | mute 0|1 | wifi setup | boot");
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
    s_hold = false;  // (the RTC gets it next)
    s_checked_us = esp_timer_get_time();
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
    static clock_cmd_t cmd;  // (not on the stack)
    for (int k = 0; k < 24 && s_cmds && xQueueReceive(s_cmds, &cmd, 0) == pdTRUE; k++) {  // (a slider's burst, all at once)
        if (cmd.is_link) {
            link_handle(pet, &cmd.link);
        } else if (cmd.say[0]) {
            const pet_command_t k = pet_heard(pet, cmd.say);
            ESP_LOGI(TAG, "say \"%s\": command %d", cmd.say, (int)k);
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
    link_update(pet);
    wallclock_check(300);  // (every 5 minutes, awake: the clock against the RTC)
    feed_time(pet);
    // A running timer is kept in flash, so it survives a power-off. It's only written when the end
    // time changes (a timer started or stopped), not every frame.
    const double end = pet_timer_end(pet);
    if (end != s_saved_timer) {
        store_set_timer(end);
        s_saved_timer = end;
    }
    if (s_pending_n > 0) {  // the alarm clock's list, handed back once it knows the time
        if (pet_alarms_restore(pet, s_pending_alarms, s_pending_n)) s_pending_n = 0;
        else return;
    }
    pet_alarm_t now[PET_ALARMS_MAX];
    const int n = pet_alarms_get(pet, now, PET_ALARMS_MAX);
    if (n != s_saved_nalarms || memcmp(now, s_saved_alarms, sizeof(pet_alarm_t) * (size_t)n)) {
        store_set_alarms(now, n);
        memcpy(s_saved_alarms, now, sizeof(pet_alarm_t) * (size_t)n);
        s_saved_nalarms = n;
    }
}

bool wallclock_valid(void) { return s_valid; }

void wallclock_hold(bool on) { s_hold = on; }

void wallclock_check(int every_s) {
    const int64_t now_us = esp_timer_get_time();
    if (!s_valid || s_hold || (s_checked_us >= 0 && now_us - s_checked_us < (int64_t)every_s * 1000000)) return;
    s_checked_us = now_us;
    struct tm utc;
    if (!board_rtc_read(&utc) || utc.tm_year < 124) return;  // (no RTC chip, or it's never been set)
    const int64_t rtc = tm_as_utc(&utc);  // (whole seconds: the true time is in [rtc, rtc + 1))
    struct timeval tv;
    gettimeofday(&tv, NULL);
    const double sys = (double)tv.tv_sec + tv.tv_usec * 1e-6;
    double fix;
    if (sys < (double)rtc) fix = (double)rtc + 0.02;         // behind: just into that second
    else if (sys >= (double)rtc + 1.0) fix = (double)rtc + 0.98;  // ahead: just before the next
    else return;                                              // (right, as near as the RTC can tell)
    const struct timeval t2 = {.tv_sec = (time_t)fix, .tv_usec = (suseconds_t)((fix - floor(fix)) * 1e6)};
    settimeofday(&t2, NULL);
    if (fabs(fix - sys) >= 1.0) ESP_LOGI(TAG, "clock drifted %+.1f s: put right from the RTC", sys - fix);
}

void wallclock_set(double unix, const char* tz, bool show) {
    clock_cmd_t c = {.h24 = -1, .unix = unix, .quiet = !show};
    if (tz && tz[0] && strlen(tz) < sizeof(c.tz) && valid_tz(tz, strlen(tz))) strcpy(c.tz, tz);
    if (!s_cmds || xQueueSend(s_cmds, &c, 0) != pdTRUE) s_hold = false;  // the pet task applies it (or: it can't)
}

void wallclock_start(pet_t* pet) {
    feed_time(pet);  // the time first (the clock format was already applied with the look)...
    const double saved = store_get_timer();
    if (saved > 0.0) pet_timer_restore(pet, saved);  // ...then a timer it was running, if it hasn't run out
    s_saved_timer = saved;
    s_saved_nalarms = store_get_alarms(s_saved_alarms, PET_ALARMS_MAX);  // ...and the alarm clock's list
    if (s_saved_nalarms > 0 && !pet_alarms_restore(pet, s_saved_alarms, s_saved_nalarms)) {
        memcpy(s_pending_alarms, s_saved_alarms, sizeof(s_saved_alarms));
        s_pending_n = s_saved_nalarms;
    }

    s_cmds = xQueueCreate(24, sizeof(clock_cmd_t));
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (s_cmds && usb_serial_jtag_driver_install(&cfg) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();  // the log (and printf) keep going out the same port
        xTaskCreatePinnedToCore(serial_task, "serial", 4096, NULL, 3, NULL, 0);
    } else {
        ESP_LOGW(TAG, "no USB serial: the clock can't be set");
    }
}

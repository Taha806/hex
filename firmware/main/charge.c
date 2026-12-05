// Charging kindly, and keeping count on battery (see charge.h).
#include "charge.h"

#include <math.h>
#include <string.h>
#include <time.h>

#include "board.h"
#include "esp_log.h"
#include "store.h"
#include "wallclock.h"

static const char* TAG = "battery";

// Charge voltage and current, as the AXP2101's codes (board.h, board_charge_set)
#define CV_80 1    // 4.0 V: about 80%
#define CV_FULL 3  // 4.2 V
#define I_PAUSE 0
#define I_WARM 4   // 100 mA
#define I_NIGHT 8  // 200 mA
// Temperatures are the motion sensor's own. It sits on the board beside the battery and reads a few
// degrees over the cell, warmed by the chip. Once over a limit it has to cool SLACK_C below it
// before charging speeds up again, so it doesn't flick back and forth.
#define WARM_C 50.f
#define HOT_C 57.f
#define SLACK_C 2.f
#define TOPUP_MIN 120.f  // minutes before you get up to start finishing to full
#define HOLD_FROM_MIN 60.f  // minutes before your bedtime to start holding at 80%

// ---- the report
// Saved to flash as one blob ("battrep"). Changing this struct changes its size, so an old saved
// report just won't load (store_get_blob checks the size).
typedef struct {
    uint32_t magic;
    uint32_t done;         // he's been plugged in since, so this is a whole trip's cost
    double start_unix;     // when he came off USB (0: not known)
    float start_pct, last_pct;
    float on_s, awake_s, nap_s, frames;
} report_t;
#define REPORT_MAGIC 0x48455842u  // "HEXB"
static report_t s_r;
static bool s_on_battery;
static float s_save_t, s_check_t;

static void report_log(const report_t* r, const char* when) {
    if (r->magic != REPORT_MAGIC || r->on_s < 60.f) return;
    const float used = r->start_pct >= 0.f && r->last_pct >= 0.f ? r->start_pct - r->last_pct : -1.f;
    const float h = r->on_s / 3600.f;
    ESP_LOGI(TAG, "%s: on battery %.1f h, %s%.0f%% used (%.0f%% -> %.0f%%, %.1f%% an hour); awake %.1f h at %.0f fps "
             "on average, napping %.1f h",
             when, (double)h, used < 0.f ? "?" : "", (double)fmaxf(used, 0.f), (double)r->start_pct,
             (double)r->last_pct, (double)(used >= 0.f && h > 0.f ? used / h : 0.f), (double)(r->awake_s / 3600.f),
             (double)(r->awake_s > 0.f ? r->frames / r->awake_s : 0.f), (double)(r->nap_s / 3600.f));
}

void charge_start(void) {
    report_t r;
    if (store_get_blob("battrep", &r, sizeof(r))) {
        report_log(&r, r.done ? "last time out" : "on battery till it restarted");
        s_r = r;
    }
}

void charge_napped(float seconds) {
    if (!s_on_battery) return;
    s_r.nap_s += seconds;
    s_r.on_s += seconds;
}

// ---- overnight
static float local_min(void) {
    const time_t now = time(NULL);
    struct tm t;
    localtime_r(&now, &t);
    return (float)(t.tm_hour * 60 + t.tm_min) + (float)t.tm_sec / 60.f;
}
static float wrap(float m) { return fmodf(fmodf(m, 1440.f) + 1440.f, 1440.f); }
static bool within(float now, float from, float to) {  // is now inside a stretch of the day? It may run over midnight
    from = wrap(from), to = wrap(to), now = wrap(now);
    return from <= to ? now >= from && now < to : now >= from || now < to;
}

typedef enum { MODE_FULL, MODE_HOLD, MODE_TOPUP, MODE_WARM, MODE_HOT } charge_mode_t;
static charge_mode_t s_mode = (charge_mode_t)-1;

// Picks the charging mode from the time of day, his learned bed and wake times, and how warm the
// board is, and sets the power chip to match. Logs whenever the mode changes.
static void plan_charge(pet_t* pet) {
    pet_memory_info_t m;
    pet_get_memory(pet, &m);
    charge_mode_t mode = MODE_FULL;
    float wake = 0.f;
    if (wallclock_valid() && m.nights_learned >= 3) {
        const float now = local_min(), bed = wrap(m.bed_minute);
        wake = wrap(m.wake_minute);
        // How long the hold would last. Under an hour isn't worth it, and over 14 hours isn't a real night.
        const float night = wrap(wake - TOPUP_MIN - (bed - HOLD_FROM_MIN));
        if (night >= 60.f && night <= 14.f * 60.f && within(now, bed - HOLD_FROM_MIN, wake - TOPUP_MIN)) mode = MODE_HOLD;
        else if (within(now, wake - TOPUP_MIN, wake + 60.f)) mode = MODE_TOPUP;
    }
    float c = 0.f;
    if (board_imu_temp(&c)) {  // warm: charge slower; hot: not at all
        const float hot = s_mode == MODE_HOT ? HOT_C - SLACK_C : HOT_C;
        const float warm = s_mode == MODE_HOT || s_mode == MODE_WARM ? WARM_C - SLACK_C : WARM_C;
        if (c > hot) mode = MODE_HOT;
        else if (c > warm) mode = MODE_WARM;
    }
    const int cv = mode == MODE_HOLD ? CV_80 : CV_FULL;
    const int cur = mode == MODE_HOT ? I_PAUSE : mode == MODE_WARM ? I_WARM
                    : mode == MODE_FULL ? board_charge_code_normal() : I_NIGHT;
    board_charge_set(cv, cur);
    if (mode != s_mode) {
        s_mode = mode;
        const int wh = (int)(wake / 60.f), wm = (int)fmodf(wake, 60.f);
        const float topup = wrap(wake - TOPUP_MIN);
        switch (mode) {
            case MODE_HOLD:
                ESP_LOGI(TAG, "charging to about 80%% for the night, full from %02d:%02d (you get up about %02d:%02d)",
                         (int)(topup / 60.f), (int)fmodf(topup, 60.f), wh, wm);
                break;
            case MODE_TOPUP: ESP_LOGI(TAG, "charging to full, gently, before you get up (about %02d:%02d)", wh, wm); break;
            case MODE_WARM: ESP_LOGW(TAG, "warm (%.0f C): charging slowly", (double)c); break;
            case MODE_HOT: ESP_LOGW(TAG, "too warm (%.0f C): charging paused till it cools", (double)c); break;
            default: ESP_LOGI(TAG, "charging to full"); break;
        }
    }
}

void charge_step(pet_t* pet, const pet_state_t* st, float dt, int fps) {
    const bool battery = !st->plugged_in && st->battery >= 0.f;
    if (battery && !s_on_battery) {  // off USB: a new tally
        memset(&s_r, 0, sizeof(s_r));
        s_r.magic = REPORT_MAGIC;
        s_r.start_unix = wallclock_valid() ? (double)time(NULL) : 0.0;
        s_r.start_pct = s_r.last_pct = st->battery;
        s_save_t = 0.f;
    } else if (!battery && s_on_battery) {  // back on USB: what it cost
        s_r.done = 1;
        store_set_blob("battrep", &s_r, sizeof(s_r));
        report_log(&s_r, "back on USB");
        s_mode = (charge_mode_t)-1;
    }
    s_on_battery = battery;
    if (battery) {
        s_r.on_s += dt;
        s_r.awake_s += dt;
        s_r.frames += 1.f;
        (void)fps;  // the average frame rate comes from counting frames against awake_s instead
        if (st->battery >= 0.f) s_r.last_pct = st->battery;
        s_save_t += dt;
        if (s_save_t > 600.f) {  // every 10 minutes, so a restart on battery doesn't lose the day's tally
            s_save_t = 0.f;
            store_set_blob("battrep", &s_r, sizeof(s_r));
        }
        return;
    }
    s_check_t -= dt;
    if (s_check_t <= 0.f) {  // on USB: rethink how to charge every 30 s
        s_check_t = 30.f;
        plan_charge(pet);
    }
}

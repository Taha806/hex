// Hex firmware: the eye engine (../core) running on the Waveshare ESP32-S3-Touch-AMOLED-1.75.
// The engine does all the thinking and drawing. This file gives it the time and the senses, and
// gets its pixels onto the panel as fast and as cleanly as it can.
//
// One frame of the pet task (core 1), top to bottom of the loop in pet_task():
//   1. senses_update() hands the engine the latest touch, IMU, sound, temperature, battery and
//      button readings, then pet_update() moves him on by dt (moods, gaze, springs, the shapes).
//   2. power_step() (power.h) picks the frame rate and brightness and says whether to nap.
//   3. pet_take_dirty_rects() says which parts of the screen changed (up to 12 windows: the eyes,
//      the battery liquid and so on). Nothing changed, nothing is drawn or sent.
//   4. Each window is split into BAND_ROWS-high bands, and the two cores draw them in pairs: this
//      core takes the upper band, the helper task on core 0 the lower one, each with its own
//      scratch memory. The whole frame lands in one of NBUF frame buffers in PSRAM.
//   5. The finished windows go to the panel task (also core 0), which copies them through small
//      DMA buffers in internal RAM and sends them over QSPI. Meanwhile this core is free to start
//      the next frame in the other frame buffer.
//   6. The loop sleeps until the next frame's deadline.
//
// Tearing: the panel refreshes its glass top to bottom 60 times a second and pulses its TE pin as
// each pass starts (board.h). The panel task times every send to stay just behind that pass, so
// the glass never shows half of one frame and half of the next (send_at() explains the timing).
// Calm windows, like the battery liquid, skip the wait. The log line every 3 s reports how many
// frames tore anyway.
//
// With the board turned in its case (BOARD_ROTATION, orient.h) the engine draws ready-turned, so
// the bands are already the panel's own rows in the order the glass refreshes them.
//
// Power: the chip drops to 80 MHz between frames. Asleep on battery and left alone, he naps
// (nap() below): the screen goes very dim, the codecs and the chip sleep, and a touch, BOOT,
// being picked up, USB power or a timer ending wakes him.

#include <assert.h>

#include <string.h>
#include <sys/time.h>

#include "audio.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "pet.h"
#include "look.h"
#include "power.h"
#include "link.h"
#include "pack.h"
#include "radio.h"
#include "store.h"
#include "senses.h"
#include "wallclock.h"
#include "charge.h"
#include "esp_sleep.h"
#include "voice.h"
#include "wifi_time.h"
#include "qrcode.h"

// Rows per band. Must be even (the panel's windows are). Each core's scratch grows with it, roughly
// 12*w*rows + 20*eye_w*rows bytes, so taller bands cost internal RAM; shorter ones cost more
// hand-offs between the cores.
#define BAND_ROWS 8
#define NBUF 2          // frame buffers in PSRAM: one being drawn while the other goes to the panel
#define NAP_CHECK_MS 400  // while napping, how often he wakes to feel for being picked up
#define NAP_BATTERY_MS 5000  // ...and how often he checks for USB power

#if BOARD_ROTATION != 0 && BOARD_LCD_W != BOARD_LCD_H
#error "turning the picture 90 degrees needs a square panel"
#endif

static const char* TAG = "deskpet";

// ------------------------------------------------------------- core 0 helper

// The helper on core 0 takes jobs off s_jobs: a band to draw, a piece of pet_prepare() work, or an
// "end" marker that it answers with a task notification, so the pet task knows the helper has
// finished everything queued before it.
typedef struct {
    int x, y, w, h;
    uint16_t* px;  // where to draw it: its rows in the frame buffer
    bool end;      // not a band: the frame is done, notify the pet task
    int prep;      // >= 0: not a band but part i of the frame's groundwork (pet_prepare)
} band_job_t;

static pet_t* s_pet;
// A frame is drawn whole into one of these (each changed window's rows packed one after another),
// then sent behind the glass's refresh, so the glass never shows half a frame.
static uint16_t* s_band[NBUF];
static pet_scratch_t* s_scratch[2];  // [0] helper (core 0), [1] pet task (core 1)
static QueueHandle_t s_jobs;  // the helper's bands, in order
static TaskHandle_t s_pet_task, s_helper_task;
static int64_t s_helper_us;

// The engine draws ready-turned for the case (pet_set_screen_turn), so a band is the panel's own
// rows, sent in the order the glass refreshes. Turning the picture afterwards would make each band
// a column across the glass, and fast moves would shear.
static void render_band(int scratch, const band_job_t* j) {
    pet_render_with(s_pet, s_scratch[scratch], j->px, j->w * 2, j->x, j->y, j->w, j->h, PET_FMT_RGB565_SWAPPED, 1);
}

static void helper_task(void* arg) {
    band_job_t j;
    for (;;) {
        if (xQueueReceive(s_jobs, &j, portMAX_DELAY) != pdTRUE) continue;
        if (j.end) {
            xTaskNotifyGive(s_pet_task);
            continue;
        }
        const int64_t t0 = esp_timer_get_time();
        if (j.prep >= 0) pet_prepare(s_pet, j.prep);
        else render_band(0, &j);
        s_helper_us += esp_timer_get_time() - t0;
    }
}

// How many windows of each frame buffer are still waiting to go to the panel (a frame can have up
// to twelve). The buffer can't be drawn into again until this is 0. s_freed is given as each
// window lands.
static volatile int s_inflight[NBUF];
static SemaphoreHandle_t s_freed;

// The panel's own task. Sending a window sets the panel's address window first, and the driver does
// that by spinning until the previous transfer is off the wire (~0.4 ms each at 40 MHz). So the
// drawing cores hand windows over here and carry on, and this task sleeps until each one has
// landed before it sends the next: the address is then set on an idle bus, with no spinning.
// Everything for the panel goes through this queue, in order, because a brightness command sent
// in the middle of a transfer would land in its pixels.
typedef enum { DISP_BAND, DISP_BRIGHTNESS, DISP_SYNC } disp_kind_t;
typedef struct {
    disp_kind_t kind;
    int x, y, w, h, buf;
    uint32_t frame;  // bands: which frame they belong to
    int off;         // where in the frame buffer its pixels start (later windows follow the first)
    int calm;        // only slow-moving things (the battery liquid): sent at once, without waiting for the refresh
} disp_item_t;



static QueueHandle_t s_disp_q;
static SemaphoreHandle_t s_disp_synced;

// A frame goes out through two chunk buffers in internal RAM, because the panel's DMA can't keep
// up reading PSRAM while both cores are drawing into it. One chunk is copied while the other is on
// the wire.
#define CHUNK_BYTES (BOARD_LCD_W * 16 * 2)  // 16 full-width rows: enough to keep the wire busy, and internal RAM is short
static uint16_t* s_chunk[2];

static float s_send_bps = 18e6f;  // how fast a frame goes out, bytes a second (measured as it goes)
static uint32_t s_tear_frames, s_tear_of;

// When to start sending rows [y0, y1) so that the glass's refresh (top to bottom once a period)
// has already passed every row before it's sent, and doesn't come round again until all of it has
// landed. Sending is faster than the refresh, so the send starts late enough that it would only
// catch the refresh up at the last row, and stays behind it all the way down.
// It takes two estimates of how long the send takes: the quickest it could possibly be (the bare
// wire), so it never overtakes the refresh, and a slow one, so it has surely landed before the
// next pass. margin is 0.7 ms of slack on both ends. Returns the start time, sets *fits if the
// frame fits between two passes, and *latest to the last moment it can start.
static int64_t send_at(int y0, int y1, int64_t fast_us, int64_t slow_us, bool* fits, int64_t* latest) {
    const int64_t te = board_te_last(), P = board_te_period(), now = esp_timer_get_time();
    const int64_t ty0 = (int64_t)y0 * P / BOARD_LCD_H, ty1 = (int64_t)y1 * P / BOARD_LCD_H, margin = 700;
    int64_t a = te + (ty0 > ty1 - fast_us ? ty0 : ty1 - fast_us) + margin;  // earliest start
    int64_t b = te + ty0 + P - slow_us - margin;                            // latest (it lands before the refresh is back)
    *fits = b >= a;
    if (!*fits) b = a;
    while (now > b) a += P, b += P;  // too late for this pass: aim for the next
    *latest = b;
    return now > a ? now : a;
}

// Sends one window of a frame to the panel, timed behind the glass's refresh unless it's calm.
static void send_frame(int x, int y, int w, int h, const uint16_t* fb, bool calm) {
    const int rows = (CHUNK_BYTES / (w * 2)) & ~1;  // rows per chunk, even because the panel's windows have to be
    int k = 0, pending = 0;
    int n = h < rows ? h : rows;
    memcpy(s_chunk[0], fb, (size_t)n * w * 2);  // first chunk copied now, so it's ready when it's time
    bool fits = true;
    // A calm window (the battery liquid's surface and its bubbles, a pixel or two a frame) goes straight
    // out. A tear in it wouldn't show, and waiting for the refresh would cost a whole pass: turned on the
    // panel, the liquid's window runs the panel's full height, so it only fits behind the refresh at the
    // very end of a pass, and the eyes' window would then wait for the next one. Two passes a frame
    // would mean 30 fps.
    if (board_te_ok() && !calm) {
        const double bytes = (double)w * h * 2;
        const int64_t fast_us = (int64_t)(bytes / (BOARD_LCD_PCLK_HZ / 2.0) * 1e6);  // 4 data lines: a byte every 2 clocks
        const int64_t slow_us = (int64_t)(bytes / s_send_bps * 1e6 * 1.15) + 200;
        int64_t latest;
        const int64_t at = send_at(y, y + h, fast_us, slow_us, &fits, &latest), wait = at - esp_timer_get_time();
        if (wait > 0) {
            // Sleep until then if there's room to wake up to 2 ms late (there usually is: a sleep of n
            // ticks lasts n - 1 to n ms). This core draws too, so spinning here would steal
            // milliseconds from it across a frame's several windows. Without that room, sleep most of
            // the way and spin the rest.
            const int64_t ticks = (wait + 999) / 1000 + 1;
            if (at + 2000 <= latest) {
                vTaskDelay((TickType_t)ticks);
            } else {
                if (wait >= 1500) vTaskDelay(pdMS_TO_TICKS(wait / 1000));
                while (esp_timer_get_time() < at) {}
            }
        }
    }
    const int64_t t0 = esp_timer_get_time(), te = board_te_last(), P = board_te_period();
    for (int r = 0; r < h; r += rows, k ^= 1) {
        n = h - r < rows ? h - r : rows;
        if (pending == 2) {  // this chunk buffer's previous send has to land before it's reused
            board_display_wait();
            pending--;
        }
        if (r) memcpy(s_chunk[k], fb + (size_t)r * w, (size_t)n * w * 2);
        board_display_push(x, y + r, w, n, s_chunk[k]);
        pending++;
    }
    while (pending-- > 0) board_display_wait();
    const int64_t took = esp_timer_get_time() - t0;
    if (took > 500) s_send_bps += 0.1f * ((float)w * h * 2 * 1e6f / (float)took - s_send_bps);  // smoothed send rate
    if (board_te_ok() && !calm) {
        // Counting tears for the log. A frame tore if a pass of the refresh showed some of its rows new
        // and some still old. Rows are sent top to bottom at one steady rate and refreshed top to bottom
        // at another, so a pass tore exactly when it was ahead of the send at one end of the window and
        // behind it at the other. Only two passes can: the one under way as the send started, and the
        // next. Earlier ones saw all old rows, later ones all new.
        const int64_t ty0 = (int64_t)y * P / BOARD_LCD_H, ty1 = (int64_t)(y + h) * P / BOARD_LCD_H;
        int64_t tk = te;
        while (tk > t0) tk -= P;
        bool torn = false;
        for (int j = 0; j < 2; j++) {
            const int64_t top = tk + j * P + ty0 - t0, bottom = tk + j * P + ty1 - (t0 + took);
            torn |= (top > 0) != (bottom > 0);
        }
        s_tear_of++;
        s_tear_frames += torn;
    }
}

static void display_task(void* arg) {
    disp_item_t it;
    for (;;) {
        if (xQueueReceive(s_disp_q, &it, portMAX_DELAY) != pdTRUE) continue;
        if (it.kind == DISP_BAND) {
            send_frame(it.x, it.y, it.w, it.h, s_band[it.buf] + it.off, it.calm);
            s_inflight[it.buf]--;
            xSemaphoreGive(s_freed);
        } else if (it.kind == DISP_BRIGHTNESS) {
            board_display_brightness((uint8_t)it.x);
        } else {
            xSemaphoreGive(s_disp_synced);
        }
    }
}

static void display_send(const disp_item_t* it) {
    if (s_disp_q) {
        xQueueSend(s_disp_q, it, portMAX_DELAY);
    } else if (it->kind == DISP_BAND) {  // no panel task (it couldn't be created): send it here and wait
        send_frame(it->x, it->y, it->w, it->h, s_band[it->buf] + it->off, it->calm);
        s_inflight[it->buf]--;
    } else if (it->kind == DISP_BRIGHTNESS) {
        board_display_brightness((uint8_t)it->x);
    }
}

static void display_brightness(int level) {
    const disp_item_t it = {DISP_BRIGHTNESS, level, 0, 0, 0, 0, 0, 0, 0};
    display_send(&it);
}

static void display_sync(void) {  // returns once everything queued so far has gone to the panel
    if (!s_disp_q) return;
    const disp_item_t it = {DISP_SYNC, 0, 0, 0, 0, 0, 0, 0, 0};
    xQueueSend(s_disp_q, &it, portMAX_DELAY);
    xSemaphoreTake(s_disp_synced, portMAX_DELAY);
}

// Switching off after a factory reset (look.c): the screen goes dark, then the power chip cuts the
// power. If it can't (no power chip, or the board is still running a second later), the chip goes
// into deep sleep instead with the screen dark. Either way it stays off until PWR is pressed or
// it's plugged in again.
void power_off_now(void) {
    ESP_LOGI(TAG, "powering off");
    display_brightness(0);
    display_sync();
    vTaskDelay(pdMS_TO_TICKS(150));
    board_display_sleep(true);
    vTaskDelay(pdMS_TO_TICKS(50));
    if (board_power_off()) vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGW(TAG, "still on: sleeping instead");
    esp_deep_sleep_start();
}

static int64_t s_wait_buf_us, s_wait_end_us, s_mid_us;  // (profiling: where a frame waits)
#ifdef PET_PROFILE
// (profiling: frame work time by what he was doing, to compare builds: idle, a blink, an expression change)
enum { CASE_IDLE, CASE_BLINK, CASE_EXPR, CASE_N };
static struct {
    uint32_t n, fit;  // frames, and those done inside 1/60 s
    double us, raster_us, dirty;
} s_case[CASE_N];
#endif
static void buffer_free(int b) {
    const int64_t t0 = esp_timer_get_time();
    while (s_inflight[b] > 0) xSemaphoreTake(s_freed, pdMS_TO_TICKS(50));  // a window landed: was it the last of ours?
    s_wait_buf_us += esp_timer_get_time() - t0;
}

static uint32_t s_frame_no;
static void buffer_push(int buf, int off, int x, int y, int w, int h, bool calm);

// ---------------------------------------------------------- the Wi-Fi setup's QR code

EXT_RAM_BSS_ATTR static uint8_t s_qr_mod[64 * 64];  // the code's modules, 1 = dark (version 10 is 57 x 57)
static int s_qr_n;

static void qr_keep(esp_qrcode_handle_t qr) {
    s_qr_n = esp_qrcode_get_size(qr);
    if (s_qr_n > 64) s_qr_n = 0;
    for (int y = 0; y < s_qr_n; y++)
        for (int x = 0; x < s_qr_n; x++) s_qr_mod[y * 64 + x] = esp_qrcode_get_module(qr, x, y);
}

// The screen while he's being set up: his network's QR code, dark on a white square (any phone
// camera reads that), in the middle of the round glass. No words: the QR is the whole message.
static void show_qr(int buf, const char* text) {
    esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
    cfg.display_func = qr_keep;
    cfg.max_qrcode_version = 10;
    cfg.qrcode_ecc_level = ESP_QRCODE_ECC_MED;
    s_qr_n = 0;
    if (esp_qrcode_generate(&cfg, text) != ESP_OK || !s_qr_n) return;
    const int quiet = 3, cells = s_qr_n + 2 * quiet;
    const int m = 320 / cells;  // pixels per module: 320 px keeps the square's corners inside the circle (466 / sqrt 2 = 329)
    const int side = m * cells, o = (BOARD_LCD_W - side) / 2, q = o + quiet * m;
    uint16_t* fb = s_band[buf];
    for (int y = 0; y < BOARD_LCD_H; y++)
        for (int x = 0; x < BOARD_LCD_W; x++) {
            uint16_t c = 0x0000;
            if (x >= o && x < o + side && y >= o && y < o + side) {
                const int cx = x - q, cy = y - q;
                const bool dark = cx >= 0 && cy >= 0 && cx < s_qr_n * m && cy < s_qr_n * m && s_qr_mod[(cy / m) * 64 + cx / m];
                c = dark ? 0x0000 : 0xFFFF;
                // rounded corners on the white square, radius 16 px
                const int dx = x < o + 16 ? o + 16 - x : x >= o + side - 16 ? x - (o + side - 17) : 0;
                const int dy = y < o + 16 ? o + 16 - y : y >= o + side - 16 ? y - (o + side - 17) : 0;
                if (dx && dy && dx * dx + dy * dy > 16 * 16) c = 0x0000;
            }
            fb[(size_t)y * BOARD_LCD_W + x] = c;
        }
    buffer_push(buf, 0, 0, 0, BOARD_LCD_W, BOARD_LCD_H, false);
}

// Queues one window of frame buffer buf for the panel task. x, y, w, h are panel coordinates.
static void buffer_push(int buf, int off, int x, int y, int w, int h, bool calm) {
    const disp_item_t it = {DISP_BAND, x, y, w, h, buf, s_frame_no, off, calm ? 1 : 0};
    display_send(&it);
}

// ------------------------------------------------------------------ the nap

static double unix_now(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (double)tv.tv_sec + tv.tv_usec * 1e-6;
}

// Napping with motion off, one accelerometer reading looked hard. A few more, a moment apart, tell
// a real shake from a single jolt (power.h, POWER_LOOK_N and POWER_LOOK_MS).
static bool shake_look(const float first[3]) {
    float a[POWER_LOOK_N][3], g[3];
    memcpy(a[0], first, sizeof a[0]);
    int n = 1;
    for (; n < POWER_LOOK_N; n++) {
        vTaskDelay(pdMS_TO_TICKS(POWER_LOOK_MS));
        if (!board_imu_read(a[n], g)) break;
    }
    return power_nap_shaken((const float (*)[3])a, n);
}

// The nap, for when he's asleep on battery and left alone (power.h decides when). The codecs and the
// chip sleep; the screen stays on, very dim, showing the last picture of him asleep (the panel keeps
// its own copy, so nothing needs sending). The chip wakes every NAP_CHECK_MS to feel for being
// picked up (or, with motion off, only a hard shake) and every NAP_BATTERY_MS to check for USB
// power. A touch or BOOT wakes it at once, and so does a running timer about to end, so it can
// ring. Everything stays in memory, so he carries on where he left off; woken by someone, he does
// the sleepy wake-up. Returns whether someone woke him, and how long he napped.
static bool nap(pet_t* pet, bool shake_only, float* napped_s) {
    display_sync();
    for (int b = 0; b < NBUF; b++) buffer_free(b);  // nothing may still be on its way to the panel
    senses_quiet();  // nor a sensor read half done
    board_haptic_set(0.f);
    audio_sleep(true);
    board_imu_low_power(true);
    radio_hold(RADIO_HOLD_NAP, true);  // (light sleep can't keep Bluetooth up)
    pet_senses_t sn;
    pet_get_senses(pet, &sn);
    power_nap_t n;
    power_nap_start(&n, sn.shake < 0.03f);
    ESP_LOGI(TAG, "napping%s", shake_only ? " (motion off: only a hard shake wakes him)" : "");

    const int64_t t0 = esp_timer_get_time();
    int64_t last = t0, batt = t0;
    const char* why = "the timer";
    bool you = false;  // woken by someone (not the timer or USB)
    for (;;) {
        int ms = NAP_CHECK_MS;
        const double end = pet_next_wake(pet);  // (a timer, a focus session, the alarm, a reminder)
        if (end > 0.0) {
            const double left = (end - unix_now()) * 1000.0 - 300.0;  // wake 0.3 s early, ready to ring
            if (left <= 0.0) break;
            if (left < ms) ms = (int)left;
        }
        wallclock_check(30);  // (napping, the clock drifts: kept honest, so an alarm rings on time)
        if (board_light_sleep(ms)) {
            why = "a touch or BOOT";
            you = true;
            break;
        }
        const int64_t now = esp_timer_get_time();
        float a[3], g[3];
        if (board_imu_read(a, g) && (shake_only ? power_nap_hard(a) && shake_look(a)
                                                : power_nap_moved(&n, a, (float)(now - last) / 1e6f))) {
            why = shake_only ? "a hard shake" : "being picked up";
            you = true;
            break;
        }
        last = now;
        int tx, ty;
        if (board_touch_read(&tx, &ty)) {  // in case the touch controller's INT pulse was missed
            why = "a touch";
            you = true;
            break;
        }
        if (now - batt > NAP_BATTERY_MS * 1000LL) {
            batt = now;
            float pct;
            bool usb;
            board_battery_read(&pct, &usb);
            if (usb) {
                why = "USB power";
                break;
            }
        }
        vTaskDelay(1);  // lets the idle task run and feed the watchdog
    }

    board_imu_low_power(false);
    audio_sleep(false);
    radio_hold(RADIO_HOLD_NAP, false);
    wallclock_check(0);  // (the time, put right before he shows it)
    pet_redraw(pet);
    if (you) pet_play_wakeup(pet);
    *napped_s = (float)((double)(esp_timer_get_time() - t0) / 1e6);
    ESP_LOGI(TAG, "napped %.0f s, woken by %s", (double)*napped_s, why);
    return you;
}

// ------------------------------------------------------------- pet task (core 1)

static void pet_task(void* arg) {
    pet_t* pet = pet_create(BOARD_LCD_W, BOARD_LCD_H, esp_random());
    assert(pet);
    pet_set_screen_turn(pet, BOARD_ROTATION);  // drawn ready-turned for the case
#if HEX_CLASSIC_BOOT
    pet_set_boot_style(pet, 1);  // built with -DHEX_CLASSIC_BOOT=1: the older first-boot animation
#endif
#if HEX_NO_AUDIO
    pet_set_silent(pet, 1);  // no-audio build: no sounds (and "be quiet" has nothing to quiet)
#endif
    look_power_on(pet);  // first boot: the eye reveal picks its eyes; later: the little Saturn, wearing them
    pack_boot(pet);        // the owner's own animations (pack.h), from their flash partition
    wallclock_start(pet);  // the time, the clock format, a timer it was running; clock syncs over USB
    wifi_time_start();     // ...and over Wi-Fi, once a network's been set up
    radio_start(pet_friend_id(pet));  // Bluetooth: Macs nearby with Hex open find him, and they play
    audio_play(pet);
    voice_init();          // voice commands: double-tap and hold the screen, and talk
    charge_start();        // logs the last battery report; charge.h has the overnight charging
    s_pet = pet;
    s_pet_task = xTaskGetCurrentTaskHandle();

    for (int i = 0; i < 2; i++) {
        s_chunk[i] = heap_caps_malloc(CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        assert(s_chunk[i]);
    }
    for (int i = 0; i < NBUF; i++) {
        s_band[i] = heap_caps_malloc(BOARD_LCD_W * BOARD_LCD_H * 2, MALLOC_CAP_SPIRAM);
        assert(s_band[i]);
    }
    for (int i = 0; i < 2; i++) {
        s_scratch[i] = pet_scratch_create();
        assert(s_scratch[i]);
    }
    s_jobs = xQueueCreate(BOARD_LCD_H / BAND_ROWS + 2, sizeof(band_job_t));
    assert(s_jobs);
    xTaskCreatePinnedToCore(helper_task, "render0", 8192, NULL, 5, &s_helper_task, 0);
    // The panel task runs at priority 7 on core 0, above the render helper (5), so a send is never
    // held up by drawing. Its queue holds up to twelve windows per frame buffer, plus one spare.
    s_disp_q = xQueueCreate(13 * NBUF, sizeof(disp_item_t));
    s_disp_synced = xSemaphoreCreateBinary();
    s_freed = xSemaphoreCreateCounting(64, 0);
    if (!s_disp_q || !s_disp_synced || !s_freed ||
        xTaskCreatePinnedToCore(display_task, "panel", 3072, NULL, 7, NULL, 0) != pdPASS) {
        s_disp_q = NULL;  // no panel task: display_send() then sends each window itself
    }
#ifdef PET_PROFILE
    pet_profile_clock(esp_cpu_get_cycle_count);
#endif
    int pair = 0;

    int64_t period = 1000000 / POWER_FPS;
    int brightness = POWER_BRIGHTNESS;
    float fade = 0.f;  // brightness steps owed: it eases 240 steps a second, whatever the frame rate
    power_reset();
    int64_t last = esp_timer_get_time(), stat_start = last, deadline = last;
    int64_t t_update = 0, t_raster = 0, t_frame = 0;
    double dirty = 0;
    int frames = 0;

    for (;;) {
        const int64_t start = esp_timer_get_time();
        const float dt = (float)(start - last) / 1e6f;
        last = start;

        wallclock_update(pet);
        radio_update(pet, link_cable_friend());  // (a friend over Bluetooth: its messages, and that it's near)
        senses_update(pet, dt);
#ifdef PET_BENCH
        {  // (benchmark: a new expression every 5 s, from a fixed list, after the boot's settled)
            static const pet_expr_t kBench[] = {PET_EXPR_HAPPY, PET_EXPR_NEUTRAL, PET_EXPR_SURPRISED, PET_EXPR_NEUTRAL,
                                                PET_EXPR_SAD, PET_EXPR_NEUTRAL, PET_EXPR_CURIOUS, PET_EXPR_NEUTRAL,
                                                PET_EXPR_ANGRY, PET_EXPR_NEUTRAL, PET_EXPR_EXCITED, PET_EXPR_NEUTRAL};
            static int64_t next_at = 20000000;
            static int k;
            if (start >= next_at) {
                pet_set_expression(pet, kBench[k], 3.f);
                k = (k + 1) % (int)(sizeof(kBench) / sizeof(kBench[0]));
                next_at = start + 5000000;
            }
        }
#endif
        pet_update(pet, dt);
        board_haptic_set(pet_haptic(pet));  // taps, purrs, shivers, if a motor is fitted
        if (pet_memory_should_save(pet)) store_save_memory(pet);  // every few minutes at most, and after big moments
        const int64_t updated = esp_timer_get_time();

        pet_state_t st;
        pet_senses_t sn;
        pet_get_state(pet, &st);
        pet_get_senses(pet, &sn);
        {  // log when he falls asleep and what woke him, to tell a real reason from a stray one
            static int was_asleep = -1;
            if (st.asleep != was_asleep) {
                if (was_asleep >= 0) {
                    if (st.asleep) ESP_LOGI(TAG, "fell asleep");
                    else ESP_LOGI(TAG, "woke up: %s", pet_wake_reason(pet));
                }
                was_asleep = st.asleep;
            }
        }
        {  // voice commands: he listens while the screen is double-tapped and held (press-to-talk)
            static int held;
            if (st.listen_held && !held) voice_begin();
            if (!st.listen_held && held) voice_end();
            held = st.listen_held;
            const char* words;
            if (voice_take(&words)) pet_heard(pet, words);  // understood: a nod, then he does it; otherwise a puzzled look
        }
        // Power (power.h): the frame rate, the brightness, and whether to doze off or nap
        power_plan_t plan;
        if (senses_take_shake()) power_shaken();  // motion was off: a hard shake counts as a touch
        power_step(&st, &sn, pet_screen_motion(pet), board_button_pressed(), dt, &plan);
        charge_step(pet, &st, dt, plan.fps);  // how he charges on USB, or the tally on battery
        senses_set_motion(plan.motion);
        if (plan.doze) pet_event(pet, PET_EVENT_SLEEP, 1.f);
        if (plan.brightness != brightness) {
            fade += 240.f * dt;
            const int step = (int)fade, gap = plan.brightness - brightness;
            if (step > 0) {
                fade -= (float)step;
                brightness += gap > 0 ? (gap > step ? step : gap) : (-gap > step ? -step : gap);
                display_brightness(brightness);
            }
        } else {
            fade = 0.f;
        }
        if (plan.nap && brightness == plan.brightness) {  // the screen has faded to dim: nap now
            float napped;
            const bool you = nap(pet, !plan.motion, &napped);
            charge_napped(napped);
            power_after_nap(you, napped);  // woken by someone: motion is back on from the next frame
            last = deadline = stat_start = esp_timer_get_time();
            frames = 0;
            t_update = t_raster = t_frame = s_helper_us = 0;
            dirty = 0;
            continue;
        }
        period = 1000000 / plan.fps;
        t_update += updated - start;

        s_mid_us += esp_timer_get_time() - updated;
#ifdef PET_PROFILE
        const int64_t case_raster0 = t_raster;
        const double case_dirty0 = dirty;
#endif
        int rects[4 * 12], calm[12];  // (up to twelve windows: its eyes', the battery liquid's surface band, its bubbles)
        const int nrect = pet_take_dirty_rects(pet, rects, calm, 12);
        bool dirty_now = nrect > 0;
        {  // Wi-Fi setup: the QR code replaces his face until setup ends, then he's redrawn whole
            static bool qr_up;
            const bool showing = wifi_setup_state() == WIFI_SETUP_SHOWING;
            if (showing && !qr_up) {
                const int buf = pair;
                pair = (pair + 1) % NBUF;
                buffer_free(buf);
                s_inflight[buf] = 1;
                show_qr(buf, wifi_setup_qr());
                qr_up = true;
            } else if (!showing && qr_up) {
                qr_up = false;
                pet_redraw(pet);
            }
            if (qr_up) dirty_now = false;
            if (wifi_setup_result() < 0) pet_set_expression(pet, PET_EXPR_SAD, 2.5f);  // (couldn't join)
            int wk, wd;
            float wt;
            if (wifi_weather_take(&wk, &wt, &wd)) pet_set_weather(pet, (pet_weather_t)wk, wt, wd);
        }
        if (dirty_now) {
            const int buf = pair;
            pair = (pair + 1) % NBUF;
            buffer_free(buf);  // wait until its last frame has gone out
            s_inflight[buf] = nrect;
            // The frame's groundwork first, if it has any (the classic boot's slime), split across both
            // cores: every part is queued, this core works through the queue too, and both have
            // finished before any drawing starts.
            const int nprep = pet_prepare_count(pet);
            if (nprep > 0) {
                for (int i = 0; i < nprep; i++) {
                    const band_job_t pj = {0, 0, 0, 0, NULL, false, i};
                    xQueueSend(s_jobs, &pj, portMAX_DELAY);
                }
                band_job_t j;
                while (xQueueReceive(s_jobs, &j, 0) == pdTRUE) pet_prepare(pet, j.prep);
                const band_job_t end = {0, 0, 0, 0, NULL, true, -1};
                xQueueSend(s_jobs, &end, portMAX_DELAY);
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // the helper has finished its share
            }
            // Every window's bands, two at a time, one per core: core 0 draws the lower band of each pair
            // while this core draws the upper one. Only once all of them are drawn is anything sent, in
            // order, so the panel never gets a half-drawn frame.
            int win[12][5];  // x, y, w, h, and where its pixels start in the frame buffer
            int off = 0;
            bool sent = false;
            const int64_t r0 = esp_timer_get_time();
            for (int ri = 0; ri < nrect; ri++) {
                const int x = rects[4 * ri], y = rects[4 * ri + 1], w = rects[4 * ri + 2], h = rects[4 * ri + 3];
                // the panel wants even-aligned windows
                const int x0 = x & ~1, y0 = y & ~1;
                int x1 = (x + w + 1) & ~1, y1 = (y + h + 1) & ~1;
                if (x1 > BOARD_LCD_W) x1 = BOARD_LCD_W;
                if (y1 > BOARD_LCD_H) y1 = BOARD_LCD_H;
                const int bw = x1 - x0;
                dirty += (double)bw * (y1 - y0) / (BOARD_LCD_W * BOARD_LCD_H);
                uint16_t* fb = s_band[buf] + off;
                for (int by = y0; by < y1; by += 2 * BAND_ROWS) {
                    const band_job_t a = {x0, by, bw, (y1 - by) < BAND_ROWS ? (y1 - by) : BAND_ROWS,
                                          fb + (size_t)(by - y0) * bw, false, -1};
                    const int by2 = by + BAND_ROWS;
                    if (by2 < y1) {
                        const band_job_t b = {x0, by2, bw, (y1 - by2) < BAND_ROWS ? (y1 - by2) : BAND_ROWS,
                                              fb + (size_t)(by2 - y0) * bw, false, -1};
                        xQueueSend(s_jobs, &b, portMAX_DELAY);
                        sent = true;
                    }
                    render_band(1, &a);
                    // Core 0 has less time to give (it also runs the panel task, the sensor reads and the
                    // interrupts), so if it hasn't picked up the earlier lower bands yet, this core draws
                    // them itself and leaves it only the newest.
                    band_job_t j;
                    while (uxQueueMessagesWaiting(s_jobs) > 1 && xQueueReceive(s_jobs, &j, 0) == pdTRUE) render_band(1, &j);
                }
                win[ri][0] = x0, win[ri][1] = y0, win[ri][2] = bw, win[ri][3] = y1 - y0, win[ri][4] = off;
                off += bw * (y1 - y0);
            }
            if (sent) {  // whatever the helper hasn't started, this core draws; then wait for the helper to finish
                band_job_t j;
                while (xQueueReceive(s_jobs, &j, 0) == pdTRUE) render_band(1, &j);
                t_raster += esp_timer_get_time() - r0;
                const band_job_t end = {0, 0, 0, 0, NULL, true, -1};
                const int64_t w0 = esp_timer_get_time();
                xQueueSend(s_jobs, &end, portMAX_DELAY);
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                s_wait_end_us += esp_timer_get_time() - w0;
            } else {
                t_raster += esp_timer_get_time() - r0;
            }
            for (int ri = 0; ri < nrect; ri++)  // over to the panel task, which sends them behind the refresh
                buffer_push(buf, win[ri][4], win[ri][0], win[ri][1], win[ri][2], win[ri][3], calm[ri] != 0);
        }

        const int64_t end = esp_timer_get_time();
        t_frame += end - start;
        frames++;
#ifdef PET_PROFILE
        {
            static int last_expr = -1;
            static int64_t expr_at;
            if (st.expression != last_expr) last_expr = st.expression, expr_at = end;
            const int c = end - expr_at < 700000 ? CASE_EXPR : st.blink > 0.01f ? CASE_BLINK : CASE_IDLE;
            if (dirty_now && !st.asleep) {
                s_case[c].n++;
                s_case[c].fit += end - start <= 16667;
                s_case[c].us += (double)(end - start);
                s_case[c].raster_us += (double)(t_raster - case_raster0);
                s_case[c].dirty += dirty - case_dirty0;
            }
        }
#endif
#ifdef PET_PROFILE
        if (end - stat_start > 1000000) {  // (profiling: every second, to tell quick goings-on apart)
#else
        if (end - stat_start > 3000000) {
#endif
            const double n = frames;
            ESP_LOGI(TAG,
                     "%.1f fps | update %.2f ms, raster %.2f + %.2f ms (core 1 + core 0), frame %.2f ms | dirty %.0f%% | "
                     "torn %u of %u | free int %u KB (lowest %u), psram %u KB | scratch %u + %u KB",
                     n * 1e6 / (double)(end - stat_start), t_update / n / 1000.0, t_raster / n / 1000.0,
                     s_helper_us / n / 1000.0, t_frame / n / 1000.0, dirty / n * 100.0, (unsigned)s_tear_frames,
                     (unsigned)s_tear_of,
                     (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                     (unsigned)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024),
                     (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
                     (unsigned)(pet_scratch_bytes(s_scratch[1]) / 1024), (unsigned)(pet_scratch_bytes(s_scratch[0]) / 1024));
#ifdef PET_PROFILE
            {
                static char prof[400];
                extern uint32_t g_senses_us[3];
                if (pet_profile_take(pet, s_scratch, 2, prof, sizeof(prof)) > 0)
                    ESP_LOGI(TAG, "%u frames, %s | senses us/frame: touch %u imu %u rest %u | waits us/frame: buffers %u, core 0 %u, between %u",
                             (unsigned)frames, prof, (unsigned)(g_senses_us[0] / frames), (unsigned)(g_senses_us[1] / frames),
                             (unsigned)(g_senses_us[2] / frames), (unsigned)(s_wait_buf_us / frames),
                             (unsigned)(s_wait_end_us / frames), (unsigned)(s_mid_us / frames));
                static uint32_t n_logs;
                if (++n_logs % 10 == 0) {  // (every ten seconds, the totals so far)
                    static const char* kCase[CASE_N] = {"idle", "blink", "expression change"};
                    for (int c = 0; c < CASE_N; c++)
                        if (s_case[c].n)
                            ESP_LOGI(TAG, "case %s: %u frames, work %.2f ms (%.1f fps), raster %.2f ms, dirty %.1f%%, %.0f%% inside 1/60 s",
                                     kCase[c], (unsigned)s_case[c].n, s_case[c].us / s_case[c].n / 1000.0,
                                     1e6 * s_case[c].n / s_case[c].us, s_case[c].raster_us / s_case[c].n / 1000.0,
                                     s_case[c].dirty / s_case[c].n * 100.0, 100.0 * s_case[c].fit / s_case[c].n);
                }
                s_wait_buf_us = s_wait_end_us = s_mid_us = 0;
                g_senses_us[0] = g_senses_us[1] = g_senses_us[2] = 0;
            }
#endif
            s_tear_frames = s_tear_of = 0;
            stat_start = end;
            frames = 0;
            t_update = t_raster = t_frame = s_helper_us = 0;
            dirty = 0;
        }

        s_frame_no++;
        // Pace to an absolute deadline, so frames average exactly the target rate even when some run long
        deadline += period;
        const int64_t spare = deadline - esp_timer_get_time();
        if (spare >= 1000) {
            vTaskDelay(pdMS_TO_TICKS(spare / 1000));
        } else {
            vTaskDelay(1);  // let the idle task run and feed the watchdog
            if (spare < -period) deadline = esp_timer_get_time();  // fell behind: don't try to catch up
        }
    }
}

// Start-up: the hardware is brought up here, then everything else happens in pet_task on core 1.
// Only the I2C bus and the display are required; any other part that's missing is logged and
// he does without it.
void app_main(void) {
    i2c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(board_i2c_init(&bus));
    ESP_ERROR_CHECK(board_display_init());
    board_te_init();
    wallclock_init(bus);  // RTC chip and time zone
    board_display_brightness(POWER_BRIGHTNESS);
#if CONFIG_PM_ENABLE
    // Full speed while it draws, 80 MHz between frames (the I2S and SPI drivers hold the clock up while they need it)
    const esp_pm_config_t pm = {.max_freq_mhz = 240, .min_freq_mhz = 80, .light_sleep_enable = false};
    if (esp_pm_configure(&pm) != ESP_OK) ESP_LOGW(TAG, "no power management: running at 240 MHz");
#endif
    if (board_touch_init(bus) != ESP_OK) ESP_LOGW(TAG, "touch controller not found");
    if (board_imu_init(bus) != ESP_OK) ESP_LOGW(TAG, "IMU not found");
    if (audio_init(bus) != ESP_OK) ESP_LOGW(TAG, "no microphones or speaker");
    if (board_pmu_init(bus) != ESP_OK) ESP_LOGW(TAG, "AXP2101 power chip not found: no battery level");
    board_button_init();
    senses_init();
    if (!board_haptic_init()) ESP_LOGI(TAG, "no haptics fitted");
#define HELP_TRIPLE "triple = the weather, "
    ESP_LOGI(TAG, "Hex is up. Touch: tap = poke, double tap = giggle, double tap + hold = talk (a voice command), rub = pet, hold = battery, swipe = flick / "
                  "down = sleep / up = perk up, circles = dizzy. BOOT: click = timer / clock / battery, double = new eyes, "
                  HELP_TRIPLE "hold = next look, 6 s = factory reset");
    xTaskCreatePinnedToCore(pet_task, "pet", 16384, NULL, 5, NULL, 1);
}

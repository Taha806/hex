// Gathering the senses each frame (see senses.h). Touch and the IMU are read on core 0 in the
// background, everything else here on the pet task. The BOOT button's gestures and the Wi-Fi
// setup gesture are also sorted out here, before the engine sees the button.
#include "senses.h"

#include "look.h"
#include "store.h"

#include <string.h>

#include "audio.h"
#include "board.h"
#include "power.h"
#include "wifi_time.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char* TAG = "senses";

static float s_t, s_temp_t, s_log_t, s_celsius, s_raw_c, s_chip_c, s_rh;
static bool s_has_temp, s_ext, s_ext_pending;
static int s_preset;
static float s_batt_t = 100.f, s_batt_pct = -1.f;
static bool s_batt_usb = true;
static int s_muted = -1;
static bool s_motion = true, s_shaken;
static power_shake_t s_shake;

void senses_set_motion(bool on) {
    if (on == s_motion) return;
    s_motion = on;
    s_shake = (power_shake_t){0};
    ESP_LOGI(TAG, "%s", on ? "motion on" : "motion off (left alone): only a touch, BOOT or a hard shake");
}

bool senses_take_shake(void) {
    const bool was = s_shaken;
    s_shaken = false;
    return was;
}

// Touch and the IMU are I2C reads (~1 ms a frame, mostly waiting on the bus), so a little task on
// core 0 does them while the frame is drawn, and each frame takes the previous reads (a frame old,
// which nobody can feel). s_reading is held for the length of a read, so the nap can wait one out.
typedef struct {
    bool touch, imu;
    int x, y;
    float a[3], g[3];
} raw_in_t;
static raw_in_t s_in;
static portMUX_TYPE s_in_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_read_task;
static SemaphoreHandle_t s_reading;

static void read_task(void* arg) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(s_reading, portMAX_DELAY);
        raw_in_t r = {0};
        r.touch = board_touch_read(&r.x, &r.y);
        r.imu = board_imu_read(r.a, r.g);
        xSemaphoreGive(s_reading);
        taskENTER_CRITICAL(&s_in_mux);
        s_in = r;
        taskEXIT_CRITICAL(&s_in_mux);
    }
}

void senses_quiet(void) {  // waits until no read is half done (before a nap)
    if (!s_reading) return;
    xSemaphoreTake(s_reading, portMAX_DELAY);
    xSemaphoreGive(s_reading);
}

void senses_init(void) {
    s_reading = xSemaphoreCreateMutex();
    if (!s_reading || xTaskCreatePinnedToCore(read_task, "senses", 3072, NULL, 6, &s_read_task, 0) != pdPASS)
        s_read_task = NULL;
    s_ext = board_ext_temp_init();
    if (!s_ext) ESP_LOGI(TAG, "no external temperature sensor: using the IMU's (less accurate)");
}

// The setting groups that make up a look (the rest is motion, personality and sense tuning)
static bool is_look_group(const char* g) {
    return !strcmp(g, "Layout") || !strcmp(g, "Shape") || !strcmp(g, "Color") || !strcmp(g, "Pupil") ||
           !strcmp(g, "Shine");
}

// The BOOT button. The engine tells the presses apart (pet_feed_button) and acts on clicks itself:
//   click: shows the time left on a timer, then the clock in his eyes, then the battery bar, one
//     per click (a click also silences a ringing timer)
//   triple press: mute / unmute (flipped below, and saved in senses_update)
//   double click: brand-new random eyes (look_roll), with the split, and saved
//   hold ~1 s: the next built-in look, with the split, and saved
//   keep holding 6 s: factory reset (the eyes shrink and tremble as a countdown)
// BOOT held with a finger on the screen for half a second starts Wi-Fi setup (wifi_time.h). That
// press belongs to the firmware, not him: he gets none of it (no click, hold or reset countdown),
// nor the touch. While the QR code is up, pressing BOOT cancels setup.
static bool s_ours;   // the press under way is the firmware's: none of it reaches him until it's let go
static float s_combo;  // seconds BOOT and a finger have both been down

// Returns true while the button (and touch) belong to the Wi-Fi gesture rather than to him.
static bool wifi_gesture(pet_t* pet, bool touch, float dt) {
    const bool boot = board_button_pressed();
    if (s_ours) {
        if (!boot) s_ours = false;
        return true;
    }
    if (boot && wifi_setup_state() == WIFI_SETUP_SHOWING) {
        wifi_setup_cancel();
        pet_button_cancel(pet);
        s_ours = true;
        return true;
    }
    s_combo = boot && touch ? s_combo + dt : 0.f;
    if (s_combo >= 0.5f) {
        s_combo = 0.f;
        pet_button_cancel(pet);
        pet_feed_touch(pet, 0, 0.f, 0.f);
        wifi_setup_begin();
        s_ours = true;
        return true;
    }
    return false;
}

static void button_update(pet_t* pet) {
    // The button only counts once it's been seen released since start-up. BOOT is also the pin held
    // down to enter flashing mode, and a press it starts up with mustn't count towards the 6 s
    // factory reset.
    static bool s_armed;
    const bool raw = board_button_pressed();
    if (!raw) s_armed = true;
    const pet_button_t g = pet_feed_button(pet, s_armed && raw);
    if (g == PET_BUTTON_LONG) {
        look_factory_reset(pet);
        return;
    }
    if (g == PET_BUTTON_DOUBLE) {
        look_roll(pet);
        return;
    }
    if (g == PET_BUTTON_TRIPLE) {
#if !HEX_NO_AUDIO
        // Flip mute; senses_update() notices the change below and saves it
        pet_state_t st;
        pet_get_state(pet, &st);
        pet_set_muted(pet, !st.muted, 1);
#endif
        return;
    }
    if (g != PET_BUTTON_HOLD) return;
    // Hold: the next built-in look. Only the look's own settings change; everything else he keeps.
    const int n = pet_param_count();
    float v[128], look[128];
    if (n > 128) return;
    for (int i = 0; i < n; i++) v[i] = pet_param_get(pet, i);  // keeps his motion, 3D, personality and sense tuning
    s_preset = (s_preset + 1) % pet_preset_count();
    pet_preset_values(s_preset, look);
    for (int i = 0; i < n; i++)
        if (is_look_group(pet_param_info(i)->group)) v[i] = look[i];
    ESP_LOGI(TAG, "look: %s", pet_preset_name(s_preset));
    pet_play_reveal(pet, v, 1.f);
    store_save_look(pet);  // he keeps these eyes through power-offs
}

#ifdef PET_PROFILE
uint32_t g_senses_us[3];  // time spent on touch, the IMU and the rest (main.c logs these)
#define SENSE_T(i, t0) (g_senses_us[i] += (uint32_t)(esp_timer_get_time() - (t0)))
#else
#define SENSE_T(i, t0) ((void)(t0))
#endif

void senses_update(pet_t* pet, float dt) {
    s_t += dt;
    int64_t t0 = esp_timer_get_time();

    raw_in_t in;
    if (s_read_task) {  // take the last reads, then start the next ones (they run alongside this frame)
        taskENTER_CRITICAL(&s_in_mux);
        in = s_in;
        taskEXIT_CRITICAL(&s_in_mux);
        xTaskNotifyGive(s_read_task);
    } else {
        in.touch = board_touch_read(&in.x, &in.y);
        in.imu = board_imu_read(in.a, in.g);
    }

    const bool ours = wifi_gesture(pet, in.touch, dt);

    // touch, in face units (-1..1, +y up)
    const int x = in.x, y = in.y;
    if (ours) {
        // part of the Wi-Fi gesture: he doesn't feel it
    } else if (in.touch) {
        const float h = BOARD_LCD_W * 0.5f;
        pet_feed_touch(pet, 1, (x - h) / h, -(y - h) / h);
    } else {
        pet_feed_touch(pet, 0, 0.f, 0.f);
    }
    SENSE_T(0, t0);
    t0 = esp_timer_get_time();

    // accelerometer (g) and gyro (deg/s), in screen axes (upright, as the case holds it)
    const float* a = in.a;
    const float* g = in.g;
    if (in.imu) {
        float ax, ay, gx, gy;
        orient_vector(BOARD_ROTATION, IMU_SCREEN_X(a), IMU_SCREEN_Y(a), &ax, &ay);
        orient_vector(BOARD_ROTATION, IMU_SCREEN_X(g), IMU_SCREEN_Y(g), &gx, &gy);
        if (!s_motion && power_shake_step(&s_shake, a, g, dt)) {  // motion off: only a hard shake gets through
            s_shaken = true;
            senses_set_motion(true);
        }
        if (s_motion) pet_feed_motion(pet, ax, ay, IMU_SCREEN_Z(a), gx, gy, IMU_SCREEN_Z(g));
    }
    SENSE_T(1, t0);
    t0 = esp_timer_get_time();

    // microphones
    if (audio_ok()) {
        static float lv[64], on[64];  // a level and an onset for every 10 ms since the last frame (he finds the beat in these)
        const int n = audio_take_blocks(lv, on, 64);
        if (n > 0) pet_feed_sound_levels(pet, lv, on, n, 0.01f);
        static uint32_t s_dir_seen;
        float dx, ds;
        uint32_t seq;
        if (audio_direction(&dx, &ds, &seq) && seq != s_dir_seen) {  // and which side the sound came from, when there's a new reading
            s_dir_seen = seq;
            pet_feed_sound_direction(pet, dx, ds);
        }
    }

    // Temperature changes slowly: sample every 3 s and correct for self-heating (senses.h). The SHT4x
    // is asked to measure, and the result is fetched a frame or so later.
    s_temp_t += dt;
    if (s_ext_pending && s_temp_t > 0.012f) {  // SHT4x conversion takes ~9 ms
        s_ext_pending = false;
        if (board_ext_temp_fetch(&s_raw_c, &s_rh) && board_chip_temp(&s_chip_c)) {
            s_celsius = s_raw_c - TEMP_EXT_K * (s_chip_c - s_raw_c) + TEMP_EXT_OFFSET;
            s_has_temp = true;
        }
    }
    if (s_temp_t > 3.f) {
        s_temp_t = 0.f;
        if (s_ext) {
            board_ext_temp_start();
            s_ext_pending = true;
        } else if (board_imu_temp(&s_raw_c) && board_chip_temp(&s_chip_c)) {
            s_celsius = s_raw_c - TEMP_IMU_K * (s_chip_c - s_raw_c) + TEMP_IMU_OFFSET;
            s_has_temp = true;
        }
    }
    if (s_has_temp) pet_feed_temperature(pet, s_celsius);

    // battery (AXP2101): the level changes slowly, so it's read every 2 s
    s_batt_t += dt;
    if (s_batt_t > 2.f) {
        s_batt_t = 0.f;
        board_battery_read(&s_batt_pct, &s_batt_usb);
    }
    pet_feed_battery(pet, s_batt_pct, s_batt_usb);
    // A short press of PWR shows the battery (pressed again, it's put away). The power chip is
    // asked ten times a second.
    static float s_pwr_t;
    s_pwr_t += dt;
    if (s_pwr_t > 0.1f) {
        s_pwr_t = 0.f;
        if (board_power_key()) pet_event(pet, PET_EVENT_BATTERY, 1.f);
    }

    if (!ours) button_update(pet);
    SENSE_T(2, t0);

#if !HEX_NO_AUDIO  // a no-audio build is always silent, so it leaves the saved setting alone for a normal build
    // Muted (triple-press BOOT, the "be quiet" voice command, or "mute 1" on the console) is kept
    // through power-offs
    pet_state_t st;
    pet_get_state(pet, &st);
    if (s_muted < 0) {  // first frame: restore the saved setting
        s_muted = store_get_muted();
        pet_set_muted(pet, s_muted, 0);
        audio_set_muted(s_muted);
    } else if (st.muted != s_muted) {
        s_muted = st.muted;
        store_set_muted(s_muted);
        audio_set_muted(s_muted);
        ESP_LOGI(TAG, "%s", s_muted ? "muted" : "unmuted");
    }
#endif

    if (s_t - s_log_t > 3.f) {  // every 3 s, for tuning thresholds and checking the IMU axis mapping (senses.h)
        s_log_t = s_t;
        pet_senses_t s;
        pet_get_senses(pet, &s);
        ESP_LOGI(TAG, "sound %.0f dB (room %.0f) | gravity %+.2f %+.2f %+.2f g | shake %.2f", s.sound_db, s.room_db,
                 s.gravity[0], s.gravity[1], s.gravity[2], s.shake);
        ESP_LOGI(TAG, "temp %.1f C (sensor %.1f C via %s, chip %.1f C%s)", s_celsius, s_raw_c, s_ext ? "SHT4x" : "IMU",
                 s_chip_c, s_ext ? "" : ", add an SHT4x for accuracy");
        ESP_LOGI(TAG, "battery %s | USB %s", s_batt_pct < 0.f ? "none" : "ok", s_batt_usb ? "in" : "out");
        if (s_batt_pct >= 0.f) ESP_LOGI(TAG, "battery %.0f%%", s_batt_pct);
    }
}

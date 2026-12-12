// Voice commands on the board (see voice.h). Two tasks: voice_task loads the model at start-up and
// then deletes itself, and listen_task sleeps until voice_begin() wakes it, then pulls audio from a
// stream buffer (filled by the mic task through voice_feed) and runs the model on it until it hears
// a phrase or the finger comes up.
#include <math.h>
#include "voice.h"

#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "model_path.h"

static const char* TAG = "voice";

// The phrases, from voice_phrases.h (written by scripts/voice_phrases.py). Each comes with its
// sounds already spelled out, because the model's own spelling of typed phrases gets some words
// wrong. The model only knows fixed phrases, so every timer length is its own phrase.
#include "voice_phrases.h"
static const voice_phrase_t* const s_phrases = kVoicePhrases;
static const int s_n = (int)(sizeof(kVoicePhrases) / sizeof(kVoicePhrases[0]));

static const esp_mn_iface_t* s_mn;
static model_iface_data_t* s_md;
static int s_chunk;  // samples the model takes at a time (512, so 32 ms at 16 kHz)
static volatile bool s_ready, s_on, s_released;
static volatile int64_t s_released_at;
static StreamBufferHandle_t s_sb;
static TaskHandle_t s_task;
static int16_t* s_buf;
static void listen_task(void* arg);
static volatile int s_result = -2;  // -2 nothing new, -1 over and heard nothing, >= 0 a phrase

// After the finger comes up it keeps going this long (1.2 s) to make out the last words. Shorter
// answers quicker but cuts off people who let go while still talking.
#define TAIL_US 1200000

bool voice_ready(void) { return s_ready; }
bool voice_wants_audio(void) { return s_on; }

// The mics go to the recogniser levelled, as Espressif's own front end does: the hum and rumble filtered off,
// then an automatic gain that brings a soft or far-off voice up to a steady level (and a loud close one
// down, never clipped). Without it a quiet voice reaches the model a few percent of full scale and is missed.
static float s_hp_x, s_hp_y, s_env, s_gain = 4.f;
static int s_peak_in, s_clipped, s_fed;
static float s_gain_sum;
#define AGC_TARGET 9000.f  // (the speech peaks it aims for, of 32767)
#define AGC_MAX 24.f       // (+28 dB at most: more just lifts the room's hiss)
void voice_feed(const int16_t* samples, int n) {
    if (!s_on || !s_sb) return;
    static int16_t out[512];
    if (n > 512) n = 512;
    for (int i = 0; i < n; i++) {
        const int a = samples[i] < 0 ? -samples[i] : samples[i];
        if (a > s_peak_in) s_peak_in = a;
        if (a >= 32000) s_clipped++;
        // ~70 Hz high-pass: hum, desk knocks, the DC the codec leaves
        const float x = (float)samples[i];
        s_hp_y = 0.973f * (s_hp_y + x - s_hp_x);
        s_hp_x = x;
        // envelope: quick to rise (a word starts), slow to fall (between words it doesn't pump up the hiss)
        const float ax = fabsf(s_hp_y);
        s_env += (ax - s_env) * (ax > s_env ? 0.02f : 0.0004f);
        // gain toward the target, never above AGC_MAX, and only for something louder than the room's hiss
        const float want = s_env > 60.f ? fminf(AGC_TARGET / (s_env * 2.2f), AGC_MAX) : s_gain;
        s_gain += (want - s_gain) * (want < s_gain ? 0.01f : 0.0005f);  // (down fast, up slowly)
        float y = s_hp_y * s_gain;
        if (y > 30000.f || y < -30000.f) y = 30000.f * tanhf(y / 30000.f);  // (a soft limit: never a hard clip)
        out[i] = (int16_t)y;
        s_gain_sum += s_gain;
    }
    s_fed += n;
    xStreamBufferSend(s_sb, out, (size_t)n * sizeof(int16_t), 0);  // if it's full the model is behind: drop them
}

void voice_begin(void) {
    if (!s_ready) {
        ESP_LOGW(TAG, "not loaded yet");
        return;
    }
    xStreamBufferReset(s_sb);
    s_peak_in = s_clipped = s_fed = 0;
    s_gain_sum = 0.f;
    s_result = -2;
    s_released = false;
    s_on = true;
    xTaskNotifyGive(s_task);
}

void voice_end(void) {
    if (!s_ready) {
        s_result = -1;  // it was never listening, so "heard nothing" (he looks puzzled)
        return;
    }
    s_released_at = esp_timer_get_time();
    s_released = true;
}

bool voice_take(const char** words) {
    const int r = s_result;
    if (r == -2) return false;
    s_result = -2;
    *words = r >= 0 && r < s_n ? s_phrases[r].means : "";
    return true;
}

// The idle tasks' watchdog checks, by core (bit 0 = core 0), switched off while the cores are flat out (loading
// the model, making out words) and back on after. (Taking an idle task off the watchdog by hand leaves the
// idle hook still feeding it, and that logs an error on every pass.)
static void idle_watch(uint32_t cores) {
    const esp_task_wdt_config_t cfg = {.timeout_ms = CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000, .idle_core_mask = cores,
                                       .trigger_panic = false};
    esp_task_wdt_reconfigure(&cfg);
}

static void finish(int result) {
    s_on = false;
    s_result = result;
}

static void voice_task(void* arg) {
    // load the model and its phrases, with even small allocations put in PSRAM meanwhile (the model's
    // many little ones would otherwise eat the internal RAM that Wi-Fi and the drawing need). It keeps
    // core 0 busy for several seconds, so its idle task is let off the watchdog till it's done.
    idle_watch(2);
    heap_caps_malloc_extmem_enable(0);
    srmodel_list_t* models = esp_srmodel_init("model");
    char* name = models ? esp_srmodel_filter(models, ESP_MN_PREFIX, ESP_MN_ENGLISH) : NULL;
    if (!name) {
        ESP_LOGE(TAG, "no English command model in the \"model\" partition");
        heap_caps_malloc_extmem_enable(CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);
        idle_watch(3);
        vTaskDelete(NULL);
        return;
    }
    s_mn = esp_mn_handle_from_name(name);
    s_md = s_mn ? s_mn->create(name, 6000) : NULL;  // 6000 ms without a phrase and it reports a timeout (see listen_task)
    if (!s_md) {
        ESP_LOGE(TAG, "couldn't start %s", name);
        heap_caps_malloc_extmem_enable(CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);
        idle_watch(3);
        vTaskDelete(NULL);
        return;
    }
    esp_mn_commands_clear();
    for (int i = 0; i < s_n; i++) esp_mn_commands_phoneme_add(i, s_phrases[i].say, s_phrases[i].sounds);
    esp_mn_error_t* err = esp_mn_commands_update();
    if (err && err->num > 0) ESP_LOGW(TAG, "%d phrases it can't use", err->num);
    s_chunk = s_mn->get_samp_chunksize(s_md);
    // A lower detection threshold than the model's default, so it's a bit more willing. It only
    // listens while you hold the screen, so a near miss is far more likely to be what you said than
    // something overheard. Raise it if it acts on the wrong phrase; lower it if it misses too often.
    s_mn->set_det_threshold(s_md, 0.08f);
    int16_t* buf = heap_caps_malloc((size_t)s_chunk * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    // 2 s of audio as slack (16000 samples/s x 2 bytes x 2 s), in PSRAM. It's a static stream buffer
    // with its own storage because FreeRTOS's allocations would come from scarce internal RAM.
    static StaticStreamBuffer_t sb_struct;
    const size_t sb_bytes = (size_t)16000 * 2 * 2;
    uint8_t* sb_store = heap_caps_malloc(sb_bytes + 1, MALLOC_CAP_SPIRAM);
    s_sb = sb_store ? xStreamBufferCreateStatic(sb_bytes, (size_t)s_chunk * sizeof(int16_t), sb_store, &sb_struct) : NULL;
    if (!buf || !s_sb) ESP_LOGE(TAG, "no room for its buffers (%s)", !buf ? "chunk" : "audio");
    heap_caps_malloc_extmem_enable(CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);  // (back to the usual)
    idle_watch(3);
    const bool ok = buf && s_sb;
    ESP_LOGI(TAG, "%s: %d phrases, %d-sample chunks; free internal %u KB, PSRAM %u KB", name, s_n, s_chunk,
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    s_buf = buf;
    // From here on listening is a task of its own, on whichever core is free and at a higher priority
    // than the drawing: while you talk the words come first and the face just slows a little. The
    // loader's job is done.
    if (ok) xTaskCreatePinnedToCore(listen_task, "listen", 8192, NULL, 6, &s_task, tskNO_AFFINITY);
    s_ready = ok && s_task;  // ready only once there's a task to do the listening
    vTaskDelete(NULL);
}

// When it runs out of time without deciding (most often a short phrase that's also the start of longer ones,
// "set a timer" / "set a timer for five minutes": it waits for the rest), the sounds it did make out are
// compared with every phrase's, and a clearly close one is taken
static int sounds_dist(const char* a, const char* b) {  // edit distance, spaces ignored
    char x[96], y[96];
    int n = 0, m = 0;
    for (; *a && n < 95; a++)
        if (*a != ' ') x[n++] = *a;
    for (; *b && m < 95; b++)
        if (*b != ' ') y[m++] = *b;
    int row[96];
    for (int j = 0; j <= m; j++) row[j] = j;
    for (int i = 1; i <= n; i++) {
        int diag = row[0];
        row[0] = i;
        for (int j = 1; j <= m; j++) {
            const int up = row[j];
            int v = diag + (x[i - 1] != y[j - 1]);
            if (up + 1 < v) v = up + 1;
            if (row[j - 1] + 1 < v) v = row[j - 1] + 1;
            row[j] = v;
            diag = up;
        }
    }
    return row[m];
}
static int closest_phrase(const char* raw) {
    int len = 0;
    for (const char* c = raw; *c; c++) len += *c != ' ';
    if (len < 4) return -1;  // (too little to go on)
    int best = -1, bd = 1 << 30, second = 1 << 30;
    for (int i = 0; i < s_n; i++) {
        const int d = sounds_dist(raw, s_phrases[i].sounds);
        if (d < bd) {
            if (best < 0 || strcmp(s_phrases[i].means, s_phrases[best].means)) second = bd;
            bd = d, best = i;
        } else if (d < second && strcmp(s_phrases[i].means, s_phrases[best].means)) {
            second = d;
        }
    }
    // exactly a phrase, or close (a sound in four off at most) and clearly closer than anything meaning something else
    if (best < 0 || (bd > 0 && (bd * 4 > len || second - bd < 2))) return -1;
    return best;
}

static void listen_task(void* arg) {
    const size_t chunk = (size_t)s_chunk * sizeof(int16_t);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // (voice_begin)
        // (the cores are flat out while it listens: their idle tasks are let off the watchdog till it's done)
        idle_watch(0);
        s_mn->clean(s_md);
        const int64_t t0 = esp_timer_get_time();
        int64_t busy = 0;
        int chunks = 0, result = -1;
        for (;;) {
            const int64_t now = esp_timer_get_time();
            if ((s_released && now - s_released_at > TAIL_US) || now - t0 > 15000000) break;  // out of time (15 s at most)
            size_t got = 0;
            while (got < chunk) {
                got += xStreamBufferReceive(s_sb, (uint8_t*)s_buf + got, chunk - got, pdMS_TO_TICKS(50));
                if (got < chunk && ((s_released && esp_timer_get_time() - s_released_at > TAIL_US) ||
                                    esp_timer_get_time() - t0 > 15000000))
                    break;
            }
            if (got < chunk) break;
            const int64_t d0 = esp_timer_get_time();
            const esp_mn_state_t st = s_mn->detect(s_md, s_buf);
            busy += esp_timer_get_time() - d0;
            chunks++;
            if (st == ESP_MN_STATE_DETECTED) {
                const esp_mn_results_t* r = s_mn->get_results(s_md);
                result = r->num > 0 ? r->command_id[0] : -1;
                ESP_LOGI(TAG, "heard \"%s\" (%.2f)", result >= 0 && result < s_n ? s_phrases[result].say : "?",
                         r->num > 0 ? r->prob[0] : 0.f);
                break;
            }
            if (st == ESP_MN_STATE_TIMEOUT) s_mn->clean(s_md);  // a long hold: start afresh on whatever comes next
        }
        if (result < 0) {  // log its best guess, to see what it made of what you said
            const esp_mn_results_t* r = s_mn->get_results(s_md);
            const int near = r ? closest_phrase(r->raw_string) : -1;
            if (near >= 0) {
                result = near;
                ESP_LOGI(TAG, "heard \"%s\" (close to \"%s\")", s_phrases[near].say, r->raw_string);
            } else
            if (r && r->num > 0 && r->command_id[0] >= 0 && r->command_id[0] < s_n)
                ESP_LOGI(TAG, "didn't catch that (best guess \"%s\", %.2f; heard \"%s\")", s_phrases[r->command_id[0]].say,
                         r->prob[0], r->raw_string);
            else
                ESP_LOGI(TAG, "didn't catch that (heard \"%s\")", r ? r->raw_string : "");
        }
        // How well it kept up: each chunk is 32 ms of sound, so it needs to take less than that.
        ESP_LOGI(TAG, "%d chunks, %.1f ms each to make out (of %.0f ms)", chunks, chunks ? busy / 1000.0 / chunks : 0.0,
                 s_chunk / 16.0);
        ESP_LOGI(TAG, "mic: loudest %d of 32767 (%.0f%%), %d clipped, levelled x%.1f on average", s_peak_in,
                 100.0 * s_peak_in / 32767.0, s_clipped, s_fed ? s_gain_sum / s_fed : 0.0);
        // If the finger is still down, wait for it to come up before reporting.
        while (!s_released && esp_timer_get_time() - t0 < 15000000) vTaskDelay(pdMS_TO_TICKS(20));
        finish(result);
        idle_watch(3);
    }
}

void voice_init(void) {
    // The loader runs on core 0 beside the panel and the sensors, at a lower priority than the drawing.
    xTaskCreatePinnedToCore(voice_task, "voice", 8192, NULL, 2, NULL, 0);
}

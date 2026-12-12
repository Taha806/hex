// Mics and speaker (see audio.h). The mic task reads 20 ms at a time and turns it into levels for
// the engine, a sound direction, and (while listening) audio for voice commands. The speaker task
// asks the engine for 10 ms of sound at a time and writes it to the codec.
#include "audio.h"

#include <math.h>

#include "board.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "voice.h"

#define RATE 16000                // mics and speaker share the clocks, so one rate for both
#define CHANNELS 2
#define MIC_FRAMES (RATE / 50)    // 20 ms
#define SPK_FRAMES (RATE / 100)   // 10 ms: a tick starts at most ~20 ms after the eyes move
// Mic gain. Waveshare's examples use 24 dB, which is too quiet to hear music across a desk. Higher
// makes him hear quieter sounds, but loud ones clip sooner.
#define MIC_GAIN_DB 33.0f

static const char* TAG = "audio";
static esp_codec_dev_handle_t s_mic, s_spk;
static TaskHandle_t s_mic_task, s_spk_task;
static volatile bool s_paused, s_muted;
static volatile int s_parked;  // the tasks waiting out a nap: bit 0 mic, bit 1 speaker
static volatile float s_db = -120.f, s_dir_x, s_dir_s;
static volatile uint32_t s_dir_seq;
static volatile bool s_ok;
// What the pet hears every 10 ms (pet_ear_process), queued for the pet task: a ring with one writer
// (the mic task) and one reader, so it needs no lock
#define BLOCKS 64
static struct {
    float level, onset;
} s_blocks[BLOCKS];
static uint32_t s_block_head, s_block_tail;

int audio_take_blocks(float* levels, float* onsets, int max) {
    const uint32_t head = __atomic_load_n(&s_block_head, __ATOMIC_ACQUIRE);
    uint32_t tail = s_block_tail;
    if (head - tail > BLOCKS) tail = head - BLOCKS;  // fell behind: skip to the newest BLOCKS
    int n = 0;
    for (; tail != head && n < max; tail++, n++) {
        levels[n] = s_blocks[tail % BLOCKS].level;
        onsets[n] = s_blocks[tail % BLOCKS].onset;
    }
    __atomic_store_n(&s_block_tail, tail, __ATOMIC_RELEASE);
    return n;
}

bool audio_ok(void) { return s_ok; }
float audio_level_db(void) { return s_db; }

bool audio_direction(float* x, float* strength, uint32_t* seq) {
    if (!s_ok) return false;
    *x = s_dir_x;
    *strength = s_dir_s;
    *seq = s_dir_seq;
    return true;
}

// A task waits here while the codecs are off (audio_sleep).
static void park(int bit) {
    __atomic_fetch_or(&s_parked, bit, __ATOMIC_SEQ_CST);
    while (s_paused) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    __atomic_fetch_and(&s_parked, ~bit, __ATOMIC_SEQ_CST);
}

static void mic_task(void* arg) {
    static int16_t buf[MIC_FRAMES * CHANNELS];
    static float mono[MIC_FRAMES];
    static pet_ear_t ear;
    for (;;) {
        if (s_paused) park(1);
        if (esp_codec_dev_read(s_mic, buf, sizeof(buf)) != ESP_CODEC_DEV_OK) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        {  // (the two front mics as one, as they are: heard while listening for a command, and the last
           // half second kept the rest of the time, so a word begun as you touch him isn't cut off)
            static int16_t talk[MIC_FRAMES];
            for (int i = 0; i < MIC_FRAMES; i++) talk[i] = (int16_t)(((int32_t)buf[2 * i] + buf[2 * i + 1]) / 2);
            voice_feed(talk, MIC_FRAMES);
        }
        // average the two front mics, drop DC, take the RMS
        float mean = 0.f;
        for (int i = 0; i < MIC_FRAMES; i++) mean += 0.5f * (buf[2 * i] + buf[2 * i + 1]);
        mean /= MIC_FRAMES;
        float sum = 0.f;
        for (int i = 0; i < MIC_FRAMES; i++) {
            const float v = 0.5f * (buf[2 * i] + buf[2 * i + 1]) - mean;
            sum += v * v;
        }
        const float rms = sqrtf(sum / MIC_FRAMES) / 32768.f;
        s_db = 20.f * log10f(rms > 1e-6f ? rms : 1e-6f);
        // every 10 ms: its level, and how much it just jumped (for the beat in music)
        for (int i = 0; i < MIC_FRAMES; i++) mono[i] = (0.5f / 32768.f) * (buf[2 * i] + buf[2 * i + 1]);
        float lv[4], on[4];
        const int k = pet_ear_process(&ear, mono, MIC_FRAMES, RATE, lv, on, 4);
        uint32_t head = s_block_head;
        for (int i = 0; i < k; i++, head++) {
            s_blocks[head % BLOCKS].level = lv[i];
            s_blocks[head % BLOCKS].onset = on[i];
        }
        __atomic_store_n(&s_block_head, head, __ATOMIC_RELEASE);
        // Which side: the sound reaches one mic a moment before the other (costs a few % of a core)
        float dx, ds;
        if (pet_sound_direction(buf, MIC_FRAMES, RATE, BOARD_MIC_SPACING_M, &dx, &ds)) {
            s_dir_x = BOARD_MIC_SWAP ? -dx : dx;
            s_dir_s = ds;
            s_dir_seq++;
        }
    }
}

// The engine synthesises its sounds (mono); the codec gets them on both channels.
static void speaker_task(void* arg) {
    pet_t* pet = arg;
    static int16_t mono[SPK_FRAMES], stereo[SPK_FRAMES * 2];
    for (;;) {
        if (s_paused) park(2);
        pet_audio_render(pet, mono, SPK_FRAMES, RATE);
        for (int i = 0; i < SPK_FRAMES; i++) stereo[2 * i] = stereo[2 * i + 1] = mono[i];
        if (esp_codec_dev_write(s_spk, stereo, sizeof(stereo)) != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void audio_play(pet_t* pet) {
    if (!s_spk) return;
    // Core 0, at a higher priority than the render helper: it's only ~1% of a core, but a late chunk is an audible click
    xTaskCreatePinnedToCore(speaker_task, "speaker", 4096, pet, 6, &s_spk_task, 0);
}

void audio_set_muted(bool muted) {
    s_muted = muted;
    if (s_spk && !s_paused) esp_codec_dev_set_out_mute(s_spk, muted);
}

static esp_codec_dev_sample_info_t s_fs = {.sample_rate = RATE, .channel = CHANNELS, .bits_per_sample = 16};

void audio_sleep(bool sleep) {
    if (sleep == s_paused) return;
    if (sleep) {
        s_paused = true;  // the tasks finish the chunk they're on (<= 20 ms) and park
        const int want = (s_mic_task ? 1 : 0) | (s_spk_task ? 2 : 0);
        for (int i = 0; i < 50 && (s_parked & want) != want; i++) vTaskDelay(pdMS_TO_TICKS(2));  // up to ~100 ms
        if (s_spk) esp_codec_dev_close(s_spk);  // standby, amplifier off
        if (s_mic) esp_codec_dev_close(s_mic);  // standby, mic bias off; the I2S port stops with the last one
        return;
    }
    if (s_mic && esp_codec_dev_open(s_mic, &s_fs) == ESP_CODEC_DEV_OK) esp_codec_dev_set_in_gain(s_mic, MIC_GAIN_DB);
    if (s_spk && esp_codec_dev_open(s_spk, &s_fs) == ESP_CODEC_DEV_OK) {
        esp_codec_dev_set_out_vol(s_spk, SPEAKER_VOLUME);
        esp_codec_dev_set_out_mute(s_spk, s_muted);
    }
    s_paused = false;
    if (s_mic_task) xTaskNotifyGive(s_mic_task);
    if (s_spk_task) xTaskNotifyGive(s_spk_task);
}

static esp_codec_dev_handle_t open_dev(esp_codec_dev_type_t type, const audio_codec_if_t* codec,
                                       const audio_codec_data_if_t* data_if) {
    if (!codec) return NULL;
    esp_codec_dev_cfg_t cfg = {.dev_type = type, .codec_if = codec, .data_if = data_if};
    esp_codec_dev_handle_t dev = esp_codec_dev_new(&cfg);
    if (dev && esp_codec_dev_open(dev, &s_fs) != ESP_CODEC_DEV_OK) {
        esp_codec_dev_delete(dev);
        dev = NULL;
    }
    return dev;
}

esp_err_t audio_init(i2c_master_bus_handle_t bus) {
    // One I2S port, full duplex: the ESP32 is clock master and both codecs want MCLK
    i2s_chan_handle_t tx = NULL, rx = NULL;
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan.auto_clear = true;  // if the speaker task is ever late, play silence rather than the last chunk on repeat
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan, &tx, &rx), TAG, "i2s channel");
    const i2s_std_config_t std = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg =
            {
                .mclk = BOARD_I2S_MCLK,
                .bclk = BOARD_I2S_BCLK,
                .ws = BOARD_I2S_WS,
                .dout = BOARD_I2S_DOUT,
                .din = BOARD_I2S_DIN,
            },
    };
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(tx, &std), TAG, "i2s tx");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(rx, &std), TAG, "i2s rx");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(tx), TAG, "i2s tx enable");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(rx), TAG, "i2s rx enable");

    audio_codec_i2s_cfg_t i2s_cfg = {.port = I2S_NUM_0, .rx_handle = rx, .tx_handle = tx};
    const audio_codec_data_if_t* data_if = audio_codec_new_i2s_data(&i2s_cfg);
    if (!data_if) return ESP_FAIL;

    // mics: ES7210 over the shared I2C bus (these drivers want the 8-bit address form)
    audio_codec_i2c_cfg_t mic_i2c = {.port = I2C_NUM_0, .addr = ES7210_CODEC_DEFAULT_ADDR, .bus_handle = bus};
    const audio_codec_ctrl_if_t* mic_ctrl = audio_codec_new_i2c_ctrl(&mic_i2c);
    es7210_codec_cfg_t es7210 = {.ctrl_if = mic_ctrl};  // default: MIC1 + MIC2, the two front mics
    s_mic = open_dev(ESP_CODEC_DEV_TYPE_IN, mic_ctrl ? es7210_codec_new(&es7210) : NULL, data_if);
    if (s_mic) {
        esp_codec_dev_set_in_gain(s_mic, MIC_GAIN_DB);
        s_ok = true;
        xTaskCreatePinnedToCore(mic_task, "mic", 4096, NULL, 4, &s_mic_task, 0);
    } else {
        ESP_LOGW(TAG, "ES7210 mics not found");
    }

#if HEX_NO_AUDIO
    ESP_LOGI(TAG, "no-audio build: speaker left off");
#else
    // speaker: the ES8311 DAC, whose driver also switches the NS4150B amplifier on (BOARD_SPEAKER_PA)
    audio_codec_i2c_cfg_t spk_i2c = {.port = I2C_NUM_0, .addr = ES8311_CODEC_DEFAULT_ADDR, .bus_handle = bus};
    const audio_codec_ctrl_if_t* spk_ctrl = audio_codec_new_i2c_ctrl(&spk_i2c);
    es8311_codec_cfg_t es8311 = {
        .ctrl_if = spk_ctrl,
        .gpio_if = audio_codec_new_gpio(),
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC,
        .pa_pin = BOARD_SPEAKER_PA,
        .use_mclk = true,
        .hw_gain = {.pa_voltage = 5.0f, .codec_dac_voltage = 3.3f},
    };
    s_spk = open_dev(ESP_CODEC_DEV_TYPE_OUT, spk_ctrl ? es8311_codec_new(&es8311) : NULL, data_if);
    if (s_spk) esp_codec_dev_set_out_vol(s_spk, SPEAKER_VOLUME);
    else ESP_LOGW(TAG, "ES8311 speaker codec not found");
#endif

    ESP_LOGI(TAG, "%s%s%s (%d Hz)", s_mic ? "microphones" : "", s_mic && s_spk ? " + " : "", s_spk ? "speaker" : "",
             RATE);
    return (s_mic || s_spk) ? ESP_OK : ESP_FAIL;
}

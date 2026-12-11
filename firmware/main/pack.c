#include "pack.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char* TAG = "pack";
#define PACK_MAX (120 * 1024)
#define SLOT (128 * 1024)

typedef struct {
    char magic[4];  // "HXS1"
    uint32_t seq, len;
} slot_head_t;

static uint8_t* s_rx;           // arriving (serial task)
static size_t s_rx_len, s_rx_want;
static int s_rx_next = -1;
static uint8_t* s_ready;        // whole, waiting for the pet task / to be saved
static size_t s_ready_len;
static SemaphoreHandle_t s_lock;
static volatile bool s_ready_new;
static int64_t s_save_at = -1;  // when (us) to save it
static uint32_t s_seq;
static int s_slot = -1;         // the slot holding the newest good pack
static size_t s_live_len;
static uint32_t s_live_hash;
static TaskHandle_t s_saver;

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

static uint32_t fnv1a(const uint8_t* d, size_t n) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) h = (h ^ d[i]) * 16777619u;
    return h;
}

static int b64(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}
// Decodes base64 into out (at most cap bytes): the byte count, or -1 if it isn't base64.
int pack_unb64(const char* s, uint8_t* out, int cap) {
    int n = 0, bits = 0;
    uint32_t acc = 0;
    for (; *s && *s != ' '; s++) {
        if (*s == '=') break;
        const int v = b64(*s);
        if (v < 0) return -1;
        acc = acc << 6 | (uint32_t)v;
        if ((bits += 6) >= 8) {
            bits -= 8;
            if (n >= cap) return -1;
            out[n++] = (uint8_t)(acc >> bits);
        }
    }
    return n;
}

static const esp_partition_t* part(void) {
    static const esp_partition_t* p;
    if (!p) p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "user");
    return p;
}

static void ensure(void) {
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_rx) s_rx = heap_caps_malloc(PACK_MAX, MALLOC_CAP_SPIRAM);
    if (!s_ready) s_ready = heap_caps_malloc(PACK_MAX, MALLOC_CAP_SPIRAM);
}

bool pack_line(const char* s, bool* ready) {
    *ready = false;
    if (strncmp(s, "pack ", 5) != 0) return false;
    ensure();
    s += 5;
    if (!s_rx || !s_ready) {
        reply("@hex err pack no memory");
        return true;
    }
    if (!strncmp(s, "begin ", 6)) {
        const long len = strtol(s + 6, NULL, 10);
        if (len < 12 || len > PACK_MAX) {
            reply("@hex err pack too big (at most %d bytes)", PACK_MAX);
            return true;
        }
        s_rx_want = (size_t)len, s_rx_len = 0, s_rx_next = 0;
        reply("@hex ok pack begin");
    } else if (!strncmp(s, "d ", 2)) {
        char* p;
        const long k = strtol(s + 2, &p, 10);
        while (*p == ' ') p++;
        if (s_rx_next < 0 || k != s_rx_next) {
            reply("@hex err pack chunk %ld (wanted %d)", k, s_rx_next);
            return true;
        }
        const int n = pack_unb64(p, s_rx + s_rx_len, (int)(s_rx_want - s_rx_len));
        if (n < 0) {
            reply("@hex err pack chunk %ld isn't base64", k);
            return true;
        }
        s_rx_len += (size_t)n;
        s_rx_next++;
        reply("@hex ok pack %ld", k);
    } else if (!strcmp(s, "end")) {
        if (s_rx_next < 0 || s_rx_len != s_rx_want) {
            reply("@hex err pack incomplete (%u of %u bytes)", (unsigned)s_rx_len, (unsigned)s_rx_want);
            s_rx_next = -1;
            return true;
        }
        s_rx_next = -1;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        memcpy(s_ready, s_rx, s_rx_len);
        s_ready_len = s_rx_len;
        s_ready_new = true;
        xSemaphoreGive(s_lock);
        *ready = true;
    } else if (!strcmp(s, "clear")) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_ready_len = 0;
        s_ready_new = true;
        xSemaphoreGive(s_lock);
        *ready = true;
    } else if (!strcmp(s, "info")) {
        pack_info();
    } else {
        reply("@hex err pack: begin <bytes> | d <n> <base64> | end | clear | info");
    }
    return true;
}

void pack_info(void) { reply("@hex pack %u %08lx", (unsigned)s_live_len, (unsigned long)s_live_hash); }

// ---- flash: the saver task writes the ready pack into the slot not holding the newest one
static void save_now(void) {
    const esp_partition_t* p = part();
    if (!p) {
        ESP_LOGW(TAG, "no \"user\" partition: the pack lasts until he's switched off (reflash to get one)");
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const int slot = s_slot == 0 ? 1 : 0;
    const slot_head_t h = {{'H', 'X', 'S', '1'}, ++s_seq, (uint32_t)s_ready_len};
    esp_err_t err = esp_partition_erase_range(p, (size_t)slot * SLOT, SLOT);
    if (err == ESP_OK && s_ready_len) err = esp_partition_write(p, (size_t)slot * SLOT + sizeof(h), s_ready, s_ready_len);
    if (err == ESP_OK) err = esp_partition_write(p, (size_t)slot * SLOT, &h, sizeof(h));  // (the header last: only a whole pack counts)
    xSemaphoreGive(s_lock);
    if (err == ESP_OK) {
        s_slot = slot;
        ESP_LOGI(TAG, "saved the pack (%u bytes, slot %d)", (unsigned)h.len, slot);
        reply("@hex ok pack saved");
    } else {
        ESP_LOGW(TAG, "couldn't save the pack: %s", esp_err_to_name(err));
    }
}
static void saver_task(void* arg) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        save_now();
    }
}

void pack_boot(pet_t* pet) {
    ensure();
    if (!s_saver) xTaskCreatePinnedToCore(saver_task, "pack_save", 4096, NULL, 2, &s_saver, 0);
    const esp_partition_t* p = part();
    if (!p || !s_ready) return;
    int best = -1;
    slot_head_t hb = {0};
    for (int i = 0; i < 2; i++) {
        slot_head_t h;
        if (esp_partition_read(p, (size_t)i * SLOT, &h, sizeof(h)) != ESP_OK || memcmp(h.magic, "HXS1", 4) != 0 ||
            h.len > PACK_MAX || h.seq == 0xffffffffu)
            continue;
        if (best < 0 || h.seq > hb.seq) best = i, hb = h;
    }
    if (best < 0) return;
    s_slot = best, s_seq = hb.seq;
    if (!hb.len) return;  // (cleared)
    if (esp_partition_read(p, (size_t)best * SLOT + sizeof(hb), s_ready, hb.len) == ESP_OK &&
        pet_custom_load(pet, s_ready, hb.len)) {
        s_live_len = hb.len, s_live_hash = fnv1a(s_ready, hb.len);
        ESP_LOGI(TAG, "his pack: %u bytes", (unsigned)hb.len);
    } else {
        ESP_LOGW(TAG, "the saved pack didn't load");
    }
}

void pack_apply(pet_t* pet) {
    if (!s_lock || !s_ready_new) return;
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) return;  // (being saved: next frame)
    s_ready_new = false;
    const bool ok = pet_custom_load(pet, s_ready, s_ready_len);
    if (ok) {
        s_live_len = s_ready_len, s_live_hash = s_ready_len ? fnv1a(s_ready, s_ready_len) : 0;
        s_save_at = esp_timer_get_time() + 3000000;  // (once the edits settle: less wear on the flash)
    }
    const size_t len = s_ready_len;
    xSemaphoreGive(s_lock);
    if (ok) reply("@hex ok pack loaded %u", (unsigned)len);
    else reply("@hex err pack refused (damaged, or from a newer app)");
}

void pack_update(pet_t* pet) {
    pack_apply(pet);
    if (s_save_at >= 0 && esp_timer_get_time() >= s_save_at) {
        s_save_at = -1;
        if (s_saver) xTaskNotifyGive(s_saver);
    }
}

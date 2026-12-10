#include "radio.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char* TAG = "radio";

#define MSG_MAX 168             // a friend message (the engine's are shorter), with its end
#define CHUNK_MAX 180           // what one write or notification carries at most (as the Mac does)
#define NEAR_EVERY_US 2000000   // a linked friend is near: told to the pet this often (8 s: gone)
#define RETRY_US 30000000       // Bluetooth wouldn't start (no memory just then): tried again this often

// The friends service, 8E7A0001-4E2B-4C61-9A3B-4845582D5045 (it ends "HEX-PE"), with its inbox
// (...0002: written to) and outbox (...0003: notified from). NimBLE wants the bytes back to front.
#define HEX_UUID(n) \
    BLE_UUID128_INIT(0x45, 0x50, 0x2D, 0x58, 0x45, 0x48, 0x3B, 0x9A, 0x61, 0x4C, 0x2B, 0x4E, n, 0x00, 0x7A, 0x8E)
static const ble_uuid128_t kService = HEX_UUID(0x01), kInbox = HEX_UUID(0x02), kOutbox = HEX_UUID(0x03);

static SemaphoreHandle_t s_mu;  // turning it on and off, and sending
static TaskHandle_t s_ctl;      // turns it on (when every hold's let go)
static QueueHandle_t s_inq;     // whole messages from the friend, for the pet task
static uint32_t s_my_id;
static uint32_t s_holds;
static volatile bool s_on, s_stopping, s_subscribed;
static volatile uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static volatile uint32_t s_friend;  // the Mac's Hex, once it's said who it is
static uint8_t s_addr_type;
static uint16_t s_out_handle;
static char s_rx[MSG_MAX];  // (the host task's: a message coming in, chunk by chunk)
static int s_rx_n;
static bool s_rx_long;

// ------------------------------------------------------------------ what comes in

static void received(const uint8_t* b, int n) {
    if (n < 1) return;
    for (int i = 1; i < n; i++) {
        if (s_rx_n < MSG_MAX - 1) s_rx[s_rx_n++] = (char)b[i];
        else s_rx_long = true;
    }
    if (b[0] == '+') return;  // (more to come)
    s_rx[s_rx_n] = 0;
    if (s_rx_long) {
        ESP_LOGW(TAG, "a message too long for it: dropped");
    } else if (!strncmp(s_rx, "@id ", 4)) {  // (the Mac says who its Hex is, first)
        s_friend = (uint32_t)strtoul(s_rx + 4, NULL, 10);
        ESP_LOGI(TAG, "friends with the Hex on a Mac nearby (%08X)", (unsigned)s_friend);
    } else if (s_inq && xQueueSend(s_inq, s_rx, 0) != pdTRUE) {
        ESP_LOGW(TAG, "too many messages at once: one dropped");
    }
    s_rx_n = 0;
    s_rx_long = false;
}

static int access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt* ctxt, void* arg) {
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_READ_NOT_PERMITTED;  // (the outbox only notifies)
    uint8_t buf[CHUNK_MAX + 76];
    uint16_t n = 0;
    if (OS_MBUF_PKTLEN(ctxt->om) > sizeof(buf)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &n) != 0) return BLE_ATT_ERR_UNLIKELY;
    received(buf, n);
    return 0;
}

static const struct ble_gatt_svc_def kServices[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kService.u,
        .characteristics =
            (struct ble_gatt_chr_def[]){
                {.uuid = &kInbox.u, .access_cb = access, .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP},
                {.uuid = &kOutbox.u, .access_cb = access, .flags = BLE_GATT_CHR_F_NOTIFY, .val_handle = &s_out_handle},
                {0},
            },
    },
    {0},
};

// ------------------------------------------------------------------ being found

static int gap_event(struct ble_gap_event* e, void* arg);

static void advertise(void) {
    if (s_stopping) return;
    // the service in the advert, its name ("HexB-" and its Hex's id) in the scan response (both won't fit in one)
    struct ble_hs_adv_fields f = {0};
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.uuids128 = &kService;
    f.num_uuids128 = 1;
    f.uuids128_is_complete = 1;
    struct ble_hs_adv_fields r = {0};
    const char* name = ble_svc_gap_device_name();
    r.name = (const uint8_t*)name;
    r.name_len = (uint8_t)strlen(name);
    r.name_is_complete = 1;
    struct ble_gap_adv_params p = {0};
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    p.itvl_min = BLE_GAP_ADV_ITVL_MS(300);  // (a few a second: a Mac sees it come close in a moment)
    p.itvl_max = BLE_GAP_ADV_ITVL_MS(350);
    int rc = ble_gap_adv_set_fields(&f);
    if (!rc) rc = ble_gap_adv_rsp_set_fields(&r);
    if (!rc) rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc && rc != BLE_HS_EALREADY) ESP_LOGW(TAG, "can't advertise (%d)", rc);
}

static void forget_link(void) {
    s_conn = BLE_HS_CONN_HANDLE_NONE;
    s_subscribed = false;
    s_friend = 0;
    s_rx_n = 0;
    s_rx_long = false;
}

static int gap_event(struct ble_gap_event* e, void* arg) {
    switch (e->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (e->connect.status == 0) {
                forget_link();
                s_conn = e->connect.conn_handle;
            } else {
                advertise();
            }
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            if (s_friend) ESP_LOGI(TAG, "the Mac's Hex went (%d)", e->disconnect.reason);
            forget_link();
            advertise();
            break;
        case BLE_GAP_EVENT_SUBSCRIBE:
            if (e->subscribe.attr_handle == s_out_handle) s_subscribed = e->subscribe.cur_notify;
            break;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            advertise();
            break;
        default:
            break;
    }
    return 0;
}

static void on_sync(void) {
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_addr_type);
    advertise();
}

static void on_reset(int reason) { ESP_LOGW(TAG, "Bluetooth reset (%d)", reason); }

static void host_task(void* arg) {
    nimble_port_run();  // (until nimble_port_stop)
    nimble_port_freertos_deinit();
}

// ------------------------------------------------------------------ on and off

static bool turn_on(void) {
    const esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "no Bluetooth just now (%s)", esp_err_to_name(err));
        return false;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(kServices) != 0 || ble_gatts_add_svcs(kServices) != 0) {
        ESP_LOGW(TAG, "couldn't add its service");
        nimble_port_deinit();
        return false;
    }
    char name[16];
    snprintf(name, sizeof(name), "HexB-%08X", (unsigned)s_my_id);
    ble_svc_gap_device_name_set(name);
    forget_link();
    s_stopping = false;
    nimble_port_freertos_init(host_task);
    return true;
}

static void turn_off(void) {
    s_stopping = true;  // (no advertising again as the link closes)
    if (nimble_port_stop() == 0) nimble_port_deinit();
    forget_link();
}

static void ctl_task(void* arg) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(s_mu, portMAX_DELAY);
        if (!s_holds && !s_on) {
            s_on = turn_on();
            if (s_on) ESP_LOGI(TAG, "Bluetooth on: Macs nearby with Hex open can find him");
        }
        xSemaphoreGive(s_mu);
    }
}

void radio_start(uint32_t my_id) {
    if (s_mu) return;
    s_my_id = my_id;
    s_mu = xSemaphoreCreateMutex();
    s_inq = xQueueCreate(4, MSG_MAX);
    if (!s_mu || !s_inq || xTaskCreatePinnedToCore(ctl_task, "radio", 3072, NULL, 2, &s_ctl, 0) != pdPASS) {
        ESP_LOGW(TAG, "no Bluetooth: no memory");
        return;
    }
    xTaskNotifyGive(s_ctl);
}

void radio_hold(radio_hold_t why, bool on) {
    if (!s_mu) return;
    xSemaphoreTake(s_mu, portMAX_DELAY);
    if (on) {
        s_holds |= (uint32_t)why;
        if (s_on) {
            turn_off();
            s_on = false;
        }
    } else {
        s_holds &= ~(uint32_t)why;
    }
    xSemaphoreGive(s_mu);
    if (!on && s_ctl) xTaskNotifyGive(s_ctl);  // (back on, from its own task, if nothing else holds it)
}

// ------------------------------------------------------------------ the pet task's side

bool radio_update(pet_t* pet, bool cable) {
    char m[MSG_MAX];
    while (s_inq && xQueueReceive(s_inq, m, 0) == pdTRUE)
        if (!cable) pet_friend_inbox(pet, m);  // (a friend on the cable wins: one at a time)
    static int64_t near_at, retry_at;
    const int64_t now = esp_timer_get_time();
    const uint32_t f = s_friend;
    const bool linked = s_on && s_conn != BLE_HS_CONN_HANDLE_NONE && s_subscribed && f && !cable;
    if (linked && now - near_at > NEAR_EVERY_US) {
        near_at = now;
        pet_friend_near(pet, f, 1);
    }
    if (s_ctl && !s_on && !s_holds && now - retry_at > RETRY_US) {
        retry_at = now;
        xTaskNotifyGive(s_ctl);
    }
    return linked;
}

bool radio_send(const char* msg) {
    if (!s_mu || xSemaphoreTake(s_mu, 0) != pdTRUE) return false;  // (turning on or off just now)
    bool ok = false;
    const uint16_t c = s_conn;
    if (s_on && c != BLE_HS_CONN_HANDLE_NONE && s_subscribed && s_friend) {
        int size = (int)ble_att_mtu(c) - 3;
        if (size > CHUNK_MAX) size = CHUNK_MAX;
        if (size < 20) size = 20;
        const int len = (int)strlen(msg), step = size - 1;
        int i = 0;
        ok = true;
        do {
            const int end = i + step < len ? i + step : len;
            uint8_t chunk[CHUNK_MAX];
            chunk[0] = end < len ? '+' : '.';
            memcpy(chunk + 1, msg + i, (size_t)(end - i));
            struct os_mbuf* om = ble_hs_mbuf_from_flat(chunk, (uint16_t)(end - i + 1));
            if (!om || ble_gatts_notify_custom(c, s_out_handle, om) != 0) {  // (it frees om either way)
                ok = false;
                break;
            }
            i = end;
        } while (i < len);
    }
    xSemaphoreGive(s_mu);
    return ok;
}

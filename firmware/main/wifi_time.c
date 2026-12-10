// Wi-Fi for the clock (see wifi_time.h). Everything runs on one low-priority task on core 0: it
// sleeps until the next sync is due, or until setup is asked for, and does the whole job itself
// (Wi-Fi on, join, SNTP, Wi-Fi off). Setup is a captive portal: an access point, a tiny DNS server
// that answers every name with the board's own address, and a web server with one page.
#include "wifi_time.h"

#include <ctype.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>

#include "esp_attr.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "radio.h"
#include "store.h"
#include "wallclock.h"

static const char* TAG = "wifi";

// How often it fetches the time. The RTC chip keeps time well between syncs, so once a day is
// plenty; more often just costs battery.
#define SYNC_EVERY_S (24 * 3600)
#define WEATHER_EVERY_S (30 * 60)
#define SETUP_FOR_S (5 * 60)
#define JOIN_TIMEOUT_MS 15000
#define SNTP_TIMEOUT_MS 10000

enum { EV_GOT_IP = 1, EV_FAILED = 2, EV_SETUP = 4, EV_CANCEL = 8, EV_SAVED = 16 };
static EventGroupHandle_t s_ev;
static esp_netif_t *s_sta, *s_ap;
static volatile wifi_setup_t s_state;
static volatile int s_result;
static char s_qr[96];
static char s_ap_ssid[16], s_ap_pass[12];
static char s_new_ssid[33], s_new_pass[65], s_new_tz[64], s_new_town[48], s_new_zone[48];

// the weather, for the pet task to take (wifi_weather_take)
static volatile bool s_wx_new;
static volatile int s_wx_kind, s_wx_day;
static volatile float s_wx_temp;
static int s_retries;

// The networks he could see when setup started, listed on the page (strongest first).
#define MAX_NETS 16
static char s_nets[MAX_NETS][33];
static int s_net_rssi[MAX_NETS], s_n_nets;

// ------------------------------------------------------------ Wi-Fi on / off

static void on_wifi(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t* d = data;
        if (d && d->reason == WIFI_REASON_ASSOC_LEAVE) return;  // we disconnected on purpose
        ESP_LOGW(TAG, "not joined (reason %d%s)", d ? d->reason : -1,
                 !d ? "" : d->reason == WIFI_REASON_NO_AP_FOUND || d->reason == WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY ? ": can't see it"
                 : d->reason == WIFI_REASON_AUTH_FAIL || d->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
                         d->reason == WIFI_REASON_HANDSHAKE_TIMEOUT
                     ? ": the password, probably"
                     : "");
        if (s_retries++ < 3) esp_wifi_connect();  // a few quick retries before giving up on this round
        else xEventGroupSetBits(s_ev, EV_FAILED);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_ev, EV_GOT_IP);
    }
}

static bool wifi_on(wifi_mode_t mode) {
    radio_hold(RADIO_HOLD_WIFI, true);  // (Bluetooth waits: they'd share the radio and the fast memory)
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK) {
        ESP_LOGW(TAG, "no memory for Wi-Fi just now");
        radio_hold(RADIO_HOLD_WIFI, false);
        return false;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);  // the networks live in store.c, not in the driver's own NVS
    esp_wifi_set_mode(mode);
    return true;
}

static void wifi_off(void) {
    esp_wifi_stop();
    esp_wifi_deinit();
    radio_hold(RADIO_HOLD_WIFI, false);
}

// Join a network and wait for an address. If the first round of tries fails it waits 1.5 s and has
// one more go with a fresh scan, because range extenders and mesh networks sometimes turn away the
// first attempt.
static bool join_once(const char* ssid, const char* pass);
static bool join(const char* ssid, const char* pass) {
    if (join_once(ssid, pass)) return true;
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(1500));
    return join_once(ssid, pass);
}

static bool join_once(const char* ssid, const char* pass) {
    wifi_config_t sta = {0};
    strlcpy((char*)sta.sta.ssid, ssid, sizeof(sta.sta.ssid));
    strlcpy((char*)sta.sta.password, pass, sizeof(sta.sta.password));
    sta.sta.threshold.authmode = WIFI_AUTH_OPEN;  // accept any security: the network says which it uses
    sta.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    sta.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    esp_wifi_set_config(WIFI_IF_STA, &sta);
    xEventGroupClearBits(s_ev, EV_GOT_IP | EV_FAILED);
    s_retries = 0;
    if (esp_wifi_start() != ESP_OK) return false;
    const esp_err_t c = esp_wifi_connect();
    if (c != ESP_OK) ESP_LOGW(TAG, "connect: %s", esp_err_to_name(c));
    const EventBits_t b =
        xEventGroupWaitBits(s_ev, EV_GOT_IP | EV_FAILED, pdFALSE, pdFALSE, pdMS_TO_TICKS(JOIN_TIMEOUT_MS));
    return b & EV_GOT_IP;
}

// Fetch internet time once joined, and hand it to the clock. `tz` is a new time zone from the setup
// page, or NULL to keep the one it has.
static bool fetch_time(const char* tz, bool show) {
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    cfg.start = true;
    wallclock_hold(true);  // (the new time lands before the RTC has it: don't put it "right" from the RTC)
    if (esp_netif_sntp_init(&cfg) != ESP_OK) {
        wallclock_hold(false);
        return false;
    }
    const bool ok = esp_netif_sntp_sync_wait(pdMS_TO_TICKS(SNTP_TIMEOUT_MS)) == ESP_OK;
    if (!ok) wallclock_hold(false);  // (on success, setting the clock lets go)
    if (ok) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        wallclock_set((double)tv.tv_sec + tv.tv_usec * 1e-6, tz, show);
        ESP_LOGI(TAG, "the time, from the internet");
    } else {
        ESP_LOGW(TAG, "no answer from the time servers");
    }
    esp_netif_sntp_deinit();
    return ok;
}

// ------------------------------------------------------------ the weather
//
// Open-Meteo: free, no account or key, and plain HTTP (no TLS: that would need ~40 KB of fast RAM
// for a few seconds). Its "current" weather, as a WMO code, the temperature and whether it's day.

static int http_get(const char* url, char* out, int cap) {
    esp_http_client_config_t cfg = {.url = url, .timeout_ms = 8000, .buffer_size = 1024};
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return -1;
    int n = -1;
    if (esp_http_client_open(c, 0) == ESP_OK) {
        esp_http_client_fetch_headers(c);
        if (esp_http_client_get_status_code(c) == 200) {
            n = 0;
            for (int r; n < cap - 1 && (r = esp_http_client_read(c, out + n, cap - 1 - n)) > 0;) n += r;
            out[n] = 0;
        }
    }
    esp_http_client_cleanup(c);
    return n;
}

// a number after "key": in JSON (from p on)
static bool json_num(const char* p, const char* key, double* v) {
    char k[40];
    snprintf(k, sizeof(k), "\"%s\":", key);
    const char* q = p ? strstr(p, k) : NULL;
    if (!q) return false;
    *v = strtod(q + strlen(k), NULL);
    return true;
}

static int weather_of_wmo(int c) {
    if (c <= 1) return 1;                                   // clear (mainly clear)
    if (c <= 3) return 2;                                   // partly cloudy, overcast
    if (c == 45 || c == 48) return 6;                       // fog
    if ((c >= 51 && c <= 67) || (c >= 80 && c <= 82)) return 3;  // drizzle, rain, showers
    if ((c >= 71 && c <= 77) || c == 85 || c == 86) return 5;    // snow
    if (c >= 95) return 4;                                  // thunder
    return 2;
}

static bool fetch_weather(void) {
    float lat, lon;
    if (!store_get_place(&lat, &lon, NULL, 0)) return false;
    char url[200];
    snprintf(url, sizeof(url),
             "http://api.open-meteo.com/v1/forecast?latitude=%.3f&longitude=%.3f&current=weather_code,temperature_2m,is_day",
             lat, lon);
    static char body[1536];
    if (http_get(url, body, sizeof(body)) <= 0) {
        ESP_LOGW(TAG, "no weather just now");
        return false;
    }
    const char* cur = strstr(body, "\"current\":{");
    double code, temp, day;
    if (!json_num(cur, "weather_code", &code) || !json_num(cur, "temperature_2m", &temp) || !json_num(cur, "is_day", &day))
        return false;
    s_wx_kind = weather_of_wmo((int)code);
    s_wx_temp = (float)temp;
    s_wx_day = day > 0.5;
    s_wx_new = true;
    ESP_LOGI(TAG, "the weather: code %d (%s), %.1f C", (int)code, s_wx_day ? "day" : "night", temp);
    return true;
}

// a string after "key": in JSON (from p, before end)
static void json_str(const char* p, const char* end, const char* key, char* out, size_t n) {
    out[0] = 0;
    char k[40];
    snprintf(k, sizeof(k), "\"%s\":\"", key);
    const char* q = p ? strstr(p, k) : NULL;
    if (!q || (end && q > end)) return;
    q += strlen(k);
    size_t i = 0;
    while (q[i] && q[i] != '"' && i < n - 1) out[i] = q[i], i++;
    out[i] = 0;
}

// A town -> where it is (Open-Meteo's geocoding), kept for the weather. Several places share a
// name (Boston), so it asks for the ten biggest and takes, in order: the one in the country named
// after a comma ("Boston, UK"), the one in the phone's time zone (sent by the setup page), else
// the biggest.
static bool find_town(const char* town, const char* zone) {
    char name[64], country[48] = {0};
    strlcpy(name, town, sizeof(name));
    char* comma = strchr(name, ',');
    if (comma) {
        *comma = 0;
        const char* c = comma + 1;
        while (*c == ' ') c++;
        strlcpy(country, c, sizeof(country));
        for (char* e = name + strlen(name); e > name && e[-1] == ' ';) *--e = 0;
    }
    if (!strcasecmp(country, "uk") || !strcasecmp(country, "england") || !strcasecmp(country, "scotland") ||
        !strcasecmp(country, "wales") || !strcasecmp(country, "britain") || !strcasecmp(country, "great britain"))
        strcpy(country, "GB");
    if (!strcasecmp(country, "usa") || !strcasecmp(country, "america")) strcpy(country, "US");
    char q[160] = {0};
    for (size_t i = 0, k = 0; name[i] && k + 4 < sizeof(q); i++) {  // (URL-encoded)
        const unsigned char ch = (unsigned char)name[i];
        if (isalnum(ch) || ch == '-' || ch == '.') q[k++] = (char)ch;
        else k += snprintf(q + k, sizeof(q) - k, "%%%02X", ch);
    }
    char url[240];
    snprintf(url, sizeof(url), "http://geocoding-api.open-meteo.com/v1/search?name=%s&count=10&format=json", q);
    EXT_RAM_BSS_ATTR static char body[12288];
    if (http_get(url, body, sizeof(body)) <= 0) return false;
    const char* r = strstr(body, "\"results\":[");
    int best = -1, best_score = -1, i = 0;
    double blat = 0, blon = 0;
    char bname[48] = {0}, bwhere[48] = {0};
    for (const char* o = r ? strchr(r, '{') : NULL; o; o = strstr(o + 1, "},{"), i++) {  // (each place)
        const char* end = strstr(o + 1, "},{");
        double lat, lon;
        if (!json_num(o, "latitude", &lat) || !json_num(o, "longitude", &lon)) break;
        char nm[48], cc[8], cn[48], tz[48];
        json_str(o, end, "name", nm, sizeof(nm));
        json_str(o, end, "country_code", cc, sizeof(cc));
        json_str(o, end, "country", cn, sizeof(cn));
        json_str(o, end, "timezone", tz, sizeof(tz));
        int score = 10 - i;  // (bigger first)
        if (country[0] && (!strcasecmp(country, cc) || !strcasecmp(country, cn))) score += 200;
        if (zone && zone[0] && !strcmp(zone, tz)) score += 100;
        if (score > best_score) {
            best_score = score, best = i, blat = lat, blon = lon;
            strlcpy(bname, nm, sizeof(bname));
            strlcpy(bwhere, cn, sizeof(bwhere));
        }
        if (!end) break;
    }
    if (best < 0) {
        ESP_LOGW(TAG, "couldn't find the town \"%s\"", town);
        return false;
    }
    store_set_place((float)blat, (float)blon, bname[0] ? bname : name);
    ESP_LOGI(TAG, "the weather's for %s, %s (%.2f, %.2f)", bname, bwhere, blat, blon);
    return true;
}

// Join the strongest network it knows that's in range (it looks first)
static bool join_known(void) {
    store_wifi_t known[STORE_WIFI_MAX];
    const int n = store_get_wifis(known);
    if (!n) return false;
    bool seen[STORE_WIFI_MAX] = {false};
    int rssi[STORE_WIFI_MAX] = {0};
    if (esp_wifi_start() == ESP_OK && esp_wifi_scan_start(NULL, true) == ESP_OK) {
        uint16_t m = 20;
        static wifi_ap_record_t recs[20];
        if (esp_wifi_scan_get_ap_records(&m, recs) == ESP_OK)
            for (int i = 0; i < m; i++)
                for (int k = 0; k < n; k++)
                    if (!strcmp((const char*)recs[i].ssid, known[k].ssid) && (!seen[k] || recs[i].rssi > rssi[k]))
                        seen[k] = true, rssi[k] = recs[i].rssi;
    }
    for (int round = 0; round < 2; round++)  // (the ones it can see, strongest first; then any, in case)
        for (int tries = 0; tries < n; tries++) {
            int best = -1;
            for (int k = 0; k < n; k++)
                if ((round == 1 || seen[k]) && (best < 0 || rssi[k] > rssi[best])) best = k;
            if (best < 0) break;
            const bool was = seen[best];
            seen[best] = false;
            rssi[best] = -1000;
            if (round == 1 && was) continue;  // (tried it)
            if (join(known[best].ssid, known[best].pass)) {
                ESP_LOGI(TAG, "on \"%s\"", known[best].ssid);
                return true;
            }
            esp_wifi_disconnect();
        }
    ESP_LOGW(TAG, "none of its networks would have it");
    return false;
}

// Wi-Fi on, onto a network it knows, the time and/or the weather, Wi-Fi off again
static bool session(bool time, bool show, bool weather) {  // (true: it found one of its networks)
    if (!wifi_on(WIFI_MODE_STA)) return false;
    const bool joined = join_known();
    if (joined) {
        if (time) fetch_time(NULL, show);
        if (weather) fetch_weather();
    }
    wifi_off();
    return joined;
}

// ------------------------------------------------------- the setup page
//
// One page, served in chunks: the top, a radio button for each network it saw, then an "another
// network" box, the password, and a hidden time zone field that the page's script fills in. The
// colours match the default eyes; change them in kPageTop if you like.

static void html_escape(const char* s, char* out, size_t n) {
    size_t k = 0;
    for (; *s && k + 7 < n; s++) {
        const char* e = *s == '<' ? "&lt;" : *s == '>' ? "&gt;" : *s == '&' ? "&amp;" : *s == '"' ? "&quot;" : NULL;
        if (e) {
            strcpy(out + k, e);
            k += strlen(e);
        } else {
            out[k++] = *s;
        }
    }
    out[k] = 0;
}

static const char kPageTop[] =
    "<!doctype html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>Hex</title><style>"
    "body{font-family:-apple-system,system-ui,sans-serif;background:#0b0b10;color:#eee;margin:0;padding:24px;max-width:460px}"
    "h1{font-size:22px;margin:0 0 4px}p{color:#aab;margin:0 0 18px}"
    "label.n{display:flex;justify-content:space-between;align-items:center;padding:14px 16px;margin:0 0 8px;"
    "background:#1a1a24;border-radius:12px;font-size:17px}label.n input{margin-right:12px}"
    "input[type=password],input[type=text]{width:100%;box-sizing:border-box;font-size:17px;padding:14px 16px;"
    "border-radius:12px;border:0;background:#1a1a24;color:#eee;margin:6px 0 14px}"
    "button{width:100%;font-size:18px;padding:15px;border:0;border-radius:12px;background:#9cf2d2;color:#06261d;font-weight:600}"
    "small{color:#778}h2{font-size:17px;margin:22px 0 6px}</style></head><body><h1>Hex's Wi-Fi</h1>"
    "<p>He only uses it for the time and the weather.</p><form method=post action=/save onsubmit='tz.value=posixTZ();zone.value=Intl.DateTimeFormat().resolvedOptions().timeZone||\"\"'>"
    "<h2>Your town</h2><input type=text name=town placeholder='e.g. Boston, or Boston, UK' value=\"%TOWN%\">"
    "<h2>Network</h2>";

static const char kPageEnd[] =
    "<label class=n><span><input type=radio name=pick value='' id=other>Another network</span></label>"
    "<input type=text name=ssid placeholder='Network name' onfocus='other.checked=true'>"
    "<input type=password name=pass placeholder='Password (blank for one he knows)'><input type=hidden name=tz id=tz><input type=hidden name=zone id=zone>"
    "<button>Save</button><p><small>Your phone's time zone goes too. He remembers up to 5 networks.</small></p></form><script>"
    // The phone's time zone as a POSIX TZ rule (what the board's C library understands). Browsers
    // only give a UTC offset per date, so it steps through the year in 15-minute steps to find when
    // the offset changes, and writes those changes as "Mm.w.d/hh" rules. With no summer time it's
    // just "STD" and the offset.
    "function posixTZ(){const y=new Date().getFullYear(),off=d=>-d.getTimezoneOffset();"
    "const jan=off(new Date(y,0,1)),jul=off(new Date(y,6,1)),std=Math.min(jan,jul),dst=Math.max(jan,jul);"
    "const f=m=>{const w=-m,a=Math.abs(w),h=Math.floor(a/60),mi=a%60;return(w<0?'-':'')+h+(mi?':'+String(mi).padStart(2,'0'):'')};"
    "let tz='STD'+f(std);if(std===dst)return tz;const tr=[];let p=off(new Date(Date.UTC(y,0,1)));"
    "for(let t=Date.UTC(y,0,1);t<Date.UTC(y+1,0,1);t+=9e5){const o=off(new Date(t));if(o!==p){tr.push([t,o]);p=o}}"
    "const r=([t,o])=>{const L=new Date(t+(o===dst?std:dst)*6e4),m=L.getUTCMonth()+1,d=L.getUTCDate(),"
    "dim=new Date(Date.UTC(L.getUTCFullYear(),m,0)).getUTCDate(),n=d+7>dim?5:Math.ceil(d/7),mm=L.getUTCMinutes();"
    "return'M'+m+'.'+n+'.'+L.getUTCDay()+'/'+L.getUTCHours()+(mm?':'+String(mm).padStart(2,'0'):'')};"
    "const a=tr.find(x=>x[1]===dst),b=tr.find(x=>x[1]===std);if(!a||!b)return tz;"
    "return tz+'DST'+(dst-std===60?'':f(dst))+','+r(a)+','+r(b)}"
    "</script></body></html>";

static esp_err_t page(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html");
    {  // (the town he knows already, filled in)
        char town[48] = {0}, esc[160];
        float lat, lon;
        store_get_place(&lat, &lon, town, sizeof(town));
        html_escape(town, esc, sizeof(esc));
        const char* at = strstr(kPageTop, "%TOWN%");
        httpd_resp_send_chunk(req, kPageTop, at - kPageTop);
        if (esc[0]) httpd_resp_send_chunk(req, esc, HTTPD_RESP_USE_STRLEN);  // (an empty chunk would end the page)
        httpd_resp_send_chunk(req, at + 6, HTTPD_RESP_USE_STRLEN);
    }
    store_wifi_t known[STORE_WIFI_MAX];
    const int nk = store_get_wifis(known);
    char row[460], name[120];
    for (int i = 0; i < s_n_nets; i++) {
        html_escape(s_nets[i], name, sizeof(name));
        bool saved = false;
        for (int k = 0; k < nk; k++) saved |= !strcmp(known[k].ssid, s_nets[i]);
        const int bars = s_net_rssi[i] > -55 ? 3 : s_net_rssi[i] > -70 ? 2 : 1;  // signal dots, in dBm
        snprintf(row, sizeof(row), "<label class=n><span><input type=radio name=pick value=\"%s\"%s>%s</span><small>%s%s</small></label>",
                 name, i == 0 ? " checked" : "", name, saved ? "saved &nbsp;" : "",
                 bars == 3 ? "&#9679;&#9679;&#9679;" : bars == 2 ? "&#9679;&#9679;&#9675;" : "&#9679;&#9675;&#9675;");
        httpd_resp_send_chunk(req, row, HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_chunk(req, kPageEnd, HTTPD_RESP_USE_STRLEN);
    return httpd_resp_send_chunk(req, NULL, 0);
}

// Anything else a phone asks for (its "is there internet?" checks, mostly) gets redirected to the
// page. That failed check is what makes the phone pop the page up by itself.
static esp_err_t redirect(httpd_req_t* req) {
    if (!strcmp(req->uri, "/")) return page(req);
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    return httpd_resp_send(req, NULL, 0);
}

static void url_decode(char* s) {
    char* o = s;
    for (; *s; s++) {
        if (*s == '+') {
            *o++ = ' ';
        } else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            const char h[3] = {s[1], s[2], 0};
            *o++ = (char)strtol(h, NULL, 16);
            s += 2;
        } else {
            *o++ = *s;
        }
    }
    *o = 0;
}

static void form_field(const char* body, const char* key, char* out, size_t n) {
    out[0] = 0;
    const size_t kl = strlen(key);
    for (const char* p = body; p && *p;) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            const char* v = p + kl + 1;
            const char* e = strchr(v, '&');
            size_t len = e ? (size_t)(e - v) : strlen(v);
            if (len >= n) len = n - 1;
            memcpy(out, v, len);
            out[len] = 0;
            url_decode(out);
            return;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
}

static esp_err_t save(httpd_req_t* req) {
    static char body[1024];
    const int n = req->content_len < (int)sizeof(body) - 1 ? req->content_len : (int)sizeof(body) - 1;
    int got = 0;
    while (got < n) {
        const int r = httpd_req_recv(req, body + got, n - got);
        if (r <= 0) return ESP_FAIL;
        got += r;
    }
    body[got] = 0;
    char pick[33];
    form_field(body, "pick", pick, sizeof(pick));
    form_field(body, "ssid", s_new_ssid, sizeof(s_new_ssid));
    if (pick[0]) strlcpy(s_new_ssid, pick, sizeof(s_new_ssid));
    form_field(body, "pass", s_new_pass, sizeof(s_new_pass));
    form_field(body, "tz", s_new_tz, sizeof(s_new_tz));
    form_field(body, "town", s_new_town, sizeof(s_new_town));
    form_field(body, "zone", s_new_zone, sizeof(s_new_zone));
    if (!s_new_pass[0]) {  // (blank: the password of a network he knows already)
        store_wifi_t known[STORE_WIFI_MAX];
        const int nk = store_get_wifis(known);
        for (int k = 0; k < nk; k++)
            if (!strcmp(known[k].ssid, s_new_ssid)) strlcpy(s_new_pass, known[k].pass, sizeof(s_new_pass));
    }
    httpd_resp_set_type(req, "text/html");
    char name[120], msg[640];
    html_escape(s_new_ssid, name, sizeof(name));
    snprintf(msg, sizeof(msg),
             "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
             "<body style='font-family:system-ui;background:#0b0b10;color:#eee;padding:24px'><h2>Joining %s</h2>"
             "<p>Watch Hex: he shows you the time once he's on, and triple-press BOOT for the weather. You can close this.</p></body>",
             name);
    httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
    if (s_new_ssid[0]) xEventGroupSetBits(s_ev, EV_SAVED);
    return ESP_OK;
}

// ---------------------------------------------- a DNS that points everything at him
//
// The smallest DNS server that works: every query gets one A record, 192.168.4.1 (the access
// point's address), with a 60 s lifetime. It turns the query packet into the answer in place.

static volatile bool s_dns_run;

static void dns_task(void* arg) {
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in addr = {.sin_family = AF_INET, .sin_port = htons(53), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (sock < 0 || bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        if (sock >= 0) close(sock);
        vTaskDelete(NULL);
        return;
    }
    struct timeval tv = {.tv_sec = 1};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    static uint8_t buf[512];
    while (s_dns_run) {
        struct sockaddr_in from;
        socklen_t fl = sizeof(from);
        const int n = recvfrom(sock, buf, sizeof(buf) - 16, 0, (struct sockaddr*)&from, &fl);
        if (n < 12) continue;
        int q = 12;  // skip the header, then the question's name, then its type and class
        while (q < n && buf[q]) q += buf[q] + 1;
        q += 5;
        if (q > n) continue;
        buf[2] = 0x81, buf[3] = 0x80;  // flags: a response, recursion available, no error
        buf[6] = 0, buf[7] = 1;        // one answer (and no authority or additional records)
        buf[8] = buf[9] = buf[10] = buf[11] = 0;
        static const uint8_t ans[] = {0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 192, 168, 4, 1};
        memcpy(buf + q, ans, sizeof(ans));
        sendto(sock, buf, q + sizeof(ans), 0, (struct sockaddr*)&from, fl);
    }
    close(sock);
    vTaskDelete(NULL);
}

// ------------------------------------------------------------------ setup

static int cmp_rssi(const void* a, const void* b) {
    return ((const wifi_ap_record_t*)b)->rssi - ((const wifi_ap_record_t*)a)->rssi;
}

static void scan_networks(void) {
    s_n_nets = 0;
    if (esp_wifi_start() != ESP_OK || esp_wifi_scan_start(NULL, true) != ESP_OK) return;
    uint16_t n = 24;
    static wifi_ap_record_t recs[24];
    if (esp_wifi_scan_get_ap_records(&n, recs) != ESP_OK) return;
    qsort(recs, n, sizeof(recs[0]), cmp_rssi);
    for (int i = 0; i < n && s_n_nets < MAX_NETS; i++) {
        const char* name = (const char*)recs[i].ssid;
        if (!name[0]) continue;
        bool dup = false;
        for (int k = 0; k < s_n_nets; k++) dup |= !strcmp(s_nets[k], name);
        if (dup) continue;
        strlcpy(s_nets[s_n_nets], name, sizeof(s_nets[0]));
        s_net_rssi[s_n_nets++] = recs[i].rssi;
    }
}

static void run_setup(void) {
    if (!wifi_on(WIFI_MODE_APSTA)) {
        s_result = -1;
        return;
    }
    scan_networks();
    // His own network: "Hex-" plus the last two bytes of his MAC address, so two Hexes in one room
    // don't clash. A fresh 8-letter password every time (no 0/o, 1/l/i, so it's easy to type).
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), "Hex-%02X%02X", mac[4], mac[5]);
    static const char kChars[] = "abcdefghjkmnpqrstuvwxyz23456789";
    for (int i = 0; i < 8; i++) s_ap_pass[i] = kChars[esp_random() % (sizeof(kChars) - 1)];
    s_ap_pass[8] = 0;
    snprintf(s_qr, sizeof(s_qr), "WIFI:T:WPA;S:%s;P:%s;;", s_ap_ssid, s_ap_pass);
    wifi_config_t ap = {0};
    strlcpy((char*)ap.ap.ssid, s_ap_ssid, sizeof(ap.ap.ssid));
    strlcpy((char*)ap.ap.password, s_ap_pass, sizeof(ap.ap.password));
    ap.ap.ssid_len = strlen(s_ap_ssid);
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.max_connection = 2;
    ap.ap.channel = 1;
    esp_wifi_set_config(WIFI_IF_AP, &ap);

    httpd_handle_t http = NULL;
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.uri_match_fn = httpd_uri_match_wildcard;
    hc.max_uri_handlers = 4;
    hc.stack_size = 6144;
    if (httpd_start(&http, &hc) == ESP_OK) {
        const httpd_uri_t s = {.uri = "/save", .method = HTTP_POST, .handler = save};
        const httpd_uri_t any = {.uri = "/*", .method = HTTP_GET, .handler = redirect};
        httpd_register_uri_handler(http, &s);
        httpd_register_uri_handler(http, &any);
    }
    s_dns_run = true;
    xTaskCreatePinnedToCore(dns_task, "dns", 3072, NULL, 3, NULL, 0);
    ESP_LOGI(TAG, "setup: his network is %s (%d networks seen)", s_ap_ssid, s_n_nets);
    s_state = WIFI_SETUP_SHOWING;

    xEventGroupClearBits(s_ev, EV_SAVED | EV_CANCEL);
    const EventBits_t b = xEventGroupWaitBits(s_ev, EV_SAVED | EV_CANCEL, pdTRUE, pdFALSE, pdMS_TO_TICKS(SETUP_FOR_S * 1000));
    vTaskDelay(pdMS_TO_TICKS(800));  // let the "Joining" page reach the phone before the AP goes
    s_dns_run = false;
    if (http) httpd_stop(http);
    if (!(b & EV_SAVED)) {
        ESP_LOGI(TAG, "setup: %s", b & EV_CANCEL ? "cancelled" : "timed out");
        wifi_off();
        s_state = WIFI_SETUP_OFF;
        return;
    }
    s_state = WIFI_SETUP_JOINING;
    ESP_LOGI(TAG, "setup: trying \"%s\"", s_new_ssid);
    wifi_off();  // his access point goes, and Wi-Fi starts again from scratch as a plain station
    bool ok = wifi_on(WIFI_MODE_STA) && join(s_new_ssid, s_new_pass);
    if (ok) {
        store_add_wifi(s_new_ssid, s_new_pass);
        ok = fetch_time(s_new_tz, true);  // (he shows you the time)
        if (s_new_town[0]) find_town(s_new_town, s_new_zone);
        fetch_weather();
    }
    wifi_off();
    s_result = ok ? 1 : -1;
    s_state = WIFI_SETUP_OFF;
    ESP_LOGI(TAG, "setup: %s", ok ? "joined, and the time's set" : "couldn't join");
}

// ------------------------------------------------------------------ the task

static void wifi_task(void* arg) {
    vTaskDelay(pdMS_TO_TICKS(4000));  // (start-up first)
    int64_t next_time = esp_timer_get_time(), next_wx = next_time;
    int away = 0;  // tries in a row without one of its networks near (at school: it backs off)
    for (;;) {
        int64_t now = esp_timer_get_time();
        float lat, lon;
        const bool place = store_get_place(&lat, &lon, NULL, 0);
        const bool time = now >= next_time, wx = place && now >= next_wx;
        if (time || wx) {
            const bool home = session(time, !wallclock_valid(), wx);  // (it shows you the time if it didn't know it)
            away = home ? 0 : away + 1;
            now = esp_timer_get_time();
            if (time) next_time = now + (int64_t)SYNC_EVERY_S * 1000000;
            // (none of its networks about: half an hour, then an hour, then every two: each try is the radio
            // on and a scan, for nothing)
            const int64_t every = (int64_t)WEATHER_EVERY_S * (away <= 1 ? 1 : away == 2 ? 2 : 4);
            if (wx || !place) next_wx = now + every * 1000000;
            if (!home && time) next_time = now + every * 1000000;  // (the time: tried again when the weather is)
        }
        const int64_t next = place && next_wx < next_time ? next_wx : next_time;
        const int64_t wait_ms = (next - esp_timer_get_time()) / 1000;
        const EventBits_t b = xEventGroupWaitBits(s_ev, EV_SETUP, pdTRUE, pdFALSE,
                                                  pdMS_TO_TICKS(wait_ms > 0 ? (wait_ms < 3600000 ? wait_ms : 3600000) : 1));
        if (b & EV_SETUP) run_setup();
    }
}

void wifi_time_start(void) {
    s_ev = xEventGroupCreate();
    if (!s_ev || esp_netif_init() != ESP_OK) return;
    esp_event_loop_create_default();
    s_sta = esp_netif_create_default_wifi_sta();
    s_ap = esp_netif_create_default_wifi_ap();
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, NULL);
    xTaskCreatePinnedToCore(wifi_task, "wifi", 4096, NULL, 2, NULL, 0);
}

void wifi_setup_begin(void) {
    if (s_ev && s_state == WIFI_SETUP_OFF) xEventGroupSetBits(s_ev, EV_SETUP);
}

void wifi_setup_cancel(void) {
    if (s_ev) xEventGroupSetBits(s_ev, EV_CANCEL);
}

wifi_setup_t wifi_setup_state(void) { return s_state; }
const char* wifi_setup_qr(void) { return s_qr; }

bool wifi_weather_take(int* kind, float* temp_c, int* is_day) {
    if (!s_wx_new) return false;
    s_wx_new = false;
    *kind = s_wx_kind, *temp_c = s_wx_temp, *is_day = s_wx_day;
    return true;
}

int wifi_setup_result(void) {
    const int r = s_result;
    s_result = 0;
    return r;
}

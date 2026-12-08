/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Wi-Fi access point and HTTP configuration server. The server runs on core 1; changes go through pdx_cfg_set(),
 * with the same checks as the SET command of the serial port. */
#include "web_ui.h"

#include <stdio.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "led_status.h"
#include "chip_temp.h"
#include <math.h>
#include "media_store.h"
#include "rf_s3.h"
#include "tele_cfg.h"
#include "station_seq.h"
#include "xtal_cal.h"
#include "esp_heap_caps.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "ext_cfg.h"
#include "pdx_time.h"
#include "qso_auto.h"
#include "sd_store.h"
#include <stdlib.h>
#include <strings.h>

#if CONFIG_PDX_BOARD_XIAO_S3
#define NOCAM_JSON "true"            /* la pagina nasconde le voci della camera */
#else
#define NOCAM_JSON "false"
#endif

extern const char index_html_start[] asm("_binary_index_html_gz_start");   /* pagina compressa (gzip) */
extern const char index_html_end[] asm("_binary_index_html_gz_end");

static pdx_cfg_t *cfg;
static const char *fw;
static httpd_handle_t server;
static SemaphoreHandle_t cfg_mutex;
static volatile bool start_request, client_seen;
static bool radio_dirty;                     /* l'access point è stato acceso dall'avvio: la PHY non è più quella collaudata */
static char mode_text[48] = "configurazione";
/* Wi-Fi cliente (30/11): rete fissa a TX ferma, con ripiego sull'access point */
static bool sta_mode;                         /* il server gira sulla rete fissa (non sull'access point) */
static volatile bool sta_got_ip;
static char sta_ip[16];
static esp_netif_t *sta_netif;
static bool sntp_on;
static volatile int64_t last_access_us;       /* ultima richiesta alla pagina (pause con il Wi-Fi cliente) */
const char *(*pdx_web_extra_status)(void);   /* da main.c: stato del Parrot Muto, slot e QSO in JSON */
/* buffer delle risposte JSON in PSRAM (la RAM statica interna deve restare sotto 0x3FCC0000, vedi s2rx): il server ha
 * un solo task, quindi un'area sola basta per tutti i gestori */
static struct { char c[3400], b[6400], body[3400], errs[400], out[3900], x[1600]; } *wb;
static int wifi_rssi(void);
static bool sta_connect(void);
void pdx_cfg_lock(void) { if (cfg_mutex) xSemaphoreTake(cfg_mutex, portMAX_DELAY); }
void pdx_cfg_unlock(void) { if (cfg_mutex) xSemaphoreGive(cfg_mutex); }

void pdx_web_init(pdx_cfg_t *c, const char *fw_version)
{
    cfg = c;
    fw = fw_version;
    if (!cfg_mutex) cfg_mutex = xSemaphoreCreateMutex();
}

void pdx_web_set_mode(const char *mode) { snprintf(mode_text, sizeof(mode_text), "%s", mode); }

bool pdx_web_take_start_request(void)
{
    const bool r = start_request;
    start_request = false;
    return r;
}

bool pdx_web_seen_client(void) { return client_seen; }
int pdx_web_clients(void)
{
    if (!pdx_web_running()) return 0;
    wifi_sta_list_t l;
    return esp_wifi_ap_get_sta_list(&l) == ESP_OK ? l.num : 0;
}
bool pdx_web_radio_dirty(void) { return radio_dirty; }
void pdx_web_mark_radio_dirty(void) { radio_dirty = true; }
bool pdx_web_running(void) { return server != NULL; }
bool pdx_web_sta(void) { return server != NULL && sta_mode; }
const char *pdx_web_ip(void) { return sta_mode ? sta_ip : "192.168.4.1"; }
int64_t pdx_web_last_access_us(void) { return last_access_us; }

/* ------------------------------------------------------------ responses */

static int cfg_json(char *b, size_t n)
{
    static const char *const src[] = {"std", "video", "image", "live", "sd"};
    bool inv;
    const uint64_t fin = pdx_cfg_final_khz(cfg, cfg->freq_khz, &inv);
    return snprintf(b, n,
                    "{\"auto\":%d,\"freq\":%.3f,\"fec\":\"%s\",\"amp\":%d,\"level\":%.1f,\"dci\":%d,\"dcq\":%d,\"mono\":%u,"
                    "\"monosrc\":\"%s\",\"cam\":%u,\"cammode\":\"%s\",\"pipbg\":\"%s\",\"ovl\":%d,\"pause\":%u,"
                    "\"wait\":%u,\"call\":\"%s\",\"lo\":%.3f,\"xvtr\":\"%s\",\"final\":%.3f,\"inv\":%d,\"led\":\"%s\",\"telem\":%d,\"loc\":\"%s\",\"sr\":%u,\"camh\":%d,\"camv\":%d,\"parrot\":%d,\"preply\":%u,\"pstab\":%u}",
                    cfg->auto_tx, cfg->freq_khz / 1000.0, cfg->fec, cfg->amp, pdx_amp_to_level(cfg->amp), cfg->dci, cfg->dcq, cfg->mono_s,
                    src[cfg->mono_src % PDX_MONO_N], cfg->cam_s, cfg->cam_mode == PDX_CAMMODE_PIP ? "pip" : "full",
                    cfg->pip_bg ? "image" : "std", cfg->ovl, cfg->pause_s, cfg->boot_wait_s, cfg->callsign, cfg->lo_khz / 1000.0,
                    cfg->xvtr == PDX_XVTR_DIFF ? "diff" : "sum", fin / 1000.0, inv,
                    cfg->led == PDX_LED_OFF ? "off" : cfg->led == PDX_LED_MIN ? "min" : "normal", cfg->telem, cfg->locator, (unsigned)(pdx_cfg_sr(cfg) / 1000u),
                    (cfg->cam_flip & PDX_CAMFLIP_H) ? 1 : 0, (cfg->cam_flip & PDX_CAMFLIP_V) ? 1 : 0, cfg->parrot_on,
                    cfg->parrot_reply, cfg->parrot_stab);
}

/* configurazione del beacon con il telecontrollo dentro: {...,"tele":{...}} */
static int cfg_tele_json(char *b, size_t n)
{
    int k = cfg_json(b, n);
    if (k <= 0 || (size_t)k + 16 >= n) return k;
    k--;                                                      /* via la graffa finale */
    k += snprintf(b + k, n - k, ",\"tele\":");
    k += pdx_tele_json(b + k, (unsigned)(n - k - 2));
    if ((size_t)k + 16 < n) {
        k += snprintf(b + k, n - k, ",\"seq\":");
        k += pdx_seq_json(b + k, (unsigned)(n - k - 2));
    }
    if ((size_t)k + 16 < n) {
        k += snprintf(b + k, n - k, ",\"xtal\":");
        k += pdx_xtal_json(b + k, (unsigned)(n - k - 2));
    }
    if ((size_t)k + 16 < n) {
        k += snprintf(b + k, n - k, ",\"ext\":");
        k += pdx_ext_json(b + k, (unsigned)(n - k - 2));
    }
    k += snprintf(b + k, n - k, "}");
    return k;
}

static esp_err_t send_json(httpd_req_t *r, const char *s)
{
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, s);
}

static esp_err_t h_index(httpd_req_t *r)
{
    client_seen = true;
    last_access_us = esp_timer_get_time();
    pdx_led_activity();
    httpd_resp_set_type(r, "text/html; charset=utf-8");
    httpd_resp_set_hdr(r, "Content-Encoding", "gzip");
    return httpd_resp_send(r, index_html_start, index_html_end - index_html_start);
}

static esp_err_t h_status(httpd_req_t *r)
{
    client_seen = true;          /* niente last_access_us: lo stato chiesto ogni 5 s non deve allungare la pausa */
    pdx_led_activity();
    char *c = wb->c, *b = wb->b;
    char md[4][96];
    pdx_cfg_lock();
    cfg_tele_json(c, sizeof(wb->c));
    pdx_cfg_unlock();
    for (int m = 0; m < 4; m++) pdx_media_describe((pdx_media_t)m, md[m], sizeof(md[m]));
    uint32_t cam_n = 0;
    const char *cam_why = pdx_cam_last_error(&cam_n);     /* testi fissi del firmware: niente virgolette */
    char cam_js[64];
    if (cam_why) snprintf(cam_js, sizeof(cam_js), "{\"why\":\"%s\",\"n\":%u}", cam_why, (unsigned)cam_n);
    else snprintf(cam_js, sizeof(cam_js), "null");
    /* 30/11: rete, ora/GPS, stato di Parrot Muto, slot e QSO */
    char *x = wb->x;
    int xk = snprintf(x, sizeof(wb->x), "{\"net\":{\"mode\":\"%s\",\"ip\":\"%s\",\"rssi\":%d},\"time\":", sta_mode ? "sta" : "ap",
                      pdx_web_ip(), sta_mode ? wifi_rssi() : 0);
    xk += pdx_time_json(x + xk, sizeof(wb->x) - xk - 2);
    const char *ex = pdx_web_extra_status ? pdx_web_extra_status() : NULL;
    if (ex && (size_t)xk + strlen(ex) + 12 < sizeof(wb->x)) xk += snprintf(x + xk, sizeof(wb->x) - xk, ",\"run\":%s", ex);
    snprintf(x + xk, sizeof(wb->x) - xk, "}");
    const int nb = snprintf(b, sizeof(wb->b),
             "{\"fw\":\"%s\",\"mode\":\"%s\",\"uptime\":%lld,\"cfg\":%s,"
             "\"media\":{\"es_std\":\"%s\",\"es_usr\":\"%s\",\"img_std\":\"%s\",\"img_usr\":\"%s\","
             "\"es_usr_ok\":%s,\"img_usr_ok\":%s,\"es_max\":%u},\"fmin\":%u,\"fmax\":%u,\"ampmax\":%d,\"temp\":%.1f,\"qso\":%s,\"nocam\":%s,"
             "\"camerr\":%s,\"x\":%s}",
             fw, mode_text, (long long)(esp_timer_get_time() / 1000000), c, md[0], md[1], md[2], md[3],
             pdx_media_map(PDX_MEDIA_ES_USR, NULL) ? "true" : "false",
             pdx_media_map(PDX_MEDIA_IMG_USR, NULL) ? "true" : "false", (unsigned)PDX_ES_USR_SIZE,
             (unsigned)(PDX_RF_FMIN_KHZ / 1000), (unsigned)(PDX_RF_FMAX_KHZ / 1000), PDX_RF_AMP_MAX,
             isnan(pdx_temp_read()) ? -99.0 : pdx_temp_read(), pdx_parrot_json(),
             NOCAM_JSON, cam_js, x);
    if (nb >= (int)sizeof(wb->b)) printf("WEB stato troncato (%d byte)\n", nb);
    return send_json(r, b);
}

static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && s[1] && s[2]) {
            char hx[3] = {s[1], s[2], 0};
            *o++ = (char)strtol(hx, NULL, 16);
            s += 2;
        } else *o++ = *s;
    }
    *o = 0;
}

/* POST /api/set  body "key=value&key=value" (urlencoded form) */
static esp_err_t h_set(httpd_req_t *r)
{
    client_seen = true;
    char *body = wb->body;                                    /* 21 canali + 10 nominativi + 6 frequenze */
    const int len = r->content_len < (int)sizeof(wb->body) - 1 ? r->content_len : (int)sizeof(wb->body) - 1;
    int got = 0;
    while (got < len) {
        const int k = httpd_req_recv(r, body + got, len - got);
        if (k <= 0) return ESP_FAIL;
        got += k;
    }
    body[got] = 0;
    char *errs = wb->errs, *c = wb->c, *out = wb->out;
    errs[0] = 0;
    pdx_cfg_lock();
    for (char *save = NULL, *kv = strtok_r(body, "&", &save); kv; kv = strtok_r(NULL, "&", &save)) {
        char *eq = strchr(kv, '=');
        if (!eq) continue;
        *eq = 0;
        char *key = kv, *val = eq + 1;
        url_decode(key);
        url_decode(val);
        if (!strcmp(key, "appass") && !*val) continue;        /* campo password vuoto = invariata */
        if (!strcmp(key, "tpin") && !*val) continue;          /* PIN vuoto = invariato ("-" lo toglie) */
        if (!strcmp(key, "wspass") && !*val) continue;        /* password della rete fissa vuota = invariata */
        const char *why = pdx_xtal_key(key) ? pdx_xtal_set(key, val) : pdx_seq_key(key) ? pdx_seq_set(key, val)
                        : pdx_tele_key(key) ? pdx_tele_set(key, val) : pdx_ext_key(key) ? pdx_ext_set(key, val)
                        : pdx_cfg_set(cfg, key, val);
        if (why) {
            const size_t n = strlen(errs);
            snprintf(errs + n, sizeof(wb->errs) - n, "%s\"%s: %s\"", n ? "," : "", key, why);
        }
    }
    cfg_tele_json(c, sizeof(wb->c));
    pdx_cfg_unlock();
    snprintf(out, sizeof(wb->out), "{\"ok\":%s,\"errors\":[%s],\"cfg\":%s}", errs[0] ? "false" : "true", errs, c);
    if (errs[0]) pdx_led_activity(); else pdx_led_confirm();      /* giallo lento: parametri applicati */
    return send_json(r, out);
}

static esp_err_t h_save(httpd_req_t *r)
{
    pdx_cfg_lock();
    const bool ok = pdx_cfg_save(cfg) && pdx_tele_save() && pdx_seq_save() && pdx_xtal_save() && pdx_ext_save();
    pdx_cfg_unlock();
    if (ok) pdx_led_confirm(); else pdx_led_activity();
    return send_json(r, ok ? "{\"ok\":true,\"msg\":\"configuration saved\"}" : "{\"ok\":false,\"msg\":\"NVS error\"}");
}

static esp_err_t h_defaults(httpd_req_t *r)
{
    pdx_cfg_lock();
    char pass[sizeof(cfg->ap_pass)];
    strcpy(pass, cfg->ap_pass);                              /* the password stays: access is not lost */
    pdx_cfg_defaults(cfg);
    strcpy(cfg->ap_pass, pass);
    char calls[PDX_TELE_CALLS][12];                         /* anche i nominativi autorizzati restano */
    memcpy(calls, pdx_tele.calls, sizeof(calls));
    pdx_tele_defaults(&pdx_tele);
    memcpy(pdx_tele.calls, calls, sizeof(calls));
    pdx_ext_t ex;                                           /* rete fissa e scaletta restano: non si perde l'accesso */
    pdx_ext_defaults(&ex);
    ex.sta_on = pdx_ext.sta_on;
    memcpy(ex.sta_ssid, pdx_ext.sta_ssid, sizeof(ex.sta_ssid));
    memcpy(ex.sta_pass, pdx_ext.sta_pass, sizeof(ex.sta_pass));
    ex.sd_n = pdx_ext.sd_n;
    memcpy(ex.sd, pdx_ext.sd, sizeof(ex.sd));
    pdx_ext = ex;
    pdx_cfg_unlock();
    return send_json(r, "{\"ok\":true,\"msg\":\"default values (not saved yet)\"}");
}

/* file type from the query: ?kind=video | ?kind=image */
static bool query_kind(httpd_req_t *r, pdx_media_t *m)
{
    char q[32], v[8];
    if (httpd_req_get_url_query_str(r, q, sizeof(q)) != ESP_OK || httpd_query_key_value(q, "kind", v, sizeof(v)) != ESP_OK)
        return false;
    if (!strcmp(v, "video")) *m = PDX_MEDIA_ES_USR;
    else if (!strcmp(v, "image")) *m = PDX_MEDIA_IMG_USR;
    else return false;
    return true;
}

static esp_err_t media_reply(httpd_req_t *r, pdx_media_t m, const char *err)
{
    char d[96], out[200];
    if (err) snprintf(out, sizeof(out), "{\"ok\":false,\"msg\":\"%s\"}", err);
    else {
        pdx_media_describe(m, d, sizeof(d));
        snprintf(out, sizeof(out), "{\"ok\":true,\"msg\":\"loaded: %s\"}", d);
    }
    return send_json(r, out);
}

/* POST /api/upload?kind=video|image, body = binary file (PDXES001 from the PC, PDXIMG01 prepared by the page) */
static esp_err_t h_upload(httpd_req_t *r)
{
    client_seen = true;
    pdx_led_activity();
    pdx_media_t m;
    if (!query_kind(r, &m)) return send_json(r, "{\"ok\":false,\"msg\":\"kind=video|image\"}");
    const char *e = pdx_media_write_begin(m, (uint32_t)r->content_len);
    static uint8_t buf[2048];
    for (int left = r->content_len; !e && left > 0;) {
        const int k = httpd_req_recv(r, (char *)buf, left < (int)sizeof(buf) ? left : (int)sizeof(buf));
        if (k == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (k <= 0) { e = "connection interrupted"; break; }
        e = pdx_media_write(buf, (uint32_t)k);
        left -= k;
    }
    const char *e2 = pdx_media_write_end();
    if (!e) e = e2;
    if (e) pdx_media_erase_user(m);                  /* a half file must not remain in flash */
    return media_reply(r, m, e);
}

/* POST /api/erase?kind=video|image: erases a custom file (the standard ones cannot be erased) */
static esp_err_t h_erase(httpd_req_t *r)
{
    pdx_media_t m;
    if (!query_kind(r, &m)) return send_json(r, "{\"ok\":false,\"msg\":\"kind=video|image\"}");
    const char *e = pdx_media_erase_user(m);
    return send_json(r, e ? "{\"ok\":false,\"msg\":\"erase failed\"}"
                          : "{\"ok\":true,\"msg\":\"custom file erased\"}");
}

/* POST /api/seqtest: prova dei relè SENZA RF (TX 2 s, poi RX). Il server web gira solo a TX ferma. */
static esp_err_t h_seqtest(httpd_req_t *r)
{
    if (!pdx_seq.on) return send_json(r, "{\"ok\":false,\"msg\":\"sequencer spento\"}");
    pdx_seq_tx();
    vTaskDelay(pdMS_TO_TICKS(2000));
    pdx_seq_rx_now();
    return send_json(r, "{\"ok\":true,\"msg\":\"prova dei relè eseguita\"}");
}

/* POST /api/telesafe: la configurazione applicata diventa quella "sicura" del canale SAFE (salvata subito in NVS) */
static esp_err_t h_telesafe(httpd_req_t *r)
{
    client_seen = true;
    pdx_cfg_lock();
    const bool ok = pdx_tele_safe_store(cfg);
    pdx_cfg_unlock();
    if (ok) pdx_led_confirm(); else pdx_led_activity();
    return send_json(r, ok ? "{\"ok\":true,\"msg\":\"configurazione sicura salvata\"}" : "{\"ok\":false,\"msg\":\"errore NVS\"}");
}

/* ------------------------------------------------------------ microSD e QSO (30/11) */

/* valore di una chiave della query, decodificato (%xx e +) */
static bool query_val(httpd_req_t *r, const char *key, char *out, size_t n)
{
    char q[200];
    if (httpd_req_get_url_query_str(r, q, sizeof(q)) != ESP_OK || httpd_query_key_value(q, key, out, n) != ESP_OK)
        return false;
    url_decode(out);
    return true;
}

/* GET /api/sd: scheda, spazio, file di /beacon */
static esp_err_t h_sd(httpd_req_t *r)
{
    client_seen = true;
    last_access_us = esp_timer_get_time();
    char *b = heap_caps_malloc(8192, MALLOC_CAP_SPIRAM);
    if (!b) return send_json(r, "{\"ok\":false,\"why\":\"memoria\",\"files\":[]}");
    pdx_sd_json(b, 8192);
    const esp_err_t e = send_json(r, b);
    heap_caps_free(b);
    return e;
}

/* POST /api/sdupload?name=<file.bin>, corpo = file .bin dello Studio: scritto in /beacon (temporaneo, verificato,
 * poi rinominato; stesso nome = sostituito) */
static esp_err_t h_sdupload(httpd_req_t *r)
{
    client_seen = true;
    pdx_led_activity();
    char name[64];
    if (!query_val(r, "name", name, sizeof(name))) return send_json(r, "{\"ok\":false,\"msg\":\"name=<file.bin>\"}");
    const int64_t t0 = esp_timer_get_time();
    const char *e = pdx_sd_write_begin(name, (uint32_t)r->content_len);
    static uint8_t *buf;
    if (!e && !buf) buf = heap_caps_malloc(8192, MALLOC_CAP_SPIRAM);
    if (!e && !buf) e = "memoria";
    bool ok = !e;
    for (int left = r->content_len; ok && left > 0;) {
        const int k = httpd_req_recv(r, (char *)buf, left < 8192 ? left : 8192);
        if (k == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (k <= 0) { e = "connessione interrotta"; ok = false; break; }
        e = pdx_sd_write(buf, (uint32_t)k);
        if (e) { ok = false; break; }
        left -= k;
        last_access_us = esp_timer_get_time();
    }
    char d[96] = "";
    if (!e || !ok) {
        const char *e2 = pdx_sd_write_end(ok, d, sizeof(d));
        if (!e) e = e2;
    }
    char out[256];
    if (e) snprintf(out, sizeof(out), "{\"ok\":false,\"msg\":\"%s\"}", e);
    else {
        const double s = (esp_timer_get_time() - t0) / 1e6;
        snprintf(out, sizeof(out), "{\"ok\":true,\"msg\":\"microSD: %s (%s), %.0f KB/s\"}", name, d,
                 s > 0 ? r->content_len / 1024.0 / s : 0.0);
        printf("WEB microSD caricato %s (%u byte in %.1f s)\n", name, (unsigned)r->content_len, s);
    }
    return send_json(r, out);
}

/* POST /api/sddel?name=<file.bin> */
static esp_err_t h_sddel(httpd_req_t *r)
{
    char name[64];
    if (!query_val(r, "name", name, sizeof(name))) return send_json(r, "{\"ok\":false,\"msg\":\"name=<file.bin>\"}");
    const char *e = pdx_sd_delete(name);
    return send_json(r, e ? "{\"ok\":false,\"msg\":\"cancellazione non riuscita\"}" : "{\"ok\":true,\"msg\":\"file cancellato dalla microSD\"}");
}

static esp_err_t h_qsolog(httpd_req_t *r)
{
    char *b = heap_caps_malloc(2048, MALLOC_CAP_SPIRAM);
    if (!b) return send_json(r, "[]");
    qso_log_json(b, 2048);
    const esp_err_t e = send_json(r, b);
    heap_caps_free(b);
    return e;
}

/* POST /api/time?ms=<unix ms>: ora del telefono/PC, usata solo se il beacon non ne ha una migliore (GPS, NTP) */
static esp_err_t h_time(httpd_req_t *r)
{
    char v[24];
    if (!query_val(r, "ms", v, sizeof(v))) return send_json(r, "{\"ok\":false}");
    const long long ms = atoll(v);
    if (ms < 1767225600000LL) return send_json(r, "{\"ok\":false}");    /* prima del 2026: orologio sbagliato */
    const int s = pdx_time_src();
    if (s == PDX_TSRC_GPS || s == PDX_TSRC_NTP || (s == PDX_TSRC_CARRY && pdx_time_age_s() >= 0 && pdx_time_age_s() < 3600))
        return send_json(r, "{\"ok\":true,\"used\":false}");
    pdx_time_set(ms * 1000, esp_timer_get_time(), PDX_TSRC_WEB);
    printf("ORA dal browser della dashboard\n");
    return send_json(r, "{\"ok\":true,\"used\":true}");
}

static esp_err_t h_qsoclear(httpd_req_t *r)
{
    return send_json(r, qso_log_clear() ? "{\"ok\":true,\"msg\":\"registro dei QSO cancellato\"}"
                                        : "{\"ok\":false,\"msg\":\"errore NVS\"}");
}

/* ------------------------------------------------------------ Wi-Fi cliente (30/11) */

static int wifi_rssi(void)
{
    wifi_ap_record_t ap;
    return esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
}

static void on_sta_ev(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        snprintf(sta_ip, sizeof(sta_ip), IPSTR, IP2STR(&e->ip_info.ip));
        sta_got_ip = true;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        sta_got_ip = false;
        if (sta_mode || !server) esp_wifi_connect();      /* riprova (anche durante il primo collegamento) */
    }
}

static void on_ntp(struct timeval *tv)
{
    pdx_time_set((int64_t)tv->tv_sec * 1000000 + tv->tv_usec, esp_timer_get_time(), PDX_TSRC_NTP);
    char t[24];
    pdx_time_fmt(t, sizeof(t));
    printf("ORA da NTP: %s UTC\n", t);
}

/* collegamento alla rete fissa: true con l'indirizzo IP entro 15 s */
static bool sta_connect(void)
{
    static bool ev;
    if (!sta_netif) sta_netif = esp_netif_create_default_wifi_sta();
    if (!sta_netif) return false;
    if (!ev) {
        ev = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_sta_ev, NULL) == ESP_OK &&
             esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, on_sta_ev, NULL) == ESP_OK;
    }
    wifi_config_t sc = {0};
    char host[32];
    pdx_cfg_lock();
    memcpy(sc.sta.ssid, pdx_ext.sta_ssid, strnlen(pdx_ext.sta_ssid, sizeof(sc.sta.ssid)));   /* 32 byte, senza 0 se pieno */
    memcpy(sc.sta.password, pdx_ext.sta_pass, sizeof(sc.sta.password));
    sc.sta.password[sizeof(sc.sta.password) - 1] = 0;
    snprintf(host, sizeof(host), "%.15s-beacon", cfg->callsign);
    pdx_cfg_unlock();
    /* nome sulla rete (molti router lo mettono nel DNS: http://iz7pdx-b-beacon) */
    for (char *p = host; *p; p++) {
        if (*p >= 'A' && *p <= 'Z') *p += 32;
        else if (!((*p >= 'a' && *p <= 'z') || (*p >= '0' && *p <= '9'))) *p = '-';
    }
    esp_netif_set_hostname(sta_netif, host);
    sc.sta.threshold.authmode = pdx_ext.sta_pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    sc.sta.pmf_cfg.capable = true;
    sta_got_ip = false;
    radio_dirty = true;
    esp_wifi_set_promiscuous(false);
    esp_wifi_stop();
    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_set_config(WIFI_IF_STA, &sc) != ESP_OK ||
        esp_wifi_start() != ESP_OK || esp_wifi_connect() != ESP_OK) {
        printf("WEB ERR Wi-Fi cliente\n");
        esp_wifi_stop();
        return false;
    }
    printf("WEB collegamento alla rete \"%s\" come %s...\n", (char *)sc.sta.ssid, host);
    for (int i = 0; i < 150 && !sta_got_ip; i++) vTaskDelay(pdMS_TO_TICKS(100));
    if (!sta_got_ip) {
        esp_wifi_disconnect();
        esp_wifi_stop();
        return false;
    }
    /* ora da NTP (pool.ntp.org): serve agli slot sincronizzati quando manca il GPS */
    esp_sntp_config_t nc = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    nc.sync_cb = on_ntp;
    nc.wait_for_sync = false;
    if (!sntp_on && esp_netif_sntp_init(&nc) == ESP_OK) sntp_on = true;
    return true;
}

static esp_err_t h_start(httpd_req_t *r)
{
    pdx_led_activity();
    start_request = true;
    return send_json(r, "{\"ok\":true,\"msg\":\"beacon starting: the Wi-Fi switches off. Press BOOT to stop it.\"}");
}

/* ------------------------------------------------------------ access point and server */

/* a phone that connects to the access point counts as an open page: it cancels the automatic start and the resumption
 * of the cycle (06/11: the iPhone connected but the beacon restarted before the page opened) */
static void on_sta(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    if (id == WIFI_EVENT_AP_STACONNECTED) { client_seen = true; pdx_led_activity(); printf("WEB phone connected to the access point\n"); }
}

bool pdx_web_start(void)
{
    if (server) return true;
    if (!wb) wb = heap_caps_calloc(1, sizeof(*wb), MALLOC_CAP_SPIRAM);
    if (!wb) { printf("WEB ERR memoria\n"); return false; }
    sta_mode = false;
    pdx_cfg_lock();
    const bool want_sta = pdx_ext.sta_on && pdx_ext.sta_ssid[0];
    pdx_cfg_unlock();
    if (want_sta && sta_connect()) {
        sta_mode = true;
    } else {
    if (want_sta) printf("WEB rete fissa non raggiunta: access point di ripiego\n");
    wifi_config_t ap = {0};
    pdx_cfg_lock();
    snprintf((char *)ap.ap.ssid, sizeof(ap.ap.ssid), "%s-BEACON", cfg->callsign);
    snprintf((char *)ap.ap.password, sizeof(ap.ap.password), "%s", cfg->ap_pass);
    pdx_cfg_unlock();
    ap.ap.ssid_len = (uint8_t)strlen((char *)ap.ap.ssid);
    ap.ap.channel = 1;
    ap.ap.max_connection = 2;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.pmf_cfg.required = false;
    radio_dirty = true;
    static bool ev;
    if (!ev) ev = esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STACONNECTED, on_sta, NULL) == ESP_OK;
    esp_wifi_set_promiscuous(false);
    esp_wifi_stop();
    if (esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK || esp_wifi_set_config(WIFI_IF_AP, &ap) != ESP_OK ||
        esp_wifi_start() != ESP_OK) {
        printf("WEB ERR access point\n");
        pdx_rf_wifi_null();
        return false;
    }
    }
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.core_id = 1;
    hc.stack_size = 6144;
    hc.max_uri_handlers = 18;
    hc.recv_wait_timeout = 15;                                  /* la flash si cancella a blocchi durante il caricamento */
    hc.lru_purge_enable = true;
    if (httpd_start(&server, &hc) != ESP_OK) {
        printf("WEB ERR server\n");
        server = NULL;
        pdx_rf_wifi_null();
        return false;
    }
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_index},
        {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
        {.uri = "/api/set", .method = HTTP_POST, .handler = h_set},
        {.uri = "/api/save", .method = HTTP_POST, .handler = h_save},
        {.uri = "/api/defaults", .method = HTTP_POST, .handler = h_defaults},
        {.uri = "/api/start", .method = HTTP_POST, .handler = h_start},
        {.uri = "/api/upload", .method = HTTP_POST, .handler = h_upload},
        {.uri = "/api/erase", .method = HTTP_POST, .handler = h_erase},
        {.uri = "/api/telesafe", .method = HTTP_POST, .handler = h_telesafe},
        {.uri = "/api/seqtest", .method = HTTP_POST, .handler = h_seqtest},
        {.uri = "/api/sd", .method = HTTP_GET, .handler = h_sd},
        {.uri = "/api/sdupload", .method = HTTP_POST, .handler = h_sdupload},
        {.uri = "/api/sddel", .method = HTTP_POST, .handler = h_sddel},
        {.uri = "/api/qsolog", .method = HTTP_GET, .handler = h_qsolog},
        {.uri = "/api/qsoclear", .method = HTTP_POST, .handler = h_qsoclear},
        {.uri = "/api/time", .method = HTTP_POST, .handler = h_time},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) httpd_register_uri_handler(server, &uris[i]);
    client_seen = false;
    start_request = false;
    if (sta_mode) printf("WEB rete fissa \"%s\": pagina su http://%s\n", pdx_ext.sta_ssid, sta_ip);
    else printf("WEB access point attivo: http://192.168.4.1\n");
    return true;
}

void pdx_web_stop(void)
{
    if (!server) return;
    httpd_stop(server);
    server = NULL;
    if (sntp_on) { esp_netif_sntp_deinit(); sntp_on = false; }
    if (sta_mode) { esp_wifi_disconnect(); sta_mode = false; sta_got_ip = false; }
    pdx_rf_wifi_null();
    printf("WEB access point off (Wi-Fi in the modulator state)\n");
}

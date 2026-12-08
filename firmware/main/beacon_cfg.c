/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Beacon configuration (NVS, namespace "beacon", key "cfg") and autonomous cycle. */
#include "beacon_cfg.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "live_tx.h"
#include "media_store.h"
#include "led_status.h"
#include "chip_temp.h"
#include "cam_live.h"
#include "ext_cfg.h"
#include "sd_store.h"

#define NVS_NS  "beacon"
#define NVS_KEY "cfg"

static const uint32_t SR_TAB[PDX_SR_N] = {333000, 125000, 250000, 500000, 1000000, 40000, 50000, 66666, 100000};
uint32_t pdx_cfg_sr(const pdx_cfg_t *c) { return SR_TAB[c->sr_sel < PDX_SR_N ? c->sr_sel : PDX_SR_333]; }

/* 30/11: numeri decimali con la virgola o con il punto (la tastiera numerica del telefono in italiano ha solo la
 * virgola): come strtod, con ',' letta come '.' */
double pdx_strtod_dec(const char *s, char **end)
{
    char b[40];
    const size_t n = strlen(s);
    if (n >= sizeof(b)) return strtod(s, end);
    for (size_t i = 0; i <= n; i++) b[i] = s[i] == ',' ? '.' : s[i];
    char *e;
    const double v = strtod(b, &e);
    if (end) *end = (char *)s + (e - b);
    return v;
}

int pdx_level_to_amp(double db)
{
    if (db > 0.0 || db < PDX_LEVEL_MIN_DB) return -1;
    const int a = (int)(PDX_RF_AMP_MAX * pow(10.0, db / 20.0) + 0.5);
    return a < 1 ? 1 : a;
}

double pdx_amp_to_level(int amp) { return 20.0 * log10((double)amp / PDX_RF_AMP_MAX); }

int pdx_parse_amp(const char *s)
{
    char *e;
    const double v = pdx_strtod_dec(s, &e);
    if (e == s) return -1;
    const bool db = !strcasecmp(e, "db");
    if (*e && !db) return -1;
    if (db || v <= 0.0) return pdx_level_to_amp(v);
    return v >= 1.0 && v <= PDX_RF_AMP_MAX && v == (int)v ? (int)v : -1;
}

void pdx_cfg_defaults(pdx_cfg_t *c)
{
    /* 2375 MHz: DATV segment of the 13 cm band, away from multiples of the crystal clock (40 MHz) and of flash/PSRAM (80 MHz) */
    *c = (pdx_cfg_t){
        .version = PDX_CFG_VERSION, .auto_tx = 0, .freq_khz = 2375000, .amp = 200, .dci = 0, .dcq = 0,
        .mono_s = 60, .cam_s = 60, .pause_s = 0, .boot_wait_s = 30, .callsign = "NOCALL", .ap_pass = "beacon13cm",
        .mono_src = PDX_MONO_STD, .cam_mode = PDX_CAMMODE_PIP, .pip_bg = 0, .ovl = 1, .fec = "3/4",
        .lo_khz = 0, .xvtr = PDX_XVTR_SUM, .telem = 1,
        .locator = "",         /* no factory locator (like NOCALL): everyone sets their own */
        .parrot_on = 0, .parrot_reply = 60, .parrot_stab = 3,
    };
#if CONFIG_PDX_BOARD_XIAO_S3
    c->cam_s = 0;                                       /* XIAO: nessuna camera, solo monoscopio */
#endif
}

uint64_t pdx_cfg_final_khz(const pdx_cfg_t *c, uint32_t if_khz, bool *inverted)
{
    bool inv = false;
    uint64_t f = if_khz;
    if (c->lo_khz) {
        if (c->xvtr == PDX_XVTR_DIFF) {
            inv = c->lo_khz > if_khz;
            f = inv ? (uint64_t)c->lo_khz - if_khz : (uint64_t)if_khz - c->lo_khz;
        } else {
            f = (uint64_t)c->lo_khz + if_khz;
        }
    }
    if (inverted) *inverted = inv;
    return f;
}

const char *pdx_cfg_telemetry(const pdx_cfg_t *c, uint32_t cycle)
{
    if (!c->telem) return NULL;
    static char s[48];
    const float t = pdx_temp_read();
    const uint32_t up = (uint32_t)(esp_timer_get_time() / 60000000);
    char ts[12] = "TEMP --";
    if (!isnan(t)) snprintf(ts, sizeof(ts), "TEMP %dC", (int)lroundf(t));
    if (cycle) snprintf(s, sizeof(s), "%s  UP %uh%02um  CYCLE %u", ts, (unsigned)(up / 60), (unsigned)(up % 60), (unsigned)cycle);
    else snprintf(s, sizeof(s), "%s  UP %uh%02um", ts, (unsigned)(up / 60), (unsigned)(up % 60));
    return s;
}

const char *pdx_cfg_provider(const pdx_cfg_t *c, uint32_t if_khz)
{
    /* "BEACON 2375.000 MHz JN80PS": the locator also goes into the SDT, so the receiver shows it even with the
     * standard test card (precoded, without overlay) */
    static char s[40];
    snprintf(s, sizeof(s), "BEACON %.3f MHz%s%s", pdx_cfg_final_khz(c, if_khz, NULL) / 1000.0, c->locator[0] ? " " : "",
             c->locator);
    return s;
}

bool pdx_cfg_load(pdx_cfg_t *c)
{
    pdx_cfg_defaults(c);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    pdx_cfg_t tmp;
    size_t len = sizeof(tmp);
    const esp_err_t e = nvs_get_blob(h, NVS_KEY, &tmp, &len);
    nvs_close(h);
    if (e != ESP_OK) return false;
    /* previous versions: the saved structure only reaches the fields of that time (with the trailing padding), the
     * new fields take the default values */
    const size_t old_len = tmp.version == 2 ? offsetof(pdx_cfg_t, mono_src)
                         : tmp.version == 3 ? offsetof(pdx_cfg_t, lo_khz)
                         : tmp.version == 4 ? offsetof(pdx_cfg_t, locator)
                         : tmp.version == 5 ? offsetof(pdx_cfg_t, cam_flip) : 0;
    if (old_len && len == ((old_len + 3u) & ~(size_t)3u)) {
        pdx_cfg_t d;
        pdx_cfg_defaults(&d);
        memcpy((uint8_t *)&tmp + old_len, (const uint8_t *)&d + old_len, sizeof(tmp) - old_len);
        tmp.version = PDX_CFG_VERSION;
    } else if (len != sizeof(tmp) || tmp.version != PDX_CFG_VERSION) {
        return false;
    }
    tmp.fec[sizeof(tmp.fec) - 1] = 0;
    tmp.callsign[sizeof(tmp.callsign) - 1] = 0;
    tmp.ap_pass[sizeof(tmp.ap_pass) - 1] = 0;
    tmp.locator[sizeof(tmp.locator) - 1] = 0;
    /* the first v1.2.0-dev saved these bytes as zero (they were reserved) */
    if (tmp.parrot_reply < 10 || tmp.parrot_reply > 250) tmp.parrot_reply = 60;
    if (tmp.parrot_stab > 30) tmp.parrot_stab = 3;
#if CONFIG_PDX_BOARD_XIAO_S3
    tmp.cam_s = 0;
#endif
    *c = tmp;
    return true;
}

bool pdx_cfg_save(const pdx_cfg_t *c)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, NVS_KEY, c, sizeof(*c));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}

void pdx_cfg_print(const pdx_cfg_t *c)
{
    if (!strcmp(c->callsign, "NOCALL"))
        printf("ATTENZIONE nominativo non impostato (NOCALL): SET call <QRZ>, poi SAVE, prima di trasmettere\n");
    static const char *const src[] = {"STD", "VIDEO", "IMAGE", "LIVE", "SD"};
    bool inv;
    const uint64_t fin = pdx_cfg_final_khz(c, c->freq_khz, &inv);
    if (c->lo_khz)
        printf("CFG transverter: IF %.3f MHz, LO %.3f MHz, final %s = %.3f MHz%s\n", c->freq_khz / 1000.0,
               c->lo_khz / 1000.0, c->xvtr == PDX_XVTR_DIFF ? "|OL-IF|" : "OL+IF", fin / 1000.0,
               inv ? " (spectrum inverted by the mixer: compensated)" : "");
    if (pdx_cfg_sr(c) > PDX_LIVE_SR_MAX && (c->cam_s || c->mono_src == PDX_MONO_USR_IMAGE || c->mono_src == PDX_MONO_LIVE))
        printf("WARNING at %u kS camera, PiP and image are not available: the standard test card is transmitted\n",
               (unsigned)(pdx_cfg_sr(c) / 1000u));
    if (pdx_cfg_sr(c) < 125000u && c->mono_s && (c->mono_src == PDX_MONO_STD || c->mono_src == PDX_MONO_USR_VIDEO || c->mono_src == PDX_MONO_SD))
        printf("ATTENZIONE a %u kS il monoscopio precodificato non sta nel TS: monosrc LIVE o IMAGE (immagine fissa, "
               "senza audio)\n", (unsigned)(pdx_cfg_sr(c) / 1000u));
    printf("CFG SR %u kS | ", (unsigned)(pdx_cfg_sr(c) / 1000u));
    printf("auto %s | freq %.3f MHz | FEC %s | livello %.1f dB (amp %d) | dc %d/%d | ciclo: monoscopio %s %u s, camera %s %u s, "
           "pausa %u s | sfondo PiP %s | sovrimpressione %s | attesa all'avvio %u s | LED %s | telemetria %s | QRZ %s | LOC %s | camera%s%s\n",
           c->auto_tx ? "ON" : "OFF", c->freq_khz / 1000.0, c->fec, pdx_amp_to_level(c->amp), c->amp, c->dci, c->dcq, src[c->mono_src % PDX_MONO_N],
           c->mono_s, c->cam_mode == PDX_CAMMODE_PIP ? "PIP" : "FULL", c->cam_s, c->pause_s,
           c->pip_bg ? "IMAGE" : "STD", c->ovl ? "ON" : "OFF", c->boot_wait_s,
           c->led == PDX_LED_OFF ? "OFF" : c->led == PDX_LED_MIN ? "MIN" : "NORMAL", c->telem ? "ON" : "OFF", c->callsign,
           c->locator[0] ? c->locator : "-", c->cam_flip & PDX_CAMFLIP_H ? " flipped H" : "",
           c->cam_flip & PDX_CAMFLIP_V ? " flipped V" : (c->cam_flip ? "" : " upright"));
    printf("CFG Parrot %s: listening in the pauses, reply %u s, settling %u s\n", c->parrot_on ? "ON" : "OFF",
           c->parrot_reply, c->parrot_stab);
    if (c->parrot_on && c->pause_s < PDX_PARROT_PAUSE_MIN)
        printf("WARNING Parrot on with pause %u s: a pause of at least %u s is needed to listen\n", c->pause_s,
               (unsigned)PDX_PARROT_PAUSE_MIN);
}

/* QTH locator Maidenhead: AA00 or AA00AA (field A-R, square 0-9, subsquare A-X); saved in upper case */
static bool locator_ok(const char *s)
{
    const size_t n = strlen(s);
    if (n != 4 && n != 6) return false;
    for (size_t i = 0; i < n; i++) {
        const char u = (s[i] >= 'a' && s[i] <= 'z') ? (char)(s[i] - 32) : s[i];
        if (i < 2 && !(u >= 'A' && u <= 'R')) return false;
        if ((i == 2 || i == 3) && !(u >= '0' && u <= '9')) return false;
        if (i >= 4 && !(u >= 'A' && u <= 'X')) return false;
    }
    return true;
}

static bool parse_int(const char *s, long lo, long hi, long *out)
{
    char *e;
    const long v = strtol(s, &e, 10);
    if (e == s || *e || v < lo || v > hi) return false;
    *out = v;
    return true;
}

const char *pdx_cfg_set(pdx_cfg_t *c, const char *key, const char *value)
{
    long v;
    if (!strcasecmp(key, "auto")) {
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) c->auto_tx = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) c->auto_tx = 0;
        else return "auto ON/OFF";
    } else if (!strcasecmp(key, "freq")) {
        char *e;
        const double f = pdx_strtod_dec(value, &e);
        const uint32_t khz = (uint32_t)(f * 1000.0 + 0.5);
        if (e == value || *e || khz < PDX_RF_FMIN_KHZ || khz > PDX_RF_FMAX_KHZ) return "freq 2300.000..2450.000 MHz";
        c->freq_khz = khz;
    } else if (!strcasecmp(key, "amp") || !strcasecmp(key, "level")) {
        /* level: theoretical dB (0 = maximum, down to -40); amp: amplitude 1..480 or also dB with the suffix "dB" */
        char tmp[16];
        snprintf(tmp, sizeof(tmp), "%s%s", value, !strcasecmp(key, "level") && !strpbrk(value, "dD") ? "dB" : "");
        const int a = pdx_parse_amp(tmp);
        if (a < 1 || pdx_amp_to_level(a) > PDX_LEVEL_CFG_MAX_DB + 0.05) return "level from -40 to -5 dB";
        c->amp = (int16_t)a;
    } else if (!strcasecmp(key, "dci") || !strcasecmp(key, "dcq")) {
        if (!parse_int(value, -100, 100, &v)) return "dc -100..100";
        if (!strcasecmp(key, "dci")) c->dci = (int16_t)v; else c->dcq = (int16_t)v;
    } else if (!strcasecmp(key, "mono") || !strcasecmp(key, "cam") || !strcasecmp(key, "pause")) {
        if (!parse_int(value, 0, 3600, &v)) return "seconds 0..3600";
        if (!strcasecmp(key, "mono")) c->mono_s = (uint16_t)v;
        else if (!strcasecmp(key, "cam")) {
#if CONFIG_PDX_BOARD_XIAO_S3
            if (v) return "nessuna camera su questa scheda (XIAO): cam 0";
#endif
            c->cam_s = (uint16_t)v;
        }
        else c->pause_s = (uint16_t)v;
    } else if (!strcasecmp(key, "wait")) {
        if (!parse_int(value, 10, 600, &v)) return "wait 10..600 s";
        c->boot_wait_s = (uint16_t)v;
    } else if (!strcasecmp(key, "call")) {
        const size_t n = strlen(value);
        if (n < 3 || n >= sizeof(c->callsign)) return "CALL from 3 to 15 characters";
        for (size_t i = 0; i < n; i++)
            if (!((value[i] >= 'A' && value[i] <= 'Z') || (value[i] >= 'a' && value[i] <= 'z') ||
                  (value[i] >= '0' && value[i] <= '9') || value[i] == '/' || value[i] == '-'))
                return "CALL: letters, digits, / and -";
        strcpy(c->callsign, value);
        for (char *p = c->callsign; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
    } else if (!strcasecmp(key, "sr")) {                 /* kS/s: 40 50 66 100 125 250 333 500 1000 */
        if (!parse_int(value, 1, 1000, &v)) return "sr 40 50 66 100 125 250 333 500 1000 (kS)";
        int k = 0;
        while (k < PDX_SR_N && SR_TAB[k] / 1000u != (uint32_t)v) k++;          /* 66 = 66666 S/s */
        if (k == PDX_SR_N) return "sr 40 50 66 100 125 250 333 500 1000 (kS)";
        c->sr_sel = (uint8_t)k;
    } else if (!strcasecmp(key, "loc")) {                /* "" or "-" = no locator */
        if (!value[0] || !strcmp(value, "-")) c->locator[0] = 0;
        else if (!locator_ok(value)) return "Maidenhead locator of 4 or 6 characters (e.g. JN80 or JN80PS), - to remove it";
        else {
            strcpy(c->locator, value);
            for (char *p = c->locator; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
        }
    } else if (!strcasecmp(key, "appass")) {
        const size_t n = strlen(value);
        if (n < 8 || n >= sizeof(c->ap_pass)) return "access point password from 8 to 23 characters";
        strcpy(c->ap_pass, value);
    } else if (!strcasecmp(key, "monosrc")) {
        if (!strcasecmp(value, "std")) c->mono_src = PDX_MONO_STD;
        else if (!strcasecmp(value, "video")) c->mono_src = PDX_MONO_USR_VIDEO;
        else if (!strcasecmp(value, "image")) c->mono_src = PDX_MONO_USR_IMAGE;
        else if (!strcasecmp(value, "live")) c->mono_src = PDX_MONO_LIVE;
        else if (!strcasecmp(value, "sd")) c->mono_src = PDX_MONO_SD;
        else return "monosrc STD/VIDEO/IMAGE/LIVE/SD";
    } else if (!strcasecmp(key, "cammode")) {
        if (!strcasecmp(value, "full")) c->cam_mode = PDX_CAMMODE_FULL;
        else if (!strcasecmp(value, "pip")) c->cam_mode = PDX_CAMMODE_PIP;
        else return "cammode FULL/PIP";
    } else if (!strcasecmp(key, "pipbg")) {
        if (!strcasecmp(value, "std")) c->pip_bg = 0;
        else if (!strcasecmp(value, "image")) c->pip_bg = 1;
        else return "pipbg STD/IMAGE";
    } else if (!strcasecmp(key, "ovl")) {
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) c->ovl = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) c->ovl = 0;
        else return "ovl ON/OFF";
    } else if (!strcasecmp(key, "fec")) {
        static const char *const ok[] = {"1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"};
        size_t i = 0;
        while (i < sizeof(ok) / sizeof(ok[0]) && strcmp(value, ok[i])) i++;
        if (i == sizeof(ok) / sizeof(ok[0])) return "fec 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10";
        strcpy(c->fec, ok[i]);
    } else if (!strcasecmp(key, "lo")) {                 /* external local oscillator in MHz, 0 = no mixer */
        char *e;
        const double f = pdx_strtod_dec(value, &e);
        if (e == value || *e || f < 0.0 || f * 1000.0 > PDX_LO_MAX_KHZ) return "lo 0..100000 MHz (0 = nessun mixer)";
        c->lo_khz = (uint32_t)(f * 1000.0 + 0.5);
    } else if (!strcasecmp(key, "telem")) {
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) c->telem = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) c->telem = 0;
        else return "telem ON/OFF";
    } else if (!strcasecmp(key, "led")) {
        if (!strcasecmp(value, "normal")) c->led = PDX_LED_NORMAL;
        else if (!strcasecmp(value, "min")) c->led = PDX_LED_MIN;
        else if (!strcasecmp(value, "off")) c->led = PDX_LED_OFF;
        else return "led NORMAL/MIN/OFF";
        pdx_led_set_mode(c->led);
    } else if (!strcasecmp(key, "camh") || !strcasecmp(key, "camv")) {   /* camera flipped horizontally / vertically */
        const uint8_t bit = !strcasecmp(key, "camh") ? PDX_CAMFLIP_H : PDX_CAMFLIP_V;
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) c->cam_flip |= bit;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) c->cam_flip &= (uint8_t)~bit;
        else return "camh / camv ON/OFF";
    } else if (!strcasecmp(key, "parrot")) {
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) c->parrot_on = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) c->parrot_on = 0;
        else return "parrot ON/OFF";
    } else if (!strcasecmp(key, "preply")) {
        if (!parse_int(value, 10, 250, &v)) return "preply 10..250 s";
        c->parrot_reply = (uint8_t)v;
    } else if (!strcasecmp(key, "pstab")) {
        if (!parse_int(value, 0, 30, &v)) return "pstab 0..30 s";
        c->parrot_stab = (uint8_t)v;
    } else if (!strcasecmp(key, "xvtr")) {
        if (!strcasecmp(value, "sum")) c->xvtr = PDX_XVTR_SUM;
        else if (!strcasecmp(value, "diff")) c->xvtr = PDX_XVTR_DIFF;
        else return "xvtr SUM (OL+IF) / DIFF (|OL-IF|)";
    } else {
        return "keys: auto freq sr fec level amp dci dcq mono monosrc cam cammode pipbg ovl pause wait call loc appass lo xvtr led telem camh camv parrot preply pstab";
    }
    return NULL;
}

/* wait with TX off, interrupted by the stop */
static bool wait_s(uint32_t s, pdx_rf_abort_fn abort_fn)
{
    const int64_t end = esp_timer_get_time() + (int64_t)s * 1000000;
    while (esp_timer_get_time() < end) {
        if (abort_fn && abort_fn()) return false;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return true;
}

/* ultimo errore della camera nel ciclo: sopravvive al riavvio software di fine TX, così la dashboard lo mostra */
#define CAM_ERR_MAGIC 0x43414D45u                         /* "CAME" */
typedef struct {
    uint32_t magic, count;
    char why[40];
} cam_err_t;
RTC_NOINIT_ATTR static cam_err_t cam_err;

static void cam_err_set(const char *why)
{
    if (!why) { cam_err.magic = 0; return; }
    if (cam_err.magic != CAM_ERR_MAGIC) cam_err.count = 0;
    cam_err.magic = CAM_ERR_MAGIC;
    cam_err.count++;
    snprintf(cam_err.why, sizeof(cam_err.why), "%s", why);
}

const char *pdx_cam_last_error(uint32_t *count)
{
    if (cam_err.magic != CAM_ERR_MAGIC) return NULL;
    cam_err.why[sizeof(cam_err.why) - 1] = 0;
    if (count) *count = cam_err.count;
    return cam_err.why;
}

/* scaletta della microSD: posizione in RTC (il beacon si riavvia nelle pause con il Parrot o il Wi-Fi cliente) */
#define SD_IDX_MAGIC 0x53444958u                          /* "SDIX" */
RTC_NOINIT_ATTR static uint32_t sd_idx_magic, sd_idx;

static uint32_t sd_pos(void)
{
    if (sd_idx_magic != SD_IDX_MAGIC) { sd_idx_magic = SD_IDX_MAGIC; sd_idx = 0; }
    return sd_idx;
}

const char *pdx_sd_next_name(void)
{
    if (!pdx_ext.sd_n) return "";
    return pdx_ext.sd[sd_pos() % pdx_ext.sd_n];
}

/* prossimo file valido della scaletta (al massimo un giro), poi la posizione avanza: NULL se nessuno va */
static const uint8_t *sd_take(char *name, size_t nn)
{
    const unsigned n = pdx_ext.sd_n;
    for (unsigned k = 0; k < n; k++) {
        const uint32_t i = (sd_pos() + k) % n;
        uint32_t sz;
        char d[96];
        const uint8_t *es = pdx_sd_load(pdx_ext.sd[i], &sz, d, sizeof(d));
        if (es) {
            sd_idx = (i + 1u) % n;
            snprintf(name, nn, "%s", pdx_ext.sd[i]);
            printf("BEACON microSD %u/%u: %s (%.2f MB, %s)\n", (unsigned)(i + 1u), n, pdx_ext.sd[i], sz / 1048576.0, d);
            return es;
        }
        printf("BEACON microSD %s saltato: %s\n", pdx_ext.sd[i], d);
    }
    return NULL;
}

/* un segmento del ciclo; restituisce false se la TX è stata fermata */
static bool segment(const pdx_cfg_t *c, uint32_t cycle, bool mono, uint32_t secs, pdx_rf_abort_fn tx_abort, bool *sent,
                    const char *qso1, const char *qso2, const char *qso_prov)
{
    bool inv;
    const uint64_t fin = pdx_cfg_final_khz(c, c->freq_khz, &inv);
    pdx_live_cfg_t lc = {.sr = pdx_cfg_sr(c), .fec = c->fec, .shortf = pdx_cfg_sr(c) < PDX_SR_SHORTF, .pilots = true, .amp = c->amp, .dci = c->dci, .dcq = c->dcq,
                         .service = c->callsign, .provider = pdx_cfg_provider(c, c->freq_khz), .ovl_full = c->ovl != 0,
                         .locator = c->locator,
                         .freq_khz = fin, .es = pdx_media_map(PDX_MEDIA_ES_STD, NULL)};
    pdx_rf_set_invert(inv);
    pdx_cam_set_flip(c->cam_flip & PDX_CAMFLIP_H, c->cam_flip & PDX_CAMFLIP_V);
    lc.telem = pdx_cfg_telemetry(c, cycle);              /* read here, before the TX */
    const uint8_t *usr_img = pdx_media_map(PDX_MEDIA_IMG_USR, NULL);
    if (mono) {
        lc.video = PDX_LV_ES;
        if (c->mono_src == PDX_MONO_USR_VIDEO) {
            const uint8_t *v = pdx_media_map(PDX_MEDIA_ES_USR, NULL);
            if (v) lc.es = v;
            else printf("BEACON custom video missing: standard test card\n");
        } else if (c->mono_src == PDX_MONO_USR_IMAGE) {
            if (usr_img) { lc.video = PDX_LV_IMG; lc.bg = usr_img; }
            else printf("BEACON custom image missing: standard test card\n");
        } else if (c->mono_src == PDX_MONO_LIVE) {        /* standard bars with the data as overlay */
            lc.video = PDX_LV_IMG;
            lc.bg = pdx_media_map(PDX_MEDIA_IMG_STD, NULL);
            lc.ovl_full = true;
        } else if (c->mono_src == PDX_MONO_SD) {          /* 30/11: scaletta della microSD a rotazione */
            char nm[PDX_EXT_SD_NAME];
            const uint8_t *v = pdx_ext.sd_n ? sd_take(nm, sizeof(nm)) : NULL;
            if (v) lc.es = v;
            else {
                const uint8_t *u = pdx_media_map(PDX_MEDIA_ES_USR, NULL);
                printf("BEACON scaletta microSD %s: %s\n", pdx_ext.sd_n ? "senza file validi" : "vuota",
                       u ? "video personalizzato della flash" : "monoscopio standard");
                if (u) lc.es = u;
            }
        }
    }
    if (qso1 && qso1[0]) {                                /* QSO automatico: barre con il messaggio in sovrimpressione */
        lc.video = PDX_LV_IMG;
        lc.bg = pdx_media_map(PDX_MEDIA_IMG_STD, NULL);
        lc.ovl_full = true;
        lc.qrk1 = qso1;
        lc.qrk2 = qso2;
        if (qso_prov) lc.provider = qso_prov;
    } else if (!mono) {
        lc.video = c->cam_mode == PDX_CAMMODE_PIP ? PDX_LV_PIP : PDX_LV_CAM;
        lc.bg = c->pip_bg && usr_img ? usr_img : pdx_media_map(PDX_MEDIA_IMG_STD, NULL);
    }
    if (!pdx_rf_tune(c->freq_khz)) { printf("BEACON ERR sintonia\n"); return false; }
    const uint32_t want = secs * 1000u;
    printf("BEACON ciclo %u: %s %.3f MHz SR %u kS FEC %s livello %.1f dB per %u s\n", (unsigned)cycle,
           pdx_live_video_name(lc.video), c->freq_khz / 1000.0, (unsigned)(lc.sr / 1000u), c->fec, pdx_amp_to_level(c->amp),
           (unsigned)(want / 1000u));
    if (c->lo_khz) printf("BEACON final frequency after the mixer %.3f MHz%s\n", fin / 1000.0, inv ? " (spectrum compensated)" : "");
    fflush(stdout);
    const char *why = NULL;
    pdx_led_tx(pdx_amp_to_level(c->amp));
    uint32_t ms = pdx_live_play(&lc, want, tx_abort, &why);
    pdx_led_idle();
    if (why && !mono && !(qso1 && qso1[0])) {
        /* 30/11: la camera non parte (prima il segmento veniva saltato in silenzio e con il solo segmento camera il
         * ciclo si fermava): al suo posto il monoscopio standard per lo stesso tempo, errore ricordato per la dashboard */
        cam_err_set(why);
        printf("BEACON camera non disponibile (%s): monoscopio standard al posto della camera\n", why);
        if (lc.sr < 125000u) {                            /* sotto 125 kS il monoscopio precodificato non sta nel TS */
            lc.video = PDX_LV_IMG;
            lc.bg = pdx_media_map(PDX_MEDIA_IMG_STD, NULL);
            lc.ovl_full = true;
        } else {
            lc.video = PDX_LV_ES;
            lc.es = pdx_media_map(PDX_MEDIA_ES_STD, NULL);
        }
        why = NULL;
        pdx_led_tx(pdx_amp_to_level(c->amp));
        ms = pdx_live_play(&lc, want, tx_abort, &why);
        pdx_led_idle();
    } else if (!why && !mono && !(qso1 && qso1[0])) {
        cam_err_set(NULL);
    }
    /* 01/12: un file della scaletta che non si può trasmettere (es. creato per uno SR più alto: non sta nel TS) non
     * ferma più il ciclo ("nessun segmento trasmesso"): si provano gli altri file, poi il video personalizzato della
     * flash, poi il monoscopio standard */
    if (why && mono && c->mono_src == PDX_MONO_SD && !(qso1 && qso1[0])) {
        unsigned others = pdx_ext.sd_n > 1 ? pdx_ext.sd_n - 1u : 0u;
        int stage = 0;                                     /* 0 altri file, 1 video della flash, 2 standard */
        while (why && stage <= 2) {
            printf("BEACON microSD: file non trasmissibile (%s)\n", why);
            const uint8_t *v = NULL;
            char nm[PDX_EXT_SD_NAME];
            if (stage == 0 && others) { others--; v = sd_take(nm, sizeof(nm)); }
            if (!v && stage == 0) stage = 1;
            if (!v && stage == 1) {
                stage = 2;
                v = pdx_media_map(PDX_MEDIA_ES_USR, NULL);
                if (v) printf("BEACON al suo posto il video personalizzato della flash\n");
            }
            if (!v && stage == 2) {
                stage = 3;
                v = pdx_media_map(PDX_MEDIA_ES_STD, NULL);
                printf("BEACON al suo posto il monoscopio standard\n");
            }
            if (!v) break;
            lc.es = v;
            why = NULL;
            pdx_led_tx(pdx_amp_to_level(c->amp));
            ms = pdx_live_play(&lc, want, tx_abort, &why);
            pdx_led_idle();
        }
    }
    if (why) {
        printf("BEACON ERR %s: segment skipped\n", why);
        return true;
    }
    *sent = true;
    const pdx_rf_stats_t *st = pdx_rf_last_stats();
    const float temp = pdx_temp_read();                   /* just after TX off: to follow the heating from the log */
    printf("BEACON TX OFF after %u ms (empty buffer %u, late samples %u) TEMP %.1f C\n", (unsigned)ms,
           (unsigned)st->underruns, (unsigned)st->late, isnan(temp) ? -99.0 : (double)temp);
    return ms + 50u >= want;
}

uint32_t pdx_beacon_run(const pdx_cfg_t *c, pdx_rf_abort_fn tx_abort, pdx_pause_fn pause_fn)
{
    if (!c->mono_s && !c->cam_s) {
        printf("BEACON nothing to transmit: test card and camera at 0 s\n");
        return 0;
    }
    for (uint32_t cycle = 1;; cycle++) {
        bool sent = false;
        if (c->mono_s && !segment(c, cycle, true, c->mono_s, tx_abort, &sent, NULL, NULL, NULL)) return cycle - 1;
        if (c->cam_s && !segment(c, cycle, false, c->cam_s, tx_abort, &sent, NULL, NULL, NULL)) return cycle - 1;
        if (!sent) {
            printf("BEACON no segment transmitted: cycle stopped\n");
            return cycle - 1;
        }
        if (c->pause_s) {
            printf("BEACON pause %u s (TX off)\n", c->pause_s);
            fflush(stdout);
            if (pause_fn ? !pause_fn(c, c->pause_s) : !wait_s(c->pause_s, NULL)) return cycle;
        }
    }
}

bool pdx_beacon_segment(const pdx_cfg_t *c, uint32_t cycle, bool mono, uint32_t secs, pdx_rf_abort_fn tx_abort,
                        bool *sent, const char *qso1, const char *qso2, const char *qso_prov)
{
    return segment(c, cycle, mono, secs, tx_abort, sent, qso1, qso2, qso_prov);
}

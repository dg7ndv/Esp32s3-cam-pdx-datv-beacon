/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control T2a: configuration in NVS (see tele_cfg.h). */
#include "tele_cfg.h"
#include "beacon_cfg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "nvs.h"
#include "rf_s3.h"

#define NVS_NS       "beacon"
#define NVS_KEY      "tele"
#define NVS_KEY_SAFE "safe"

pdx_tele_t pdx_tele;

static const char *const FN_ID[PDX_TF_N] = {
    "none", "help", "resume", "off", "qsy", "qsy1", "qsy2", "qsy3", "qsy4", "qsy5", "qsy6",
    "lvldn", "lvlup", "srnext", "status", "monostd", "monousr", "cam", "safe", "reboot", "test", "wifi"};
static const char *const FN_LABEL[PDX_TF_N] = {
    "-", "HELP", "RESUME", "BEACON OFF", "QSY MENU", "QSY F1", "QSY F2", "QSY F3", "QSY F4", "QSY F5", "QSY F6",
    "LEVEL -3dB", "LEVEL +3dB", "SR NEXT", "STATUS", "MONO STD", "MONO USER", "CAMERA", "SAFE CFG",
    "REBOOT", "TEST", "WIFI SETUP"};

const char *pdx_tele_fn_id(int fn) { return fn >= 0 && fn < PDX_TF_N ? FN_ID[fn] : "none"; }
const char *pdx_tele_fn_label(int fn) { return fn >= 0 && fn < PDX_TF_N ? FN_LABEL[fn] : "-"; }

void pdx_tele_defaults(pdx_tele_t *t)
{
    static const uint8_t map[PDX_TELE_CH] = {
        PDX_TF_HELP, PDX_TF_RESUME, PDX_TF_OFF, PDX_TF_QSY_MENU, PDX_TF_LVL_DOWN, PDX_TF_LVL_UP, PDX_TF_SR_NEXT,
        PDX_TF_STATUS, PDX_TF_MONO_STD, PDX_TF_MONO_USR, PDX_TF_QSY1, PDX_TF_QSY2, PDX_TF_QSY3, PDX_TF_QSY4,
        PDX_TF_QSY5, PDX_TF_QSY6, PDX_TF_CAM, PDX_TF_SAFE, PDX_TF_REBOOT, PDX_TF_WIFI, PDX_TF_TEST};
    memset(t, 0, sizeof(*t));
    t->version = PDX_TELE_VERSION;
    t->enabled = 0;               /* off at factory: it is switched on from the dashboard with at least one callsign */
    t->ret_h = 6;
    memcpy(t->ch_fn, map, sizeof(map));
    t->reserved[0] = PDX_TELE_MIG_WIFI;
}

bool pdx_tele_load(void)
{
    pdx_tele_defaults(&pdx_tele);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    pdx_tele_t tmp;
    size_t len = sizeof(tmp);
    const esp_err_t e = nvs_get_blob(h, NVS_KEY, &tmp, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(tmp) || tmp.version != PDX_TELE_VERSION) return false;
    for (int i = 0; i < PDX_TELE_CH; i++) if (tmp.ch_fn[i] >= PDX_TF_N) tmp.ch_fn[i] = PDX_TF_NONE;
    for (int i = 0; i < PDX_TELE_CALLS; i++) tmp.calls[i][sizeof(tmp.calls[i]) - 1] = 0;
    for (int i = 0; i < PDX_TELE_QSY; i++)
        if (tmp.qsy_khz[i] && (tmp.qsy_khz[i] < PDX_RF_FMIN_KHZ || tmp.qsy_khz[i] > PDX_RF_FMAX_KHZ)) tmp.qsy_khz[i] = 0;
    tmp.pin[sizeof(tmp.pin) - 1] = 0;
    if (tmp.ret_h > 168) tmp.ret_h = 6;
    if (tmp.base_khz && (tmp.base_khz < PDX_RF_FMIN_KHZ || tmp.base_khz > PDX_RF_FMAX_KHZ)) tmp.base_khz = 0;
    if (tmp.cam_saved_s > 3600) tmp.cam_saved_s = 0;
    tmp.off = tmp.off ? 1 : 0;
    /* configurations saved before WIFI SETUP: a CH19 left free becomes WIFI SETUP (only once) */
    if (!(tmp.reserved[0] & PDX_TELE_MIG_WIFI)) {
        if (tmp.ch_fn[19] == PDX_TF_NONE) tmp.ch_fn[19] = PDX_TF_WIFI;
        tmp.reserved[0] |= PDX_TELE_MIG_WIFI;
    }
    pdx_tele = tmp;
    return true;
}

static bool blob_save(const char *key, const void *p, size_t n)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, key, p, n);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}

bool pdx_tele_save(void) { return blob_save(NVS_KEY, &pdx_tele, sizeof(pdx_tele)); }

bool pdx_tele_safe_store(const pdx_cfg_t *c) { return blob_save(NVS_KEY_SAFE, c, sizeof(*c)); }

bool pdx_tele_safe_load(pdx_cfg_t *c)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    pdx_cfg_t tmp;
    size_t len = sizeof(tmp);
    const esp_err_t e = nvs_get_blob(h, NVS_KEY_SAFE, &tmp, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(tmp) || tmp.version != PDX_CFG_VERSION) return false;
    tmp.callsign[sizeof(tmp.callsign) - 1] = 0;
    tmp.ap_pass[sizeof(tmp.ap_pass) - 1] = 0;
    tmp.locator[sizeof(tmp.locator) - 1] = 0;
    tmp.fec[sizeof(tmp.fec) - 1] = 0;
    if (c) *c = tmp;
    return true;
}

void pdx_tele_base_call(const char *call, char *out, unsigned n)
{
    const char *best = NULL;
    size_t best_len = 0;
    for (const char *p = call; *p;) {
        const char *q = p;
        bool let = false, dig = false;
        while (*q && *q != '/') {
            if ((*q >= 'A' && *q <= 'Z') || (*q >= 'a' && *q <= 'z')) let = true;
            if (*q >= '0' && *q <= '9') dig = true;
            q++;
        }
        const size_t len = (size_t)(q - p);
        if (let && dig && len > best_len) { best = p; best_len = len; }
        p = *q ? q + 1 : q;
    }
    if (!best) { best = call; best_len = strlen(call); }
    if (best_len >= n) best_len = n - 1;
    for (size_t i = 0; i < best_len; i++) {
        const char c = best[i];
        out[i] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
    }
    out[best_len] = 0;
}

bool pdx_tele_authorized(const char *call)
{
    char b[16];
    pdx_tele_base_call(call, b, sizeof(b));
    if (!b[0]) return false;
    for (int i = 0; i < PDX_TELE_CALLS; i++)
        if (pdx_tele.calls[i][0] && !strcmp(pdx_tele.calls[i], b)) return true;
    return false;
}

bool pdx_tele_key(const char *k)
{
    return !strcasecmp(k, "tele") || !strcasecmp(k, "toff") || !strcasecmp(k, "tret") || !strcasecmp(k, "tpin") ||
           !strncasecmp(k, "tch", 3) || !strncasecmp(k, "tcall", 5) || !strncasecmp(k, "tqsy", 4);
}

static bool idx(const char *s, int lo, int hi, int *out)
{
    char *e;
    const long v = strtol(s, &e, 10);
    if (e == s || *e || v < lo || v > hi) return false;
    *out = (int)v;
    return true;
}

const char *pdx_tele_set(const char *key, const char *value)
{
    int i;
    if (!strcasecmp(key, "tele")) {
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) pdx_tele.enabled = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) pdx_tele.enabled = 0;
        else return "tele ON/OFF";
    } else if (!strcasecmp(key, "toff")) {        /* BEACON OFF (from the page it can be removed or set again) */
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) pdx_tele.off = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) pdx_tele.off = 0;
        else return "toff ON/OFF";
    } else if (!strcasecmp(key, "tret")) {
        if (!idx(value, 0, 168, &i)) return "tret 0..168 hours (0 = never)";
        pdx_tele.ret_h = (uint8_t)i;
    } else if (!strcasecmp(key, "tpin")) {       /* "-" = no PIN; empty from the page = unchanged (handled in web_ui) */
        if (!strcmp(value, "-") || !value[0]) { pdx_tele.pin[0] = 0; return NULL; }
        const size_t n = strlen(value);
        if (n < 4 || n >= sizeof(pdx_tele.pin)) return "tpin 4 to 8 letters/digits (- = none)";
        for (size_t k = 0; k < n; k++)
            if (!((value[k] >= 'A' && value[k] <= 'Z') || (value[k] >= 'a' && value[k] <= 'z') || (value[k] >= '0' && value[k] <= '9')))
                return "tpin 4 to 8 letters/digits (- = none)";
        strcpy(pdx_tele.pin, value);
        for (char *p = pdx_tele.pin; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
    } else if (!strncasecmp(key, "tcall", 5)) {
        if (!idx(key + 5, 0, PDX_TELE_CALLS - 1, &i)) return "tcall0..tcall9";
        if (!value[0] || !strcmp(value, "-")) { pdx_tele.calls[i][0] = 0; return NULL; }
        const size_t n = strlen(value);
        if (n < 3 || n > 15) return "callsign 3 to 15 characters";
        for (size_t k = 0; k < n; k++)
            if (!((value[k] >= 'A' && value[k] <= 'Z') || (value[k] >= 'a' && value[k] <= 'z') ||
                  (value[k] >= '0' && value[k] <= '9') || value[k] == '/'))
                return "callsign: letters, digits and /";
        char b[16];
        pdx_tele_base_call(value, b, sizeof(b));
        if (strlen(b) < 3 || strlen(b) >= sizeof(pdx_tele.calls[i])) return "base callsign 3 to 11 characters";
        strcpy(pdx_tele.calls[i], b);
    } else if (!strncasecmp(key, "tqsy", 4)) {   /* MHz IF, 0 = not set */
        if (!idx(key + 4, 1, PDX_TELE_QSY, &i)) return "tqsy1..tqsy6";
        char *e;
        const double f = pdx_strtod_dec(value, &e);
        if (e == value || *e) return "frequency in MHz (0 = not set)";
        const uint32_t khz = (uint32_t)(f * 1000.0 + 0.5);
        if (khz && (khz < PDX_RF_FMIN_KHZ || khz > PDX_RF_FMAX_KHZ)) return "QSY 2300.000..2450.000 MHz (0 = not set)";
        pdx_tele.qsy_khz[i - 1] = khz;
    } else if (!strncasecmp(key, "tch", 3)) {
        if (!idx(key + 3, 0, PDX_TELE_CH - 1, &i)) return "tch0..tch20";
        int f = 0;
        while (f < PDX_TF_N && strcasecmp(value, FN_ID[f])) f++;
        if (f == PDX_TF_N) return "function: none help resume off qsy qsy1..qsy6 lvldn lvlup srnext status monostd monousr cam safe reboot test";
        pdx_tele.ch_fn[i] = (uint8_t)f;
    } else {
        return "remote control keys: tele toff tret tpin tch0..tch20 tcall0..tcall9 tqsy1..tqsy6";
    }
    return NULL;
}

/* channel mapped to a function (-1 if none): for the warnings */
static int ch_of(int fn)
{
    for (int i = 0; i < PDX_TELE_CH; i++) if (pdx_tele.ch_fn[i] == fn) return i;
    return -1;
}

void pdx_tele_print(void)
{
    int ncalls = 0;
    for (int i = 0; i < PDX_TELE_CALLS; i++) if (pdx_tele.calls[i][0]) ncalls++;
    printf("TELE %s | authorized callsigns %d:", pdx_tele.enabled ? "ON" : "OFF", ncalls);
    for (int i = 0; i < PDX_TELE_CALLS; i++) if (pdx_tele.calls[i][0]) printf(" %s", pdx_tele.calls[i]);
    printf(" | return to base frequency %s", pdx_tele.ret_h ? "" : "never");
    if (pdx_tele.ret_h) printf("after %u h", pdx_tele.ret_h);
    printf(" | PIN %s%s", pdx_tele.pin[0] ? "set" : "none", pdx_tele.off ? " | BEACON OFF (listen only)" : "");
    if (pdx_tele.base_khz) printf(" | QSY active, base frequency %.3f MHz", pdx_tele.base_khz / 1000.0);
    printf("\nTELE QSY:");
    for (int i = 0; i < PDX_TELE_QSY; i++) {
        if (pdx_tele.qsy_khz[i]) printf(" F%d %.3f", i + 1, pdx_tele.qsy_khz[i] / 1000.0);
        else printf(" F%d -", i + 1);
    }
    printf("\nTELE channels:");
    for (int i = 0; i < PDX_TELE_CH; i++) printf("%s CH%02d %s", i % 7 ? "," : "\n ", i, FN_LABEL[pdx_tele.ch_fn[i]]);
    printf("\n");
    pdx_cfg_t safe;
    if (pdx_tele_safe_load(&safe)) printf("TELE safe configuration: %.3f MHz SR %u kS level %.1f dB\n",
                                         safe.freq_khz / 1000.0, (unsigned)(pdx_cfg_sr(&safe) / 1000u), pdx_amp_to_level(safe.amp));
    else printf("TELE safe configuration: not saved (TELESAFE)\n");
    if (pdx_tele.enabled && !ncalls) printf("WARNING remote control on without authorized callsigns: no command will be executed\n");
    if (ch_of(PDX_TF_OFF) >= 0 && ch_of(PDX_TF_RESUME) < 0)
        printf("WARNING there is a BEACON OFF but no RESUME channel: the switched-off beacon could not be switched on again remotely\n");
    bool qsy_fn = false;
    for (int f = PDX_TF_QSY1; f <= PDX_TF_QSY6; f++) if (ch_of(f) >= 0) qsy_fn = true;
    if (qsy_fn && ch_of(PDX_TF_QSY_MENU) < 0) printf("WARNING QSY channels F1-F6 without a QSY MENU channel: they will never be valid\n");
}

int pdx_tele_json(char *b, unsigned n)
{
    unsigned k = (unsigned)snprintf(b, n, "{\"on\":%d,\"off\":%d,\"base\":%.3f,\"ret\":%u,\"pin\":%d,\"ch\":[", pdx_tele.enabled,
                                    pdx_tele.off, pdx_tele.base_khz / 1000.0, pdx_tele.ret_h, pdx_tele.pin[0] ? 1 : 0);
    for (int i = 0; i < PDX_TELE_CH && k < n; i++) k += (unsigned)snprintf(b + k, n - k, "%s\"%s\"", i ? "," : "", FN_ID[pdx_tele.ch_fn[i]]);
    if (k < n) k += (unsigned)snprintf(b + k, n - k, "],\"calls\":[");
    for (int i = 0; i < PDX_TELE_CALLS && k < n; i++) k += (unsigned)snprintf(b + k, n - k, "%s\"%s\"", i ? "," : "", pdx_tele.calls[i]);
    if (k < n) k += (unsigned)snprintf(b + k, n - k, "],\"qsy\":[");
    for (int i = 0; i < PDX_TELE_QSY && k < n; i++) k += (unsigned)snprintf(b + k, n - k, "%s%.3f", i ? "," : "", pdx_tele.qsy_khz[i] / 1000.0);
    pdx_cfg_t safe;
    const bool has = pdx_tele_safe_load(&safe);
    if (k < n) k += (unsigned)snprintf(b + k, n - k, "],\"safe\":%.3f}", has ? safe.freq_khz / 1000.0 : 0.0);
    return (int)k;
}

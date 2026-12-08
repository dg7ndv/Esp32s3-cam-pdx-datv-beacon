/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Configuration of the functions of 30/11/2026: see ext_cfg.h. */
#include "ext_cfg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "nvs.h"

#define NVS_NS  "beacon"
#define NVS_KEY "ext"

pdx_ext_t pdx_ext;

void pdx_ext_defaults(pdx_ext_t *x)
{
    memset(x, 0, sizeof(*x));
    x->version = PDX_EXT_VERSION;
    x->mute_n = 2;
    x->mute_hold_min = 10;
    x->mute_sr_tol = 10;
    x->gps_pin = 14;                                   /* free and on the S3 CAM connector (camera, SD and relays elsewhere) */
    x->gps_loc = 1;
    x->slot_s = 60;
    x->qso_mode = PDX_QSO_ANSWER;
    x->qso_cq_every = 2;
    x->qso_tries = 4;
}

void pdx_json_safe(char *s)
{
    for (; *s; s++) if (*s < 32 || *s > 126 || *s == '"' || *s == '\\') *s = '_';
}

static bool name_ok(const char *s)
{
    const size_t n = strlen(s);
    if (n < 5 || n >= PDX_EXT_SD_NAME || strcasecmp(s + n - 4, ".bin")) return false;
    for (size_t i = 0; i < n; i++)
        if (s[i] < 32 || s[i] > 126 || s[i] == '"' || s[i] == '\\' || s[i] == '/' || s[i] == '|') return false;
    return true;
}

static void sanitize(pdx_ext_t *x)
{
    x->sta_ssid[sizeof(x->sta_ssid) - 1] = 0;
    x->sta_pass[sizeof(x->sta_pass) - 1] = 0;
    if (x->sd_n > PDX_EXT_SD_N) x->sd_n = 0;
    for (int i = 0; i < PDX_EXT_SD_N; i++) x->sd[i][PDX_EXT_SD_NAME - 1] = 0;
    if (x->mute_n < 1 || x->mute_n > 10) x->mute_n = 2;
    if (x->mute_hold_min > 240) x->mute_hold_min = 10;
    if (x->mute_sr_tol < 1 || x->mute_sr_tol > 30) x->mute_sr_tol = 10;
    if (x->slot_s != 30 && x->slot_s != 60 && x->slot_s != 120) x->slot_s = 60;
    if (x->slot_par > 1) x->slot_par = 0;
    if (x->qso_mode > 1) x->qso_mode = 0;
    if (x->qso_cq_every < 1 || x->qso_cq_every > 10) x->qso_cq_every = 2;
    if (x->qso_tries < 1 || x->qso_tries > 10) x->qso_tries = 4;
    if (x->gps_pin > 48) x->gps_pin = 14;
}

bool pdx_ext_load(void)
{
    pdx_ext_defaults(&pdx_ext);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    pdx_ext_t tmp;
    size_t len = sizeof(tmp);
    const esp_err_t e = nvs_get_blob(h, NVS_KEY, &tmp, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(tmp) || tmp.version != PDX_EXT_VERSION) return false;
    sanitize(&tmp);
    pdx_ext = tmp;
    return true;
}

bool pdx_ext_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, NVS_KEY, &pdx_ext, sizeof(pdx_ext));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}

void pdx_ext_print(void)
{
    const pdx_ext_t *x = &pdx_ext;
    printf("EXT SD playlist (%u):", x->sd_n);
    for (int i = 0; i < x->sd_n; i++) printf(" %s", x->sd[i]);
    printf("%s\n", x->sd_n ? "" : " empty");
    printf("EXT Wi-Fi client %s, network \"%s\", password %s\n", x->sta_on ? "ON" : "OFF", x->sta_ssid,
           x->sta_pass[0] ? "set" : "absent");
    printf("EXT Parrot Mute %s: %u replies, same callsign ignored for %u min, SR +-%u%%\n", x->mute_on ? "ON" : "OFF",
           x->mute_n, x->mute_hold_min, x->mute_sr_tol);
    printf("EXT GPS %s on GPIO%u%s | slot %s %u s, TX in %s slots\n", x->gps_on ? "ON" : "OFF", x->gps_pin,
           x->gps_loc ? " (locator from the GPS)" : "", x->slot_on ? "ON" : "OFF", x->slot_s,
           x->slot_par == PDX_SLOT_PAR_EVEN ? "even" : "odd");
    printf("EXT automatic QSO %s: %s, CQ every %u TX slots, at most %u repetitions per step\n",
           x->qso_on ? "ON" : "OFF", x->qso_mode == PDX_QSO_CQ ? "calls CQ" : "reply only", x->qso_cq_every,
           x->qso_tries);
}

static const char *const KEYS[] = {"sdlist", "wsta", "wssid", "wspass", "mute", "muten", "muteh", "mutetol", "gps",
                                   "gpspin", "gpsloc", "slot", "slots", "slotpar", "qso", "qsomode", "qsoevery",
                                   "qsotries"};

bool pdx_ext_key(const char *key)
{
    for (size_t i = 0; i < sizeof(KEYS) / sizeof(KEYS[0]); i++) if (!strcasecmp(key, KEYS[i])) return true;
    return false;
}

static int onoff(const char *v)
{
    if (!strcasecmp(v, "on") || !strcmp(v, "1")) return 1;
    if (!strcasecmp(v, "off") || !strcmp(v, "0")) return 0;
    return -1;
}

static bool num(const char *v, long lo, long hi, long *o)
{
    char *e;
    const long x = strtol(v, &e, 10);
    if (e == v || *e || x < lo || x > hi) return false;
    *o = x;
    return true;
}

const char *pdx_ext_set(const char *key, const char *value)
{
    pdx_ext_t x = pdx_ext;
    long v;
    int b;
    if (!strcasecmp(key, "sdlist")) {                 /* names separated by "|" ("" or "-" = empty playlist) */
        x.sd_n = 0;
        memset(x.sd, 0, sizeof(x.sd));
        if (value[0] && strcmp(value, "-")) {
            const char *p = value;
            while (*p) {
                const char *q = strchr(p, '|');
                const size_t n = q ? (size_t)(q - p) : strlen(p);
                if (n) {
                    if (x.sd_n >= PDX_EXT_SD_N) return "playlist: at most 8 files";
                    if (n >= PDX_EXT_SD_NAME) return "playlist: name too long (maximum 47 characters)";
                    memcpy(x.sd[x.sd_n], p, n);
                    x.sd[x.sd_n][n] = 0;
                    if (!name_ok(x.sd[x.sd_n])) return "playlist: .bin names without / | \" \\";
                    x.sd_n++;
                }
                if (!q) break;
                p = q + 1;
            }
        }
    } else if (!strcasecmp(key, "wsta")) {
        if ((b = onoff(value)) < 0) return "wsta on|off";
        x.sta_on = (uint8_t)b;
    } else if (!strcasecmp(key, "wssid")) {
        const size_t n = strlen(value);
        if (n > 32) return "wssid: at most 32 characters";
        for (size_t i = 0; i < n; i++) if (value[i] < 32 || value[i] > 126) return "wssid: characters not allowed";
        strcpy(x.sta_ssid, value);
    } else if (!strcasecmp(key, "wspass")) {         /* "-" = open network, no password */
        if (!strcmp(value, "-")) x.sta_pass[0] = 0;
        else {
            const size_t n = strlen(value);
            if (n < 8 || n > 63) return "wspass: 8 to 63 characters (- = open network)";
            strcpy(x.sta_pass, value);
        }
    } else if (!strcasecmp(key, "mute")) {
        if ((b = onoff(value)) < 0) return "mute on|off";
        x.mute_on = (uint8_t)b;
    } else if (!strcasecmp(key, "muten")) {
        if (!num(value, 1, 10, &v)) return "muten 1..10 replies";
        x.mute_n = (uint8_t)v;
    } else if (!strcasecmp(key, "muteh")) {
        if (!num(value, 0, 240, &v)) return "muteh 0..240 min";
        x.mute_hold_min = (uint8_t)v;
    } else if (!strcasecmp(key, "mutetol")) {
        if (!num(value, 1, 30, &v)) return "mutetol 1..30 %";
        x.mute_sr_tol = (uint8_t)v;
    } else if (!strcasecmp(key, "gps")) {
        if ((b = onoff(value)) < 0) return "gps on|off";
        x.gps_on = (uint8_t)b;
    } else if (!strcasecmp(key, "gpspin")) {
        /* only free pins on the S3 CAM: 14 (recommended), 2, 3, 19, 20, 45, 46 */
        if (!num(value, 0, 48, &v) || !(v == 14 || v == 2 || v == 3 || v == 19 || v == 20 || v == 45 || v == 46))
            return "gpspin 14 (recommended), 2, 3, 19, 20, 45, 46";
        x.gps_pin = (uint8_t)v;
    } else if (!strcasecmp(key, "gpsloc")) {
        if ((b = onoff(value)) < 0) return "gpsloc on|off";
        x.gps_loc = (uint8_t)b;
    } else if (!strcasecmp(key, "slot")) {
        if ((b = onoff(value)) < 0) return "slot on|off";
        x.slot_on = (uint8_t)b;
    } else if (!strcasecmp(key, "slots")) {
        if (!num(value, 30, 120, &v) || (v != 30 && v != 60 && v != 120)) return "slots 30, 60 o 120 s";
        x.slot_s = (uint16_t)v;
    } else if (!strcasecmp(key, "slotpar")) {
        if (!strcasecmp(value, "even") || !strcmp(value, "0")) x.slot_par = PDX_SLOT_PAR_EVEN;
        else if (!strcasecmp(value, "odd") || !strcmp(value, "1")) x.slot_par = PDX_SLOT_PAR_ODD;
        else return "slotpar even|odd";
    } else if (!strcasecmp(key, "qso")) {
        if ((b = onoff(value)) < 0) return "qso on|off";
        x.qso_on = (uint8_t)b;
    } else if (!strcasecmp(key, "qsomode")) {
        if (!strcasecmp(value, "answer")) x.qso_mode = PDX_QSO_ANSWER;
        else if (!strcasecmp(value, "cq")) x.qso_mode = PDX_QSO_CQ;
        else return "qsomode answer|cq";
    } else if (!strcasecmp(key, "qsoevery")) {
        if (!num(value, 1, 10, &v)) return "qsoevery 1..10";
        x.qso_cq_every = (uint8_t)v;
    } else if (!strcasecmp(key, "qsotries")) {
        if (!num(value, 1, 10, &v)) return "qsotries 1..10";
        x.qso_tries = (uint8_t)v;
    } else return "unknown key";
    pdx_ext = x;
    return NULL;
}

int pdx_ext_json(char *b, unsigned n)
{
    const pdx_ext_t *x = &pdx_ext;
    int k = snprintf(b, n, "{\"sd\":[");
    for (int i = 0; i < x->sd_n && (unsigned)k + PDX_EXT_SD_NAME + 4 < n; i++) {
        char s[PDX_EXT_SD_NAME];
        snprintf(s, sizeof(s), "%s", x->sd[i]);
        pdx_json_safe(s);
        k += snprintf(b + k, n - k, "%s\"%s\"", i ? "," : "", s);
    }
    char ssid[34];
    memcpy(ssid, x->sta_ssid, 33);
    ssid[33] = 0;
    pdx_json_safe(ssid);
    if ((unsigned)k < n)
        k += snprintf(b + k, n - k,
                      "],\"wsta\":%d,\"wssid\":\"%s\",\"wspass\":%d,\"mute\":%d,\"muten\":%u,\"muteh\":%u,\"mutetol\":%u,"
                      "\"gps\":%d,\"gpspin\":%u,\"gpsloc\":%d,\"slot\":%d,\"slots\":%u,\"slotpar\":\"%s\",\"qso\":%d,"
                      "\"qsomode\":\"%s\",\"qsoevery\":%u,\"qsotries\":%u}",
                      x->sta_on, ssid, x->sta_pass[0] ? 1 : 0, x->mute_on, x->mute_n, x->mute_hold_min, x->mute_sr_tol,
                      x->gps_on, x->gps_pin, x->gps_loc, x->slot_on, x->slot_s,
                      x->slot_par == PDX_SLOT_PAR_EVEN ? "even" : "odd", x->qso_on,
                      x->qso_mode == PDX_QSO_CQ ? "cq" : "answer", x->qso_cq_every, x->qso_tries);
    return k;
}

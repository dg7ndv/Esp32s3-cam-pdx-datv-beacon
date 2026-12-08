/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Crystal correction: see xtal_cal.h. */
#include "xtal_cal.h"
#include "beacon_cfg.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "chip_temp.h"
#include "esp_timer.h"
#include "nvs.h"

#define NVS_NS  "beacon"
#define NVS_KEY "xtal"

pdx_xtal_t pdx_xtal = {.version = PDX_XTAL_VERSION, .tref = 50.0f};

static float t_last = NAN;
static int64_t t_when;

static void defaults(pdx_xtal_t *x)
{
    memset(x, 0, sizeof(*x));
    x->version = PDX_XTAL_VERSION;
    x->tref = 50.0f;
}

static bool sane(const pdx_xtal_t *x)
{
    return isfinite(x->p0) && fabsf(x->p0) <= PDX_XTAL_PPM_MAX && isfinite(x->c1) && fabsf(x->c1) <= 5.0f &&
           isfinite(x->c2) && fabsf(x->c2) <= 0.5f && isfinite(x->tref) && x->tref >= -20.0f && x->tref <= 120.0f;
}

bool pdx_xtal_load(void)
{
    defaults(&pdx_xtal);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    pdx_xtal_t tmp;
    size_t len = sizeof(tmp);
    const esp_err_t e = nvs_get_blob(h, NVS_KEY, &tmp, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(tmp) || tmp.version != PDX_XTAL_VERSION || !sane(&tmp)) return false;
    tmp.on = tmp.on ? 1 : 0;
    pdx_xtal = tmp;
    return true;
}

bool pdx_xtal_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, NVS_KEY, &pdx_xtal, sizeof(pdx_xtal));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}

float pdx_xtal_temp(void)
{
    const int64_t now = esp_timer_get_time();
    if (isnan(t_last) || now - t_when > 1000000) {
        const float t = pdx_temp_read();
        if (!isnan(t)) { t_last = t; t_when = now; }
    }
    return t_last;
}

float pdx_xtal_ppm(void)
{
    if (!pdx_xtal.on) return 0.0f;
    float e = pdx_xtal.p0;
    const float t = pdx_xtal_temp();
    if (!isnan(t)) {
        const float d = t - pdx_xtal.tref;
        e += pdx_xtal.c1 * d + pdx_xtal.c2 * d * d;
    }
    if (e > PDX_XTAL_PPM_MAX) e = PDX_XTAL_PPM_MAX;
    if (e < -PDX_XTAL_PPM_MAX) e = -PDX_XTAL_PPM_MAX;
    return e;
}

int32_t pdx_xtal_corr_hz(uint64_t f_hz)
{
    const double e = pdx_xtal_ppm();
    if (e == 0.0) return 0;
    return (int32_t)llround((double)f_hz / (1.0 + e * 1e-6) - (double)f_hz);
}

void pdx_xtal_print(void)
{
    const float t = pdx_xtal_temp();
    printf("XTAL %s | p0 %+.3f ppm at %.1f C | c1 %+.4f ppm/C | c2 %+.5f ppm/C^2 | chip %.1f C -> %+.3f ppm = %+d Hz "
           "at 2375 MHz\n",
           pdx_xtal.on ? "on" : "off", (double)pdx_xtal.p0, (double)pdx_xtal.tref, (double)pdx_xtal.c1,
           (double)pdx_xtal.c2, isnan(t) ? -99.0 : (double)t, (double)pdx_xtal_ppm(),
           (int)pdx_xtal_corr_hz(2375000000ull));
}

bool pdx_xtal_key(const char *key) { return !strncasecmp(key, "xtal", 4); }

static bool parse_f(const char *v, float lo, float hi, float *o)
{
    char *e;
    const double x = pdx_strtod_dec(v, &e);
    if (e == v || *e || !(x >= lo && x <= hi)) return false;
    *o = (float)x;
    return true;
}

const char *pdx_xtal_set(const char *key, const char *value)
{
    pdx_xtal_t x = pdx_xtal;
    if (!strcasecmp(key, "xtal")) {
        if (!strcasecmp(value, "on") || !strcmp(value, "1")) x.on = 1;
        else if (!strcasecmp(value, "off") || !strcmp(value, "0")) x.on = 0;
        else return "xtal on|off";
    } else if (!strcasecmp(key, "xtalp0")) {
        if (!parse_f(value, -PDX_XTAL_PPM_MAX, PDX_XTAL_PPM_MAX, &x.p0)) return "xtalp0 -100..100 ppm";
    } else if (!strcasecmp(key, "xtalc1")) {
        if (!parse_f(value, -5.0f, 5.0f, &x.c1)) return "xtalc1 -5..5 ppm/C";
    } else if (!strcasecmp(key, "xtalc2")) {
        if (!parse_f(value, -0.5f, 0.5f, &x.c2)) return "xtalc2 -0.5..0.5 ppm/C^2";
    } else if (!strcasecmp(key, "xtaltref")) {
        if (!parse_f(value, -20.0f, 120.0f, &x.tref)) return "xtaltref -20..120 C";
    } else return "unknown crystal correction key";
    pdx_xtal = x;
    return NULL;
}

int pdx_xtal_json(char *b, unsigned n)
{
    const float t = pdx_xtal_temp();
    return snprintf(b, n, "{\"on\":%d,\"p0\":%.3f,\"c1\":%.4f,\"c2\":%.5f,\"tref\":%.1f,\"t\":%.1f,\"ppm\":%.3f,\"hz\":%d}",
                    pdx_xtal.on, (double)pdx_xtal.p0, (double)pdx_xtal.c1, (double)pdx_xtal.c2, (double)pdx_xtal.tref,
                    isnan(t) ? -99.0 : (double)t, (double)pdx_xtal_ppm(), (int)pdx_xtal_corr_hz(2375000000ull));
}

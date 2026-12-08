/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control T2b: decision, reply texts and execution (see tele_cmd.h). */
#include "tele_cmd.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include "esp_attr.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "chip_temp.h"
#include "media_store.h"
#include "subtone_det.h"

/* state across software reboots (RTC, lost only when power is removed) */
#define TRT_MAGIC 0x54454C31u
typedef struct {
    uint32_t magic;
    uint32_t acc_s;                 /* seconds from power-on until the last software reboot */
    uint32_t last_cmd_s;            /* tele_now_s() of the last executed command (for the return to the base frequency) */
    int8_t ch;                      /* channel of the decision (-1 = none) */
    uint8_t fn, verdict, pending;
    char call[16];                  /* base callsign of whoever commanded */
    float snr[2], lvl[2], seconds;  /* tones of the channel (for the TEST) */
    uint32_t crc;
} trt_t;
RTC_NOINIT_ATTR static trt_t trt;

static uint32_t trt_crc(void) { return esp_rom_crc32_le(0, (const uint8_t *)&trt, offsetof(trt_t, crc)); }
static void trt_seal(void) { trt.magic = TRT_MAGIC; trt.crc = trt_crc(); }
static uint32_t uptime_s(void) { return (uint32_t)(esp_timer_get_time() / 1000000); }

void tele_rt_boot(bool sw_reset)
{
    if (!sw_reset || trt.magic != TRT_MAGIC || trt.crc != trt_crc()) {
        memset(&trt, 0, sizeof(trt));
        trt.ch = -1;
        trt_seal();
    }
}

void tele_rt_before_reboot(void)
{
    trt.acc_s += uptime_s();
    trt_seal();
}

uint32_t tele_now_s(void) { return trt.acc_s + uptime_s(); }
int tele_verdict(void) { return trt.pending ? trt.verdict : TV_NONE; }
bool tele_pending(void) { return trt.pending && trt.verdict != TV_NONE; }
void tele_clear(void) { trt.pending = 0; trt.ch = -1; trt_seal(); }

static bool has_pin(const char *provider, const char *pin)
{
    if (!pin[0]) return true;
    const size_t n = strlen(pin);
    for (const char *p = provider; *p; p++)
        if (!strncasecmp(p, pin, n)) return true;
    return false;
}

static int ch_of(int fn)
{
    for (int i = 0; i < PDX_TELE_CH; i++) if (pdx_tele.ch_fn[i] == fn) return i;
    return -1;
}

static const char *const VNAME[] = {"no command", "remote control off", "channel without function",
                                    "callsign not authorized", "PIN missing", "QSY without QSY menu",
                                    "frequency not set", "valid"};

void tele_decide(const char *call, const char *provider, const tele_report_t *tr, bool qsy_window)
{
    memset(&trt.call, 0, sizeof(trt.call));
    pdx_tele_base_call(call, trt.call, sizeof(trt.call));
    trt.ch = -1;
    trt.fn = PDX_TF_NONE;
    trt.verdict = TV_NONE;
    trt.pending = 1;
    const int ch = tr && !tr->error ? tr->res.channel : -1;
    if (ch >= 0 && ch < PDX_TELE_CH) {
        int a, b;
        st_channel_tones(ch, &a, &b);
        trt.ch = (int8_t)ch;
        trt.snr[0] = tr->res.snr_db[a]; trt.snr[1] = tr->res.snr_db[b];
        trt.lvl[0] = tr->res.level_dbfs[a]; trt.lvl[1] = tr->res.level_dbfs[b];
        trt.seconds = tr->res.seconds;
        trt.fn = pdx_tele.ch_fn[ch];
        if (!pdx_tele.enabled) trt.verdict = TV_TELE_OFF;
        else if (trt.fn == PDX_TF_NONE) trt.verdict = TV_UNASSIGNED;
        else if (!pdx_tele_authorized(call)) trt.verdict = TV_UNAUTH;
        else if (!has_pin(provider ? provider : "", pdx_tele.pin)) trt.verdict = TV_PIN;
        else if (trt.fn >= PDX_TF_QSY1 && trt.fn <= PDX_TF_QSY6 && !qsy_window) trt.verdict = TV_QSY_NOT_ARMED;
        else if (trt.fn >= PDX_TF_QSY1 && trt.fn <= PDX_TF_QSY6 && !pdx_tele.qsy_khz[trt.fn - PDX_TF_QSY1]) trt.verdict = TV_QSY_UNSET;
        else trt.verdict = TV_OK;
    }
    trt_seal();
    char l[160];
    tele_decision_line(l, sizeof(l));
    printf("%s\n", l);
}

void tele_decision_line(char *out, unsigned n)
{
    if (!trt.pending || trt.ch < 0) { snprintf(out, n, "TELE no channel: normal QSO"); return; }
    snprintf(out, n, "TELE CH%02d %s from %s: %s (S/N %.1f/%.1f dB)", trt.ch, pdx_tele_fn_label(trt.fn), trt.call,
             VNAME[trt.verdict < 8 ? trt.verdict : 0], (double)trt.snr[0], (double)trt.snr[1]);
}

/* ------------------------------------------------------------ commands (on copies for the texts, on the real data to execute) */

static const uint32_t SR_CYCLE[] = {125000, 250000, 333000, 500000};

static void sr_next(pdx_cfg_t *c)
{
    const uint32_t now = pdx_cfg_sr(c);
    uint32_t want = SR_CYCLE[0];
    for (unsigned i = 0; i < 4; i++) if (SR_CYCLE[i] == now) want = SR_CYCLE[(i + 1) % 4];
    char v[8];
    snprintf(v, sizeof(v), "%u", (unsigned)(want / 1000u));
    pdx_cfg_set(c, "sr", v);
}

/* level of d dB, within the beacon limits; false if it was already at the limit */
static bool level_step(pdx_cfg_t *c, double d)
{
    double lv = pdx_amp_to_level(c->amp) + d;
    if (lv > PDX_LEVEL_CFG_MAX_DB) lv = PDX_LEVEL_CFG_MAX_DB;
    if (lv < PDX_LEVEL_MIN_DB) lv = PDX_LEVEL_MIN_DB;
    const int a = pdx_level_to_amp(lv);
    if (a < 1 || a == c->amp) return false;
    c->amp = (int16_t)a;
    return true;
}

/* applies the command to c and t; l1/l2 = reply lines; returns TN_* */
static int apply(pdx_cfg_t *c, pdx_tele_t *t, char *l1, char *l2, unsigned n)
{
    const int ch = trt.ch;
    l2[0] = 0;
    snprintf(l1, n, "OK CH%02d %s", ch, pdx_tele_fn_label(trt.fn));
    switch (trt.fn) {
    case PDX_TF_HELP:
        snprintf(l2, n, "LISTENING 30 s: SEND NEXT CHANNEL");
        return TN_LISTEN30;
    case PDX_TF_RESUME:
        t->off = 0;
        snprintf(l2, n, "BEACON CYCLE RESTARTS NOW");
        return TN_CYCLE;
    case PDX_TF_OFF: {
        t->off = 1;
        const int r = ch_of(PDX_TF_RESUME);
        if (r >= 0) snprintf(l2, n, "LISTENING ONLY - CH%02d TO RESUME", r);
        else snprintf(l2, n, "LISTENING ONLY");
        return TN_OFF;
    }
    case PDX_TF_QSY_MENU:
        snprintf(l2, n, "LISTENING %u s FOR F1-F6", (unsigned)PDX_TELE_QSY_WINDOW_S);
        return TN_LISTEN_QSY;
    case PDX_TF_QSY1: case PDX_TF_QSY2: case PDX_TF_QSY3: case PDX_TF_QSY4: case PDX_TF_QSY5: case PDX_TF_QSY6: {
        const uint32_t f = t->qsy_khz[trt.fn - PDX_TF_QSY1];
        if (!t->base_khz) t->base_khz = c->freq_khz;
        c->freq_khz = f;
        if (t->base_khz == f) t->base_khz = 0;               /* back at the base: no QSY active */
        if (t->base_khz && t->ret_h)
            snprintf(l2, n, "NOW %.3f MHz, BASE IN %uh", f / 1000.0, t->ret_h);
        else snprintf(l2, n, "NOW %.3f MHz", f / 1000.0);
        return t->off ? TN_OFF : TN_CYCLE;
    }
    case PDX_TF_LVL_DOWN: case PDX_TF_LVL_UP:
        if (level_step(c, trt.fn == PDX_TF_LVL_UP ? 3.0 : -3.0)) snprintf(l2, n, "NEW LEVEL %.1f dB", pdx_amp_to_level(c->amp));
        else snprintf(l2, n, "LEVEL AT LIMIT %.1f dB", pdx_amp_to_level(c->amp));
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_SR_NEXT:
        sr_next(c);
        snprintf(l2, n, "NEW SR %u kS FROM NEXT CYCLE", (unsigned)(pdx_cfg_sr(c) / 1000u));
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_STATUS:
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_MONO_STD:
        c->mono_src = PDX_MONO_STD;
        snprintf(l2, n, "STANDARD TEST CARD IN THE CYCLE");
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_MONO_USR:
        if (pdx_media_map(PDX_MEDIA_ES_USR, NULL)) {
            c->mono_src = PDX_MONO_USR_VIDEO;
            snprintf(l2, n, "USER VIDEO IN THE CYCLE");
        } else snprintf(l2, n, "NO USER VIDEO: UNCHANGED");
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_CAM:
        if (c->cam_s) {
            t->cam_saved_s = c->cam_s;
            c->cam_s = 0;
            if (!c->mono_s) c->mono_s = 30;                  /* the cycle must not stay empty */
            snprintf(l2, n, "CAMERA OFF");
        } else {
            c->cam_s = t->cam_saved_s ? t->cam_saved_s : 30;
            snprintf(l2, n, "CAMERA ON %u s", c->cam_s);
        }
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_SAFE: {
        pdx_cfg_t safe;
        if (!pdx_tele_safe_load(&safe)) { snprintf(l2, n, "NO SAFE CONFIG: UNCHANGED"); return t->off ? TN_OFF : TN_CYCLE; }
        safe.auto_tx = c->auto_tx;                          /* access stays as it is */
        memcpy(safe.ap_pass, c->ap_pass, sizeof(safe.ap_pass));
        *c = safe;
        t->base_khz = 0;
        snprintf(l2, n, "%.3f MHz SR%u %.1f dB", c->freq_khz / 1000.0, (unsigned)(pdx_cfg_sr(c) / 1000u),
                 pdx_amp_to_level(c->amp));
        return t->off ? TN_OFF : TN_CYCLE;
    }
    case PDX_TF_REBOOT:
        snprintf(l2, n, "RESTART AFTER THIS REPLY");
        return TN_RESTART;
    case PDX_TF_TEST:
        return t->off ? TN_OFF : TN_CYCLE;
    case PDX_TF_WIFI:
        snprintf(l1, n, "OK CH%02d WIFI SETUP %u MIN", ch, (unsigned)(PDX_TELE_WIFI_S / 60u));
        snprintf(l2, n, "%.12s-BEACON 192.168.4.1", c->callsign);
        return TN_WIFI;
    default:
        return t->off ? TN_OFF : TN_CYCLE;
    }
}

/* ------------------------------------------------------------ reply texts */

/* labels of the HELP table: at most 9 characters, 13-wide columns (3 x 13 = 39 of 40) */
static const char *help_label(int fn)
{
    static const char *const L[PDX_TF_N] = {"-", "HELP", "RESUME", "BCN OFF", "QSY MENU", "QSY F1", "QSY F2", "QSY F3",
                                             "QSY F4", "QSY F5", "QSY F6", "LVL -3dB", "LVL +3dB", "SR NEXT", "STATUS",
                                             "MONO STD", "MONO USER", "CAMERA", "SAFE CFG", "REBOOT", "TEST", "WIFI"};
    return fn >= 0 && fn < PDX_TF_N ? L[fn] : "-";
}

static void page_header(tele_texts_t *x, const char *service, const char *what, const char *qrk)
{
    snprintf(x->page[0], sizeof(x->page[0]), "!%s %s", service, what);
    snprintf(x->page[1], sizeof(x->page[1]), "%s", qrk);
    x->page_n = 2;
}

static void page_add(tele_texts_t *x, const char *s)
{
    if (x->page_n < TELE_PAGE_LINES) snprintf(x->page[x->page_n++], sizeof(x->page[0]), "%.40s", s);   /* 40 characters = 320 px */
}

void tele_reply_texts(const pdx_cfg_t *cfg, const char *service, const char *qrk, tele_texts_t *x)
{
    memset(x, 0, sizeof(*x));
    if (!trt.pending || trt.ch < 0) return;
    const unsigned n = sizeof(x->cmd1);
    const int ch = trt.ch;
    switch (trt.verdict) {
    case TV_TELE_OFF: snprintf(x->cmd1, n, "CH%02d RECEIVED: TELECONTROL OFF", ch); return;
    case TV_UNASSIGNED: snprintf(x->cmd1, n, "CH%02d NOT ASSIGNED", ch); return;
    case TV_UNAUTH: snprintf(x->cmd1, n, "CMD CH%02d %s", ch, pdx_tele_fn_label(trt.fn));
                    snprintf(x->cmd2, n, "%s NOT AUTHORIZED", trt.call); return;
    case TV_PIN: snprintf(x->cmd1, n, "CMD CH%02d %s: WRONG PIN", ch, pdx_tele_fn_label(trt.fn)); return;
    case TV_QSY_NOT_ARMED: {
        const int m = ch_of(PDX_TF_QSY_MENU);
        snprintf(x->cmd1, n, "CMD CH%02d %s REFUSED", ch, pdx_tele_fn_label(trt.fn));
        if (m >= 0) snprintf(x->cmd2, n, "SEND CH%02d QSY MENU FIRST", m);
        else snprintf(x->cmd2, n, "NO QSY MENU CHANNEL");
        return;
    }
    case TV_QSY_UNSET: snprintf(x->cmd1, n, "CMD CH%02d: F%d NOT SET", ch, trt.fn - PDX_TF_QSY1 + 1); return;
    case TV_OK: break;
    default: return;
    }
    /* valid command: preview on copies */
    pdx_cfg_t c = *cfg;
    pdx_tele_t t = pdx_tele;
    char l1[41], l2[41], s[48];
    apply(&c, &t, l1, l2, sizeof(l1));
    switch (trt.fn) {
    case PDX_TF_HELP:
        page_header(x, service, "TELECONTROL HELP", qrk);
        for (int r = 0; r < 7; r++) {
            char a[3][14];
            for (int k = 0; k < 3; k++) {
                const int c3 = r + 7 * k;
                snprintf(a[k], sizeof(a[k]), "%02d %s", c3, help_label(pdx_tele.ch_fn[c3]));
            }
            snprintf(s, sizeof(s), "%-13s%-13s%s", a[0], a[1], a[2]);
            page_add(x, s);
        }
        page_add(x, "!LISTENING 30 s: SEND NEXT CHANNEL");
        return;
    case PDX_TF_QSY_MENU:
        page_header(x, service, "QSY MENU", qrk);
        snprintf(s, sizeof(s), "NOW %.3f MHz%s", cfg->freq_khz / 1000.0, pdx_tele.base_khz ? "" : " (BASE)");
        if (pdx_tele.base_khz) snprintf(s + strlen(s), sizeof(s) - strlen(s), " BASE %.3f", pdx_tele.base_khz / 1000.0);
        page_add(x, s);
        for (int i = 0; i < PDX_TELE_QSY; i++) {
            const int cc = ch_of(PDX_TF_QSY1 + i);
            if (!pdx_tele.qsy_khz[i]) snprintf(s, sizeof(s), "F%d  -", i + 1);
            else if (cc < 0) snprintf(s, sizeof(s), "F%d  %.3f MHz  (NO CHANNEL)", i + 1, pdx_tele.qsy_khz[i] / 1000.0);
            else snprintf(s, sizeof(s), "F%d  %.3f MHz  -> SEND CH%02d", i + 1, pdx_tele.qsy_khz[i] / 1000.0, cc);
            page_add(x, s);
        }
        snprintf(s, sizeof(s), "!LISTENING %u s FOR YOUR CHOICE", (unsigned)PDX_TELE_QSY_WINDOW_S);
        page_add(x, s);
        return;
    case PDX_TF_STATUS: {
        page_header(x, service, "STATUS", qrk);
        snprintf(s, sizeof(s), "%.3f MHz SR%u %s %.1f dB", cfg->freq_khz / 1000.0, (unsigned)(pdx_cfg_sr(cfg) / 1000u),
                 cfg->fec, pdx_amp_to_level(cfg->amp));
        page_add(x, s);
        const float tc = pdx_temp_read();
        const uint32_t up = tele_now_s() / 60u;
        if (isnan(tc)) snprintf(s, sizeof(s), "TEMP --  UP %uh%02um", (unsigned)(up / 60), (unsigned)(up % 60));
        else snprintf(s, sizeof(s), "TEMP %dC  UP %uh%02um", (int)lroundf(tc), (unsigned)(up / 60), (unsigned)(up % 60));
        page_add(x, s);
        static const char *const src[] = {"STD", "VIDEO", "IMAGE", "LIVE"};
        snprintf(s, sizeof(s), "MONO %s %us  CAM %us  PAUSE %us", src[cfg->mono_src % 4], cfg->mono_s, cfg->cam_s, cfg->pause_s);
        page_add(x, s);
        snprintf(s, sizeof(s), "PARROT %s  REPLY %us", cfg->parrot_on ? "ON" : "OFF", cfg->parrot_reply);
        page_add(x, s);
        if (pdx_tele.base_khz) snprintf(s, sizeof(s), "QSY ACTIVE, BASE %.3f IN %uh", pdx_tele.base_khz / 1000.0, pdx_tele.ret_h);
        else snprintf(s, sizeof(s), "ON BASE FREQUENCY");
        page_add(x, s);
        page_add(x, pdx_tele.off ? "BEACON OFF: LISTENING ONLY" : "BEACON CYCLE ON");
        page_add(x, "!STATUS OK: BACK TO THE CYCLE");
        if (pdx_tele.off) snprintf(x->page[x->page_n - 1], sizeof(x->page[0]), "!STATUS OK: BACK TO LISTENING");
        return;
    }
    case PDX_TF_TEST: {
        page_header(x, service, "TONE TEST", qrk);
        int a, b;
        st_channel_tones(ch, &a, &b);
        snprintf(s, sizeof(s), "CH%02d  %.1f + %.1f Hz", ch, (double)st_tones_hz[a], (double)st_tones_hz[b]);
        page_add(x, s);
        snprintf(s, sizeof(s), "S/N %.1f / %.1f dB", (double)trt.snr[0], (double)trt.snr[1]);
        page_add(x, s);
        snprintf(s, sizeof(s), "LEVEL %.1f / %.1f dBFS", (double)trt.lvl[0], (double)trt.lvl[1]);
        page_add(x, s);
        snprintf(s, sizeof(s), "AUDIO ANALYSED %.1f s", (double)trt.seconds);
        page_add(x, s);
        page_add(x, pdx_tele.off ? "!TEST OK: BACK TO LISTENING" : "!TEST OK: BACK TO THE CYCLE");
        return;
    }
    default:
        snprintf(x->cmd1, n, "%s", l1);
        snprintf(x->cmd2, n, "%s", l2);
        return;
    }
}

int tele_execute(pdx_cfg_t *cfg, bool persist)
{
    if (!trt.pending || trt.verdict != TV_OK) {
        const bool off = pdx_tele.off;
        tele_clear();
        return off ? TN_OFF : TN_CYCLE;
    }
    char l1[41], l2[41];
    const int nx = apply(cfg, &pdx_tele, l1, l2, sizeof(l1));
    trt.last_cmd_s = tele_now_s();
    printf("TELE executed: %s | %s | %s\n", l1, l2, persist ? "saved" : "test, NOT saved");
    if (persist && (!pdx_cfg_save(cfg) || !pdx_tele_save())) printf("TELE ERR saving NVS\n");
    tele_clear();
    return nx;
}

bool tele_check_return(pdx_cfg_t *cfg, bool persist)
{
    if (!pdx_tele.base_khz || !pdx_tele.ret_h) return false;
    const uint32_t now = tele_now_s(), since = now - (now >= trt.last_cmd_s ? trt.last_cmd_s : now);
    if (since < (uint32_t)pdx_tele.ret_h * 3600u) return false;
    printf("TELE %u h without commands: return to base frequency %.3f MHz (from %.3f)\n", pdx_tele.ret_h,
           pdx_tele.base_khz / 1000.0, cfg->freq_khz / 1000.0);
    cfg->freq_khz = pdx_tele.base_khz;
    pdx_tele.base_khz = 0;
    if (persist && (!pdx_cfg_save(cfg) || !pdx_tele_save())) printf("TELE ERR saving NVS\n");
    return true;
}

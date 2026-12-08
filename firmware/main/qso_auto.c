/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Automatic QSO in the slots: see qso_auto.h. */
#include "qso_auto.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "esp_attr.h"
#include "esp_rom_crc.h"
#include "nvs.h"
#include "pdx_time.h"
#include "tele_cfg.h"

/* ------------------------------------------------------------------------------------------------ messages */

static bool is_call(const char *s)
{
    int dig = 0, let = 0;
    const size_t n = strlen(s);
    if (n < 3 || n > 15) return false;
    for (size_t i = 0; i < n; i++) {
        if (s[i] >= '0' && s[i] <= '9') dig++;
        else if (s[i] >= 'A' && s[i] <= 'Z') let++;
        else if (s[i] != '/' && s[i] != '-') return false;
    }
    return dig >= 1 && let >= 2;
}

static bool is_loc(const char *s)
{
    const size_t n = strlen(s);
    if (n != 4 && n != 6) return false;
    for (size_t i = 0; i < n; i++) {
        const char c = s[i];
        if (i < 2 && !(c >= 'A' && c <= 'R')) return false;
        if ((i == 2 || i == 3) && !(c >= '0' && c <= '9')) return false;
        if (i >= 4 && !(c >= 'A' && c <= 'X')) return false;
    }
    return true;
}

static bool parse_rpt(const char *s, int *r)
{
    if ((s[0] != '+' && s[0] != '-') || !s[1]) return false;
    char *e;
    const long v = strtol(s, &e, 10);
    if (*e || v < -50 || v > 60) return false;
    *r = (int)v;
    return true;
}

bool qso_parse(const char *provider, qso_msg_t *m)
{
    memset(m, 0, sizeof(*m));
    char b[48], *w[5];
    snprintf(b, sizeof(b), "%s", provider ? provider : "");
    for (char *p = b; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
    int n = 0;
    for (char *save = NULL, *t = strtok_r(b, " ", &save); t && n < 5; t = strtok_r(NULL, " ", &save)) w[n++] = t;
    if (n < 2 || strcmp(w[0], "QSO")) return false;
    if (!strcmp(w[1], "CQ")) {                         /* the locator is optional */
        m->type = QM_CQ;
        if (n >= 3 && is_loc(w[2])) snprintf(m->loc, sizeof(m->loc), "%s", w[2]);
        return true;
    }
    if (n < 3) return false;
    if (!is_call(w[1])) return false;
    snprintf(m->to, sizeof(m->to), "%s", w[1]);
    if (!strcmp(w[2], "RR73")) { m->type = QM_RR73; return true; }
    if (!strcmp(w[2], "73")) { m->type = QM_73; return true; }
    if (w[2][0] == 'R' && parse_rpt(w[2] + 1, &m->rpt)) { m->type = QM_R; return true; }
    if (parse_rpt(w[2], &m->rpt)) {
        m->type = QM_RPT;
        if (n >= 4 && is_loc(w[3])) snprintf(m->loc, sizeof(m->loc), "%s", w[3]);
        return true;
    }
    return false;
}

void qso_format(const qso_msg_t *m, char *out, unsigned n)
{
    switch (m->type) {
    case QM_CQ: snprintf(out, n, "QSO CQ%s%s", m->loc[0] ? " " : "", m->loc); break;
    case QM_RPT: snprintf(out, n, "QSO %s %+03d%s%s", m->to, m->rpt, m->loc[0] ? " " : "", m->loc); break;
    case QM_R: snprintf(out, n, "QSO %s R%+03d", m->to, m->rpt); break;
    case QM_RR73: snprintf(out, n, "QSO %s RR73", m->to); break;
    case QM_73: snprintf(out, n, "QSO %s 73", m->to); break;
    default: snprintf(out, n, "QSO"); break;
    }
}

/* ------------------------------------------------------------------------------------------------ state */

#define QS_MAGIC 0x51534F31u                         /* "QSO1" */
typedef struct {
    uint32_t magic;
    int32_t next;                                    /* message to transmit in the next TX slot (QM_*) */
    int32_t last;                                    /* last message transmitted */
    char dx[16], dx_loc[7];
    int32_t rpt_sent, rpt_rcvd;
    uint32_t tries;                                  /* times "next" has already been transmitted without a reply */
    uint32_t cq_count;                               /* free TX slots since the last CQ */
    uint32_t crc;
} qso_state_t;
RTC_NOINIT_ATTR static qso_state_t S;

static uint32_t st_crc(void) { return esp_rom_crc32_le(0, (const uint8_t *)&S, offsetof(qso_state_t, crc)); }

void qso_reset(void)
{
    memset(&S, 0, sizeof(S));
    S.magic = QS_MAGIC;
    S.next = S.last = QM_NONE;
}

void qso_boot(void)
{
    if (S.magic != QS_MAGIC || S.crc != st_crc()) qso_reset();
    S.dx[sizeof(S.dx) - 1] = 0;
    S.dx_loc[sizeof(S.dx_loc) - 1] = 0;
}

void qso_before_reboot(void) { S.crc = st_crc(); }

const char *qso_dx(void) { return S.dx; }

static const char *const NAMES[] = {"-", "CQ", "report", "R", "RR73", "73"};

void qso_state_text(char *out, unsigned n)
{
    if (S.next == QM_NONE && !S.dx[0]) { snprintf(out, n, "idle"); return; }
    if (S.next == QM_NONE) { snprintf(out, n, "QSO with %s: waiting", S.dx); return; }
    if (S.next == QM_CQ) { snprintf(out, n, "calling CQ"); return; }
    snprintf(out, n, "QSO with %s: next to send %s (already sent %u times)", S.dx, NAMES[S.next], (unsigned)S.tries);
}

/* ------------------------------------------------------------------------------------------------ log */

#define NVS_NS "beacon"
#define NVS_KEY "qsolog"
typedef struct {
    uint32_t n;                                      /* QSOs logged in total */
    qso_log_t e[QSO_LOG_N];
} qso_book_t;

static bool book_load(qso_book_t *b)
{
    memset(b, 0, sizeof(*b));
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = sizeof(*b);
    const esp_err_t e = nvs_get_blob(h, NVS_KEY, b, &len);
    nvs_close(h);
    if (e != ESP_OK || len != sizeof(*b)) { memset(b, 0, sizeof(*b)); return false; }
    for (int i = 0; i < QSO_LOG_N; i++) { b->e[i].call[11] = 0; b->e[i].loc[6] = 0; }
    return true;
}

static bool book_save(const qso_book_t *b)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, NVS_KEY, b, sizeof(*b));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}

static void log_qso(void)
{
    qso_book_t *b = malloc(sizeof(*b));
    if (!b) return;
    book_load(b);
    qso_log_t *e = &b->e[b->n % QSO_LOG_N];
    memset(e, 0, sizeof(*e));
    e->unix_s = (uint32_t)(pdx_time_us() / 1000000);
    snprintf(e->call, sizeof(e->call), "%.11s", S.dx);
    snprintf(e->loc, sizeof(e->loc), "%s", S.dx_loc);
    e->sent = (int8_t)S.rpt_sent;
    e->rcvd = (int8_t)S.rpt_rcvd;
    b->n++;
    const bool ok = book_save(b);
    printf("QSO LOGGED #%u: %s %s reports %+d / %+d%s\n", (unsigned)b->n, S.dx, S.dx_loc, (int)S.rpt_sent,
           (int)S.rpt_rcvd, ok ? "" : " (NVS ERROR)");
    free(b);
}

int qso_log_json(char *out, unsigned n)
{
    qso_book_t *b = malloc(sizeof(*b));
    if (!b) return snprintf(out, n, "[]");
    book_load(b);
    int k = snprintf(out, n, "[");
    const uint32_t cnt = b->n < QSO_LOG_N ? b->n : QSO_LOG_N;
    for (uint32_t i = 0; i < cnt && (unsigned)k + 90 < n; i++) {
        const qso_log_t *e = &b->e[(b->n - 1 - i) % QSO_LOG_N];
        char c[12], l[7];
        snprintf(c, sizeof(c), "%s", e->call);
        snprintf(l, sizeof(l), "%s", e->loc);
        for (char *p = c; *p; p++) if (*p < 32 || *p > 126 || *p == '"' || *p == '\\') *p = '_';
        for (char *p = l; *p; p++) if (*p < 32 || *p > 126 || *p == '"' || *p == '\\') *p = '_';
        k += snprintf(out + k, n - k, "%s{\"t\":%u,\"call\":\"%s\",\"loc\":\"%s\",\"s\":%d,\"r\":%d}", i ? "," : "",
                      (unsigned)e->unix_s, c, l, e->sent, e->rcvd);
    }
    k += snprintf(out + k, n - k, "]");
    free(b);
    return k;
}

void qso_log_print(void)
{
    qso_book_t *b = malloc(sizeof(*b));
    if (!b) return;
    book_load(b);
    printf("QSOLOG %u QSOs logged (last %u):\n", (unsigned)b->n, (unsigned)QSO_LOG_N);
    const uint32_t cnt = b->n < QSO_LOG_N ? b->n : QSO_LOG_N;
    for (uint32_t i = 0; i < cnt; i++) {
        const qso_log_t *e = &b->e[(b->n - 1 - i) % QSO_LOG_N];
        printf("QSOLOG t=%u %s %s %+d/%+d\n", (unsigned)e->unix_s, e->call, e->loc, e->sent, e->rcvd);
    }
    free(b);
}

bool qso_log_clear(void)
{
    qso_book_t *b = calloc(1, sizeof(*b));
    if (!b) return false;
    const bool ok = book_save(b);
    free(b);
    return ok;
}

/* ------------------------------------------------------------------------------------------------ steps */

bool qso_tx(const char *my_loc, bool cq, unsigned cq_every, qso_msg_t *out)
{
    memset(out, 0, sizeof(*out));
    if (S.next == QM_NONE && cq) {
        if (++S.cq_count >= cq_every) { S.cq_count = 0; S.next = QM_CQ; S.dx[0] = 0; S.tries = 0; }
    }
    if (S.next == QM_NONE) return false;
    out->type = S.next;
    snprintf(out->to, sizeof(out->to), "%s", S.dx);
    if (S.next == QM_RPT) out->rpt = S.rpt_sent;
    if (S.next == QM_R) out->rpt = S.rpt_sent;
    if (S.next == QM_CQ || S.next == QM_RPT) snprintf(out->loc, sizeof(out->loc), "%.6s", my_loc ? my_loc : "");
    S.last = S.next;
    S.tries++;
    if (S.next == QM_73) { S.next = QM_NONE; }           /* the greetings are sent once: then idle */
    return true;
}

static bool same_call(const char *a, const char *b)
{
    char x[16], y[16];
    pdx_tele_base_call(a, x, sizeof(x));
    pdx_tele_base_call(b, y, sizeof(y));
    return x[0] && !strcasecmp(x, y);
}

static int clamp_rpt(float mer)
{
    if (isnan(mer)) return 0;
    const int r = (int)lroundf(mer);
    return r < -30 ? -30 : r > 40 ? 40 : r;
}

static void go(int next, const char *dx)
{
    S.next = next;
    S.tries = 0;
    if (dx) snprintf(S.dx, sizeof(S.dx), "%s", dx);
}

void qso_rx(const char *my_call, const char *from, const char *provider, float mer, unsigned max_tries)
{
    qso_msg_t m;
    const bool got = from && from[0] && qso_parse(provider, &m);
    const bool to_me = got && m.type != QM_CQ && same_call(m.to, my_call);
    const bool from_dx = got && S.dx[0] && same_call(from, S.dx);
    if (got) {
        char t[48];
        qso_format(&m, t, sizeof(t));
        printf("QSO received from %s: \"%s\"%s\n", from, t, to_me ? " (for me)" : "");
    }
    /* expected replies, in order of priority */
    if (to_me && m.type == QM_RPT && (S.last == QM_CQ || S.next == QM_NONE)) {
        /* reply to my CQ with the report: R + my report */
        snprintf(S.dx_loc, sizeof(S.dx_loc), "%s", m.loc);
        S.rpt_rcvd = m.rpt;
        S.rpt_sent = clamp_rpt(mer);
        go(QM_R, from);
        return;
    }
    if (to_me && from_dx && m.type == QM_R && (S.last == QM_RPT || S.last == QM_RR73)) {
        S.rpt_rcvd = m.rpt;
        if (S.last == QM_RPT) log_qso();                 /* reports exchanged: valid QSO */
        else if (S.tries >= max_tries) { printf("QSO %s: RR73 repeated %u times, end\n", S.dx, (unsigned)S.tries); qso_reset(); return; }
        S.next = QM_RR73;                                /* RR73 (again, if it did not hear it) */
        if (S.last == QM_RPT) S.tries = 0;
        return;
    }
    if (to_me && from_dx && m.type == QM_RR73 && S.last == QM_R) {
        log_qso();
        go(QM_73, NULL);
        return;
    }
    if (to_me && from_dx && m.type == QM_73) {
        printf("QSO %s: 73 received, end\n", S.dx);
        qso_reset();
        return;
    }
    if (got && m.type == QM_CQ && S.next == QM_NONE && (S.last == QM_NONE || S.last == QM_CQ || S.last == QM_73 ||
                                                       S.last == QM_RR73)) {
        /* a CQ while I am free: I reply with the report */
        snprintf(S.dx_loc, sizeof(S.dx_loc), "%s", m.loc);
        S.rpt_sent = clamp_rpt(mer);
        S.rpt_rcvd = 0;
        go(QM_RPT, from);
        return;
    }
    /* nothing expected */
    switch (S.last) {
    case QM_CQ:                                          /* CQ without reply: idle, call again later */
        if (S.next == QM_NONE || S.next == QM_CQ) { S.next = QM_NONE; S.last = QM_NONE; }
        break;
    case QM_RPT:
    case QM_R:
        if (S.tries >= max_tries) {
            printf("QSO with %s abandoned after %u attempts\n", S.dx, (unsigned)S.tries);
            qso_reset();
        } else {
            S.next = S.last;                             /* the same step is repeated */
        }
        break;
    case QM_RR73:                                        /* no repeated R: the other side has received, end */
    case QM_73:
        qso_reset();
        break;
    default:
        break;
    }
}

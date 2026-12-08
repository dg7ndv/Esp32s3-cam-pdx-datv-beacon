/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * MPEG-TS multiplexer (see ts_mux.h). The multiplexer time is the number of packets emitted: at constant bitrate the
 * packet n goes out at n * 1504 / rate seconds, so PCR and PTS follow the real pace of the transmitted symbols.
 * Between one beacon segment and the next (test card, camera, PiP) the time continues (plus the real pause), the PMT changes
 * version and the video changes PID according to the codec: for the receiver it is a single stream in which the program changes, not a
 * stream that restarts from zero (with PCR going backwards and an "equal" PMT the player of the Portsdown 4 stayed frozen, 30/10). */
#include "ts_mux.h"

#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "soc/rtc.h"

#define PID_PAT  0x0000
#define PID_SDT  0x0011
#define PID_PMT  0x1000
#define PID_V    0x0100                  /* H.265 */
#define PID_V264 0x0104                  /* H.264 */
#define PID_A    0x0101
#define PID_PCR  0x0102
#define LEAD_90K 90000u                  /* PES start up to 1 s before their decoding time */
#define DELAY_90K 99000u                 /* the first PTS is 1.1 s after the start of the stream */

static uint32_t crc32_mpeg(const uint8_t *p, uint32_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        crc ^= (uint32_t)p[i] << 24;
        for (int k = 0; k < 8; k++) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04C11DB7u : crc << 1;
    }
    return crc;
}

/* end of the last segment: multiplexer time and real instant, to let the time continue in the next segment */
static struct {
    bool valid;
    uint64_t t90k;
    int64_t us;
    uint8_t pmt_ver;
} last;

/* il tempo del flusso attraversa anche i riavvii tra un ciclo e l'altro (pausa con il Wi-Fi, ricezione, slot): con PCR
 * di nuovo a zero e PMT versione 0 i ricevitori rimasti agganciati davano brevi interruzioni (30/11/2026) */
#define MUX_CARRY_MAGIC 0x4D555843u                        /* "MUXC" */
RTC_NOINIT_ATTR static struct {
    uint32_t magic;
    uint64_t t90k, rtc_cycles;
    uint32_t period;
    uint32_t pmt_ver;
    uint32_t check;
} carry;

static uint32_t carry_check(void)
{
    return (uint32_t)(carry.t90k ^ (carry.t90k >> 32) ^ carry.rtc_cycles ^ (carry.rtc_cycles >> 32) ^ carry.period ^
                      carry.pmt_ver) ^ 0xA5C3E1F0u;
}

static void carry_restore(void);

void pdx_mux_before_reboot(void)
{
    /* riavvio senza TX in mezzo (TX -> pausa con il Wi-Fi -> TX): il tempo salvato dal riavvio precedente prosegue
     * (nella NET6b veniva cancellato e il PCR ripartiva da zero lo stesso, 01/12/2026) */
    if (!last.valid) carry_restore();
    carry.magic = 0;
    if (!last.valid) return;
    carry.t90k = last.t90k + (uint64_t)((esp_timer_get_time() - last.us) * 9 / 100);
    carry.rtc_cycles = rtc_time_get();
    carry.period = esp_clk_slowclk_cal_get();
    carry.pmt_ver = last.pmt_ver;
    carry.check = carry_check();
    carry.magic = MUX_CARRY_MAGIC;
}

static void carry_restore(void)
{
    if (carry.magic != MUX_CARRY_MAGIC) return;
    carry.magic = 0;                                       /* una volta sola */
    if (carry.check != carry_check()) return;
    const uint64_t now_c = rtc_time_get();
    if (now_c <= carry.rtc_cycles) return;                 /* contatore azzerato: accensione, non riavvio */
    const uint64_t gap_us = rtc_time_slowclk_to_us(now_c - carry.rtc_cycles, carry.period);
    if (gap_us > 600000000ull) return;                     /* oltre 10 minuti: il ricevitore ha comunque perso il flusso */
    last.valid = true;
    last.t90k = carry.t90k + gap_us * 9u / 100u;
    last.us = esp_timer_get_time();
    last.pmt_ver = (uint8_t)carry.pmt_ver;
    printf("TS tempo del flusso proseguito dopo il riavvio (+%u ms), PMT v%u\n", (unsigned)(gap_us / 1000u),
           (unsigned)last.pmt_ver);
}

static uint64_t now_90k(const pdx_mux_t *m)
{
    return m->t0_90k + (uint64_t)((double)m->n * 1504.0 * 90000.0 / m->rate);
}
uint64_t pdx_mux_now_90k(const pdx_mux_t *m) { return now_90k(m); }
bool pdx_mux_vq_space(const pdx_mux_t *m) { return m->vq_w - m->vq_r < PDX_VQ_LEN; }
pdx_vq_entry_t *pdx_mux_vq_slot(pdx_mux_t *m) { return &m->vq[m->vq_w % PDX_VQ_LEN]; }
void pdx_mux_vq_commit(pdx_mux_t *m) { m->vq_w++; }

static void ts_header(uint8_t *p, uint16_t pid, bool pusi, uint8_t afc, uint8_t *cc)
{
    p[0] = 0x47;
    p[1] = (uint8_t)((pusi ? 0x40 : 0) | (pid >> 8));
    p[2] = (uint8_t)pid;
    p[3] = (uint8_t)((afc << 4) | (*cc & 15));
    if (afc & 1) *cc = (uint8_t)((*cc + 1) & 15);       /* the counter advances only with the payload */
}

/* PSI section in a single packet: pointer 0, section, CRC, 0xFF stuffing */
static void psi_packet(uint8_t *p, uint16_t pid, uint8_t *cc, const uint8_t *sec, uint32_t len)
{
    ts_header(p, pid, true, 1, cc);
    p[4] = 0;
    memcpy(p + 5, sec, len);
    const uint32_t crc = crc32_mpeg(sec, len);
    p[5 + len] = (uint8_t)(crc >> 24);
    p[6 + len] = (uint8_t)(crc >> 16);
    p[7 + len] = (uint8_t)(crc >> 8);
    p[8 + len] = (uint8_t)crc;
    memset(p + 9 + len, 0xFF, 188 - 9 - len);
}

static void make_pat(pdx_mux_t *m, uint8_t *p)
{
    const uint8_t s[] = {0x00, 0xB0, 13, 0x00, 0x01, 0xC1, 0x00, 0x00,          /* table 0, length 13, TSID 1, v0 */
                         0x00, 0x01, 0xE0 | (PID_PMT >> 8), PID_PMT & 0xFF};     /* program 1 -> PMT */
    psi_packet(p, PID_PAT, &m->cc[0], s, sizeof(s));
}

static void make_pmt(pdx_mux_t *m, uint8_t *p)
{
    const uint8_t s[] = {0x02, 0xB0, m->no_audio ? 18 : 23, 0x00, 0x01, (uint8_t)(0xC1 | (m->pmt_ver & 31) << 1), 0x00, 0x00,
                         0xE0 | (PID_PCR >> 8), PID_PCR & 0xFF, 0xF0, 0x00,      /* PCR_PID, nessun descrittore */
                         m->vtype, 0xE0 | (m->vpid >> 8), m->vpid & 0xFF, 0xF0, 0x00,
                         (uint8_t)m->es->atype, 0xE0 | (PID_A >> 8), PID_A & 0xFF, 0xF0, 0x00};
    psi_packet(p, PID_PMT, &m->cc[1], s, m->no_audio ? sizeof(s) - 5u : sizeof(s));   /* senza audio: ultima voce tolta */
}

static void make_sdt(pdx_mux_t *m, uint8_t *p)
{
    uint8_t s[120];
    const uint8_t lp = (uint8_t)strlen(m->provider), ls = (uint8_t)strlen(m->service);
    const uint8_t dlen = (uint8_t)(3 + lp + ls);           /* service descriptor 0x48 */
    uint32_t k = 0;
    s[k++] = 0x42; s[k++] = 0; s[k++] = 0;                  /* length afterwards */
    s[k++] = 0x00; s[k++] = 0x01; s[k++] = 0xC1; s[k++] = 0; s[k++] = 0;
    s[k++] = 0x00; s[k++] = 0x01; s[k++] = 0xFF;            /* original_network_id 1 */
    s[k++] = 0x00; s[k++] = 0x01; s[k++] = 0xFC;            /* service 1, no EIT */
    s[k++] = (uint8_t)(0x80 | ((dlen + 2) >> 8)); s[k++] = (uint8_t)(dlen + 2);   /* running, not scrambled */
    s[k++] = 0x48; s[k++] = dlen; s[k++] = m->vtype == 0x24 ? 0x1F : 0x16;   /* digital TV HEVC / AVC */
    s[k++] = lp; memcpy(s + k, m->provider, lp); k += lp;
    s[k++] = ls; memcpy(s + k, m->service, ls); k += ls;
    const uint32_t sl = k - 3 + 4;
    s[1] = (uint8_t)(0xF0 | (sl >> 8));
    s[2] = (uint8_t)sl;
    psi_packet(p, PID_SDT, &m->cc[2], s, k);
}

static void make_pcr(pdx_mux_t *m, uint8_t *p)
{
    uint8_t dummy = 0;
    ts_header(p, PID_PCR, false, 2, &dummy);              /* adaptation field only */
    const uint64_t pcr27 = m->t0_90k * 300u + (uint64_t)((double)m->n * 1504.0 * 27e6 / m->rate);
    last.t90k = pcr27 / 300u;
    last.us = esp_timer_get_time();
    const uint64_t base = (pcr27 / 300u) & 0x1FFFFFFFFull, ext = pcr27 % 300u;
    p[4] = 183;
    p[5] = 0x10;
    p[6] = (uint8_t)(base >> 25);
    p[7] = (uint8_t)(base >> 17);
    p[8] = (uint8_t)(base >> 9);
    p[9] = (uint8_t)(base >> 1);
    p[10] = (uint8_t)(((base & 1u) << 7) | 0x7E | (ext >> 8));
    p[11] = (uint8_t)ext;
    memset(p + 12, 0xFF, 188 - 12);
}

/* cursor of a stream: next unit of its own type, with the loop wrap-around */
static const pdx_es_unit_t *peek(pdx_es_cursor_t *c, uint8_t kind)
{
    for (int pass = 0; pass < 2; pass++) {
        while (c->next < c->hdr->nunits && c->units[c->next].kind != kind) c->next++;
        if (c->next < c->hdr->nunits) return &c->units[c->next];
        c->next = 0;                                       /* end of the file: new turn */
        c->loop++;
    }
    return NULL;
}

static uint64_t unit_pts(const pdx_mux_t *m, const pdx_es_cursor_t *c, const pdx_es_unit_t *u)
{
    return m->pts_base + (uint64_t)c->loop * m->es->loop_ticks + u->pts;
}

static void start_pes_raw(pdx_mux_t *m, pdx_es_cursor_t *c, uint64_t pts_abs, const uint8_t *data, uint32_t len,
                          bool video)
{
    const uint64_t pts = pts_abs & 0x1FFFFFFFFull;          /* 33 bits in the PES; comparisons use the full time */
    uint8_t *h = c->ph;
    h[0] = 0; h[1] = 0; h[2] = 1;
    h[3] = video ? 0xE0 : 0xC0;
    const uint32_t plen = video ? 0 : len + 8;            /* video: length 0 (unbounded) */
    h[4] = (uint8_t)(plen >> 8);
    h[5] = (uint8_t)plen;
    h[6] = video ? 0x84 : 0x80;                            /* '10', data_alignment for the video */
    h[7] = 0x80;                                           /* PTS only */
    h[8] = 5;
    h[9] = (uint8_t)(0x21 | ((pts >> 29) & 0x0E));
    h[10] = (uint8_t)(pts >> 22);
    h[11] = (uint8_t)(0x01 | ((pts >> 14) & 0xFE));
    h[12] = (uint8_t)(pts >> 7);
    h[13] = (uint8_t)(0x01 | ((pts << 1) & 0xFE));
    c->ph_len = 14;
    c->ph_pos = 0;
    c->pl = data;
    c->pl_rem = len;
    c->active = true;
    if (pts_abs < now_90k(m)) m->late++;
}

static void start_pes(pdx_mux_t *m, pdx_es_cursor_t *c, const pdx_es_unit_t *u, bool video)
{
    start_pes_raw(m, c, unit_pts(m, c, u), c->data + m->es->data_off + u->off, u->len, video);
    c->next++;
}

static void pes_packet(pdx_mux_t *m, pdx_es_cursor_t *c, uint16_t pid, uint8_t *cc, uint8_t *p)
{
    const bool pusi = c->ph_pos == 0;
    const uint32_t rem = (c->ph_len - c->ph_pos) + c->pl_rem;
    uint32_t k = 4;
    if (rem >= 184) {
        ts_header(p, pid, pusi, 1, cc);
    } else {                                               /* last packet: stuffing in the adaptation field */
        ts_header(p, pid, pusi, 3, cc);
        const uint32_t af = 183 - rem;
        p[4] = (uint8_t)af;
        if (af > 0) { p[5] = 0x00; memset(p + 6, 0xFF, af - 1); }
        k = 5 + af;
    }
    while (k < 188 && c->ph_pos < c->ph_len) p[k++] = c->ph[c->ph_pos++];
    const uint32_t n = 188 - k;
    memcpy(p + k, c->pl, n);
    c->pl += n;
    c->pl_rem -= n;
    if (c->pl_rem == 0) c->active = false;
}

/* audio: fino a PDX_MUX_AGROUP frame AAC consecutivi in un PES (PTS del primo): con un frame per PES ogni frame da
 * ~90 byte occupava un pacchetto intero da 188 (32 kbit/s di audio = 71 kbit/s di TS, 30/11/2026) */
static void start_audio(pdx_mux_t *m, pdx_es_cursor_t *c, const pdx_es_unit_t *u)
{
    if (u->len > sizeof(m->abuf)) { start_pes(m, c, u, false); return; }
    const uint64_t pts = unit_pts(m, c, u);
    uint32_t len = 0;
    for (int k = 0; k < PDX_MUX_AGROUP && u && len + u->len <= sizeof(m->abuf); k++) {
        memcpy(m->abuf + len, c->data + m->es->data_off + u->off, u->len);
        len += u->len;
        c->next++;
        if (k + 1 < PDX_MUX_AGROUP) u = peek(c, 1);
    }
    start_pes_raw(m, c, pts, m->abuf, len, false);
}

static bool try_stream(pdx_mux_t *m, pdx_es_cursor_t *c, uint8_t kind, uint16_t pid, uint8_t *cc, uint8_t *p)
{
    if (!c->active) {
        const pdx_es_unit_t *u = peek(c, kind);
        if (!u || unit_pts(m, c, u) > now_90k(m) + LEAD_90K) return false;
        if (kind == 1) start_audio(m, c, u);
        else start_pes(m, c, u, true);
    }
    pes_packet(m, c, pid, cc, p);
    return true;
}

/* video from the queue: one frame at a time, sent when its PTS is within LEAD_90K */
static bool try_queue(pdx_mux_t *m, uint8_t *p)
{
    pdx_es_cursor_t *c = &m->v;
    if (!c->active) {
        if (m->vq_r == m->vq_w) return false;
        const pdx_vq_entry_t *e = &m->vq[m->vq_r % PDX_VQ_LEN];
        if (e->pts > now_90k(m) + (m->lowrate ? 3u * LEAD_90K : LEAD_90K)) return false;   /* TS lento: 3 s (live_tx) */
        start_pes_raw(m, c, e->pts, e->buf, e->len, true);
        m->vq_sending = true;
    }
    pes_packet(m, c, m->vpid, &m->cc[3], p);
    if (!c->active && m->vq_sending) {                     /* PES finished: the slot becomes free again */
        m->vq_sending = false;
        m->vq_r++;
    }
    return true;
}

void pdx_mux_next(pdx_mux_t *m, uint8_t pkt[188])
{
    const double pkt_per_s = m->rate / 1504.0;
    if (m->psi_pending) {
        make_pmt(m, pkt);
        m->psi_pending = 0;
    } else if (m->n >= m->next_psi) {                     /* PAT + PMT ogni 250 ms (TS lento: 0,5 s) */
        make_pat(m, pkt);
        m->psi_pending = 1;
        m->next_psi = m->n + (uint64_t)((m->lowrate ? PDX_MUX_PSI_LOW_S : PDX_MUX_PSI_S) * pkt_per_s);
    } else if (m->n >= m->next_sdt) {                     /* SDT ogni 1 s */
        make_sdt(m, pkt);
        m->next_sdt = m->n + (uint64_t)pkt_per_s;
    } else if (m->n >= m->next_pcr) {                     /* PCR ogni 80 ms (TS lento: 100 ms; massimo ISO 100 ms) */
        make_pcr(m, pkt);
        m->next_pcr = m->n + (uint64_t)((m->lowrate ? PDX_MUX_PCR_LOW_S : PDX_MUX_PCR_S) * pkt_per_s);
    } else if (!m->no_audio && try_stream(m, &m->a, 1, PID_A, &m->cc[4], pkt)) {
        m->stats_audio++;
    } else if (!m->vqueue && try_stream(m, &m->v, 0, m->vpid, &m->cc[3], pkt)) {
        m->stats_video++;
    } else if (m->vqueue && try_queue(m, pkt)) {
        m->stats_video++;
    } else {                                               /* null packet */
        pkt[0] = 0x47; pkt[1] = 0x1F; pkt[2] = 0xFF; pkt[3] = 0x10;
        memset(pkt + 4, 0xFF, 184);
        m->stats_null++;
    }
    m->n++;
}

static uint32_t pes_packets(uint32_t len) { return (len + 14u + 183u) / 184u; }

double pdx_mux_need_bps(const uint8_t *es_file, bool with_video, bool with_audio, double rate)
{
    const pdx_es_header_t *h = (const pdx_es_header_t *)es_file;
    const pdx_es_unit_t *u = (const pdx_es_unit_t *)(es_file + sizeof(*h));
    if (memcmp(h->magic, "PDXES001", 8) || !h->loop_ticks) return 0;
    double pk = 0;
    uint32_t ga = 0, gn = 0;
    for (uint32_t i = 0; i < h->nunits; i++) {
        if (u[i].kind == 0) {
            if (with_video) pk += pes_packets(u[i].len);
        } else if (with_audio) {                           /* come start_audio */
            if (gn && (gn == PDX_MUX_AGROUP || ga + u[i].len > PDX_MUX_ABUF)) { pk += pes_packets(ga); ga = gn = 0; }
            ga += u[i].len;
            gn++;
        }
    }
    if (gn) pk += pes_packets(ga);
    const bool low = rate < 150000.0;
    const double fixed = 2.0 / (low ? PDX_MUX_PSI_LOW_S : PDX_MUX_PSI_S) + 1.0 / (low ? PDX_MUX_PCR_LOW_S : PDX_MUX_PCR_S) + 1.0;
    return (pk / (h->loop_ticks / 90000.0) + fixed) * 1504.0;
}

const char *pdx_mux_init(pdx_mux_t *m, const uint8_t *es_file, double rate, const char *service, const char *provider,
                         bool vqueue)
{
    memset(m, 0, sizeof(*m));
    const pdx_es_header_t *h = (const pdx_es_header_t *)es_file;
    if (memcmp(h->magic, "PDXES001", 8)) return "no ES file";
    if (!h->nunits || !h->loop_ticks) return "empty ES file";
    m->es = h;
    m->rate = rate;
    m->vqueue = vqueue;
    /* sotto 150 kbit/s (SR sotto 100 kS) PAT/PMT ogni 100 ms e PCR ogni 40 ms prenderebbero quasi tutto il TS */
    m->lowrate = rate < 150000.0;
    m->vtype = vqueue ? 0x1B : (uint8_t)h->vtype;
    m->vpid = m->vtype == 0x24 ? PID_V : PID_V264;
    if (!last.valid) carry_restore();
    if (last.valid) {                                      /* prosegue dal segmento precedente, più la pausa reale */
        m->t0_90k = last.t90k + (uint64_t)((esp_timer_get_time() - last.us) * 9 / 100) + 9000u;
        m->pmt_ver = (uint8_t)((last.pmt_ver + 1) & 31);
    }
    last.valid = true;
    last.t90k = m->t0_90k;
    last.us = esp_timer_get_time();
    last.pmt_ver = m->pmt_ver;
    m->pts_base = m->t0_90k + DELAY_90K;
    strncpy(m->service, service, sizeof(m->service) - 1);
    strncpy(m->provider, provider, sizeof(m->provider) - 1);
    const pdx_es_unit_t *units = (const pdx_es_unit_t *)(es_file + sizeof(*h));
    m->v = (pdx_es_cursor_t){.data = es_file, .hdr = h, .units = units};
    m->a = m->v;
    return NULL;
}

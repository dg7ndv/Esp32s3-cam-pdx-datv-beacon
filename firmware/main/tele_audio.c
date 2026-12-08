/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control T1: audio of the received TS -> channel. See tele_audio.h. */
#include "tele_audio.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_aac_dec.h"
#include "esp_heap_caps.h"
#include "esp_mp3_dec.h"
#include "esp_timer.h"

#define PES_MAX   (24u * 1024u)
#define PCM_MAX   (16u * 1024u)

/* ------------------------------------------------------------------------------------------------ PSI */

static uint16_t pid_of(const uint8_t *p) { return (uint16_t)(((p[1] & 0x1F) << 8) | p[2]); }

/* start of the payload in the packet (skips the adaptation field); -1 if there is no payload */
static int payload_off(const uint8_t *p)
{
    const uint8_t afc = (p[3] >> 4) & 3;
    if (afc == 0 || afc == 2) return -1;
    int off = 4;
    if (afc == 3) off += 1 + p[4];
    return off < 188 ? off : -1;
}

static bool good(const uint8_t *ok, uint32_t i) { return !ok || ok[i] != 0; }

/* PSI section (PAT or PMT) starting in this packet (must fit entirely in the packet: true for DATV PAT/PMT) */
static const uint8_t *section(const uint8_t *p, int *len)
{
    if (p[0] != 0x47 || !(p[1] & 0x40)) return NULL;
    int off = payload_off(p);
    if (off < 0) return NULL;
    off += 1 + p[off];                                       /* pointer_field */
    if (off + 3 > 188) return NULL;
    const uint8_t *s = p + off;
    *len = 3 + (((s[1] & 0x0F) << 8) | s[2]);
    return (off + *len <= 188) ? s : NULL;
}

static bool find_audio(const uint8_t *ts, const uint8_t *ok, uint32_t np, tele_report_t *r)
{
    for (uint32_t i = 0; i < np && !r->pmt_pid; i++) {
        const uint8_t *p = ts + 188u * i;
        int len;
        const uint8_t *s;
        if (!good(ok, i) || pid_of(p) != 0 || !(s = section(p, &len)) || s[0] != 0x00) continue;
        for (int k = 8; k + 4 <= len - 4; k += 4) {
            const uint16_t prog = (uint16_t)((s[k] << 8) | s[k + 1]);
            if (prog) { r->pmt_pid = (uint16_t)(((s[k + 2] & 0x1F) << 8) | s[k + 3]); break; }
        }
    }
    if (!r->pmt_pid) return false;
    for (uint32_t i = 0; i < np; i++) {
        const uint8_t *p = ts + 188u * i;
        int len;
        const uint8_t *s;
        if (!good(ok, i) || pid_of(p) != r->pmt_pid || !(s = section(p, &len)) || s[0] != 0x02) continue;
        int k = 12 + (((s[10] & 0x0F) << 8) | s[11]);
        while (k + 5 <= len - 4) {
            const uint8_t st = s[k];
            const uint16_t pid = (uint16_t)(((s[k + 1] & 0x1F) << 8) | s[k + 2]);
            if (st == 0x0F || st == 0x03 || st == 0x04 || st == 0x11) {
                r->stream_type = st;
                r->audio_pid = pid;
                r->codec = st == 0x0F ? "AAC" : st == 0x11 ? "LATM (unsupported)" : "MPEG";
                return true;
            }
            k += 5 + (((s[k + 3] & 0x0F) << 8) | s[k + 4]);
        }
        return true;                                         /* PMT read: no audio */
    }
    return false;
}

/* ------------------------------------------------------------------------------------------------ decoding */

typedef struct {
    tele_report_t *r;
    void *dec;
    bool aac;
    uint8_t *pcm;
    st_decim_t *cur, *best;
    bool cur_open;
} ctx_t;

static void seg_close(ctx_t *c)
{
    if (!c->cur_open) return;
    c->cur_open = false;
    c->r->total_s += c->cur->nlow / (c->cur->fs_low > 0 ? c->cur->fs_low : 1000.0f);
    if (c->cur->nlow > c->best->nlow) { st_decim_t *t = c->best; c->best = c->cur; c->cur = t; }
}

static void pes_decode(ctx_t *c, uint8_t *es, uint32_t n)
{
    uint32_t off = 0;
    while (off < n) {
        esp_audio_dec_in_raw_t raw = {.buffer = es + off, .len = n - off};
        esp_audio_dec_out_frame_t fr = {.buffer = c->pcm, .len = PCM_MAX};
        esp_audio_dec_info_t info = {0};
        const esp_audio_err_t e = c->aac ? esp_aac_dec_decode(c->dec, &raw, &fr, &info)
                                         : esp_mp3_dec_decode(c->dec, &raw, &fr, &info);
        if (e != ESP_AUDIO_ERR_OK || raw.consumed == 0) {
            c->r->frames_bad++;
            if (e == ESP_AUDIO_ERR_DATA_LACK) break;
            off += raw.consumed ? raw.consumed : 1;          /* resynchronization */
            continue;
        }
        off += raw.consumed;
        if (!fr.decoded_size || !info.sample_rate) continue;
        c->r->frames_ok++;
        if (!c->cur_open || info.sample_rate != c->cur->fs) {
            seg_close(c);
            if (!st_decim_init(c->cur, info.sample_rate)) { c->r->frames_bad++; continue; }
            c->cur_open = true;
            c->r->segments++;
        }
        c->r->fs = info.sample_rate;
        c->r->channels = info.channel;
        c->r->bitrate = info.bitrate;
        const uint32_t ch = info.channel ? info.channel : 1;
        st_decim_push_s16(c->cur, (const int16_t *)c->pcm, fr.decoded_size / (2u * ch), ch);
    }
}

bool tele_from_ts(const uint8_t *ts, const uint8_t *ok, uint32_t np, tele_report_t *r)
{
    const int64_t t0 = esp_timer_get_time();
    memset(r, 0, sizeof(*r));
    r->codec = "-";
    r->res.channel = -1;
    r->res.reason = "-";
    if (!find_audio(ts, ok, np, r)) { r->error = "PAT/PMT not found"; goto out; }
    if (!r->stream_type) { r->error = "no audio in the TS"; goto out; }
    if (r->stream_type == 0x11) { r->error = "AAC LATM audio not supported"; goto out; }

    ctx_t c = {.r = r, .aac = r->stream_type == 0x0F};
    uint8_t *pes = heap_caps_malloc(PES_MAX, MALLOC_CAP_SPIRAM);
    c.pcm = heap_caps_malloc(PCM_MAX, MALLOC_CAP_SPIRAM);
    c.cur = heap_caps_malloc(sizeof(st_decim_t), MALLOC_CAP_SPIRAM);
    c.best = heap_caps_malloc(sizeof(st_decim_t), MALLOC_CAP_SPIRAM);
    esp_audio_err_t e = ESP_AUDIO_ERR_MEM_LACK;
    if (pes && c.pcm && c.cur && c.best) {
        memset(c.best, 0, sizeof(st_decim_t));
        if (c.aac) {
            esp_aac_dec_cfg_t cfg = ESP_AAC_DEC_CONFIG_DEFAULT();
            e = esp_aac_dec_open(&cfg, sizeof(cfg), &c.dec);
        } else {
            e = esp_mp3_dec_open(NULL, 0, &c.dec);
        }
    }
    if (e != ESP_AUDIO_ERR_OK) {
        r->error = "memory or audio decoder not available";
    } else {
        uint32_t n = 0;                                      /* bytes of the PES being built */
        bool have = false;                                   /* PES open and intact so far */
        int cc = -1;
        for (uint32_t i = 0; i < np; i++) {
            const uint8_t *p = ts + 188u * i;
            if (p[0] != 0x47 || pid_of(p) != r->audio_pid) continue;
            const int po = payload_off(p);
            const int ncc = p[3] & 0x0F;
            const bool lost = !good(ok, i) || (cc >= 0 && po >= 0 && ncc != ((cc + 1) & 0x0F));
            if (po >= 0) cc = ncc;
            if (lost) {                                      /* current PES lost: gap in the audio */
                if (have) { r->pes_lost++; have = false; }
                seg_close(&c);
                if (!good(ok, i)) { cc = -1; continue; }
            }
            if (po < 0) continue;
            if (p[1] & 0x40) {                               /* start of a new PES: closes the previous one */
                if (have && n > 0) {
                    const uint32_t hl = 9u + pes[8];
                    if (n > hl && pes[0] == 0 && pes[1] == 0 && pes[2] == 1) { pes_decode(&c, pes + hl, n - hl); r->pes_ok++; }
                    else r->pes_lost++;
                }
                n = 0;
                have = true;
            }
            if (!have) continue;
            const uint32_t k = 188u - (uint32_t)po;
            if (n + k > PES_MAX) { have = false; r->pes_lost++; continue; }
            memcpy(pes + n, p + po, k);
            n += k;
        }
        if (have && n > 9u) {                                /* last PES: only if complete according to its length */
            const uint32_t plen = ((uint32_t)pes[4] << 8) | pes[5];
            const uint32_t hl = 9u + pes[8];
            if (plen && n >= plen + 6u && plen + 6u > hl) { pes_decode(&c, pes + hl, plen + 6u - hl); r->pes_ok++; }
        }
        seg_close(&c);
        if (c.aac) esp_aac_dec_close(c.dec); else esp_mp3_dec_close(c.dec);
        if (c.best->nlow) {
            r->best_s = c.best->nlow / c.best->fs_low;
            st_detect(c.best->low, c.best->nlow, c.best->fs_low, &r->res);
        } else {
            r->error = "no audio frame decoded";
        }
    }
    free(pes);
    free(c.pcm);
    free(c.cur);
    free(c.best);
out:
    r->ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
    return r->error == NULL;
}

void tele_report_line(const tele_report_t *r, char *out, unsigned n)
{
    if (r->error) {
        snprintf(out, n, "TONI no result: %s (audio %s PID 0x%03X)", r->error, r->codec, r->audio_pid);
        return;
    }
    const st_result_t *s = &r->res;
    char ch[24] = "no channel";
    float sa = 0, sb = 0, la = 0, lb = 0;
    if (s->channel >= 0) {
        int a, b;
        st_channel_tones(s->channel, &a, &b);
        snprintf(ch, sizeof(ch), "CH%02d", s->channel);
        sa = s->snr_db[a]; sb = s->snr_db[b]; la = s->level_dbfs[a]; lb = s->level_dbfs[b];
    }
    int w = snprintf(out, n, "TONI %s (%s) | audio %s %u Hz %u ch., PES %u ok %u lost, frame %u ok %u bad, "
                     "%u segments, analyzed %.2f s of %.2f s, %u ms",
                     ch, s->reason, r->codec, (unsigned)r->fs, (unsigned)r->channels, (unsigned)r->pes_ok,
                     (unsigned)r->pes_lost, (unsigned)r->frames_ok, (unsigned)r->frames_bad, (unsigned)r->segments,
                     (double)r->best_s, (double)r->total_s, (unsigned)r->ms);
    if (s->channel >= 0 && w > 0 && (unsigned)w < n)
        snprintf(out + w, n - w, " | S/N %.0f/%.0f dB levels %.1f/%.1f dBFS half %.0f/%.0f dB", (double)sa,
                 (double)sb, (double)la, (double)lb, (double)s->half_db[0], (double)s->half_db[1]);
}

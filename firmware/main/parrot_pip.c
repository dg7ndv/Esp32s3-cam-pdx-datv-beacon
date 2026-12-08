/* ESP32-S3_PDX Parrot - IZ7PDX - GPL-3.0
 * Box of the QSO reply: received image (H.264) or constellation (see parrot_pip.h). */
#include "parrot_pip.h"

#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_h264_dec.h"
#include "esp_h264_dec_param.h"
#include "esp_h264_dec_sw.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "overlay.h"

/* RTC memory (06/11): the "noinit" PSRAM did not keep the box across the software restart (tried with the
 * cache write-back), the RTC RAM does (like the QSO). Compact format: constellation = 84x84 bit map,
 * image = 4-bit greys 64x36, redrawn and enlarged at the time of the reply. */
#define PIP_MAGIC 0x50495032u
#define CST_S 84                     /* constellation: side in pixels (even) */
#define GW 64                        /* image: greys 64x36, shown 128x72 */
#define GH 36
enum { PIP_CST = 1, PIP_IMG = 2 };
typedef struct {
    uint32_t magic;
    uint8_t kind;
    char label[19];
    uint8_t bits[(CST_S * CST_S + 7) / 8];
    uint8_t grey[GW * GH / 2];
    uint32_t crc;
} pip_t;
RTC_NOINIT_ATTR static pip_t pip;

static uint32_t pip_crc(void) { return esp_rom_crc32_le(0, (const uint8_t *)&pip, offsetof(pip_t, crc)); }
bool pdx_pip_valid(void) { return pip.magic == PIP_MAGIC && pip.crc == pip_crc() && (pip.kind == PIP_CST || pip.kind == PIP_IMG); }
const char *pdx_pip_label(void) { return pdx_pip_valid() ? pip.label : ""; }
void pdx_pip_clear(void) { pip.magic = 0; }

static void pip_seal(const char *label)
{
    snprintf(pip.label, sizeof(pip.label), "%.18s", label);
    pip.magic = PIP_MAGIC;
    pip.crc = pip_crc();
}

/* ------------------------------------------------------------------ constellation (square, 06/11) */
void pdx_pip_from_const(const int16_t *iq, uint32_t n, const char *label)
{
    memset(&pip, 0, sizeof(pip));
    pip.kind = PIP_CST;
    const int c = CST_S / 2;
    /* 15/11 (user request): each cloud at the exact centre of its quadrant, i.e. at CST_S/4 = 21 px from the centre
     * on both axes. The mean of |I| and |Q| of the received symbols is measured and brought to 21 px (before: fixed scale
     * 0.707 x 40 = 28 px, clouds shifted towards the corners). Points outside the box are discarded. */
    int64_t si = 0, sq = 0;
    for (uint32_t i = 0; i < n; i++) { si += iq[2 * i] < 0 ? -iq[2 * i] : iq[2 * i]; sq += iq[2 * i + 1] < 0 ? -iq[2 * i + 1] : iq[2 * i + 1]; }
    const int64_t mi = n && si ? si / n : 5793, mq = n && sq ? sq / n : 5793;   /* 5793 = 0,707 x 8192 */
    const int q = CST_S / 4;
    for (uint32_t i = 0; i < n; i++) {
        const int x = c + (int)((int64_t)iq[2 * i] * q / mi), y = c - (int)((int64_t)iq[2 * i + 1] * q / mq);
        if (x >= 1 && y >= 1 && x < CST_S - 1 && y < CST_S - 1) {
            const int k = y * CST_S + x;
            pip.bits[k >> 3] |= (uint8_t)(1u << (k & 7));
        }
    }
    pip_seal(label);
}

int pdx_pip_w(void) { return !pdx_pip_valid() ? 0 : pip.kind == PIP_CST ? CST_S : 2 * GW; }
int pdx_pip_h(void) { return !pdx_pip_valid() ? 0 : pip.kind == PIP_CST ? CST_S : 2 * GH; }

/* ------------------------------------------------------------------ H.264 image from the TS */
static int find_video(const uint8_t *ts, const uint8_t *ok, uint32_t np, uint8_t *vtype)
{
    int pmt = -1;
    for (int pass = 0; pass < 2; pass++)
        for (uint32_t k = 0; k < np; k++) {
            const uint8_t *p = ts + 188 * k;
            if (!ok[k] || !(p[1] & 0x40)) continue;
            const int pid = ((p[1] & 0x1F) << 8) | p[2];
            if (pid != 0 && pid != pmt) continue;
            const int afc = (p[3] >> 4) & 3;
            int off = 4 + ((afc & 2) ? 1 + p[4] : 0);
            if (!(afc & 1) || off >= 188) continue;
            off += 1 + p[off];
            if (off + 12 > 188) continue;
            const uint8_t *s = p + off;
            const int slen = ((s[1] & 0x0F) << 8) | s[2];
            if (off + 3 + slen > 188) continue;
            if (pid == 0 && s[0] == 0x00 && pmt < 0) {
                for (int i = 8; i + 4 <= 3 + slen - 4; i += 4)
                    if ((s[i] << 8 | s[i + 1]) != 0) { pmt = ((s[i + 2] & 0x1F) << 8) | s[i + 3]; break; }
            } else if (pid == pmt && s[0] == 0x02) {
                const int pil = ((s[10] & 0x0F) << 8) | s[11];
                for (int i = 12 + pil; i + 5 <= 3 + slen - 4;) {
                    const uint8_t st = s[i];
                    const int epid = ((s[i + 1] & 0x1F) << 8) | s[i + 2];
                    const int el = ((s[i + 3] & 0x0F) << 8) | s[i + 4];
                    if (st == 0x1B || st == 0x24 || st == 0x02) { *vtype = st; return epid; }
                    i += 5 + el;
                }
            }
        }
    return -1;
}

#define PES_MAX (256u * 1024u)
#define PS_MAX 128u
typedef struct {
    uint8_t sps[PS_MAX], pps[PS_MAX];        /* with the start code 00 00 00 01 */
    uint32_t nsps, npps;
} ps_t;

/* NAL (after the start code) in an Annex B stream; returns the type of the first IDR or -1 */
static bool scan_nals(const uint8_t *b, uint32_t n, ps_t *ps)
{
    bool idr = false;
    for (uint32_t i = 0; i + 3 < n; i++) {
        if (b[i] || b[i + 1] || b[i + 2] != 1) continue;
        const uint32_t s = i + 3;
        uint32_t e = s;
        while (e + 3 < n && !(b[e] == 0 && b[e + 1] == 0 && (b[e + 2] == 1 || (b[e + 2] == 0 && b[e + 3] == 1)))) e++;
        if (e + 3 >= n) e = n;
        const int t = b[s] & 0x1F;
        if (t == 5) idr = true;
        if ((t == 7 || t == 8) && e - s + 4 <= PS_MAX) {
            uint8_t *d = t == 7 ? ps->sps : ps->pps;
            d[0] = d[1] = d[2] = 0; d[3] = 1;
            memcpy(d + 4, b + s, e - s);
            if (t == 7) ps->nsps = e - s + 4; else ps->npps = e - s + 4;
        }
        i = e - 1;
    }
    return idr;
}

/* reduction of the I420 luminance w x h -> 4-bit greys 64x36 (average of the pixels, aspect ratio kept with black bands) */
static void scale_into_pip(const uint8_t *yuv, uint32_t w, uint32_t h)
{
    memset(&pip, 0, sizeof(pip));
    pip.kind = PIP_IMG;
    float sc = (float)GW / w;
    if ((float)GH / h < sc) sc = (float)GH / h;
    const int ow = (int)(w * sc), oh = (int)(h * sc);
    const int ox = (GW - ow) / 2, oy = (GH - oh) / 2;
    for (int y = 0; y < oh; y++) {
        const uint32_t y0 = (uint32_t)(y / sc), y1 = (uint32_t)((y + 1) / sc) > y0 ? (uint32_t)((y + 1) / sc) : y0 + 1;
        for (int x = 0; x < ow; x++) {
            const uint32_t x0 = (uint32_t)(x / sc), x1 = (uint32_t)((x + 1) / sc) > x0 ? (uint32_t)((x + 1) / sc) : x0 + 1;
            uint32_t a = 0, c = 0;
            for (uint32_t yy = y0; yy < y1 && yy < h; yy++)
                for (uint32_t xx = x0; xx < x1 && xx < w; xx++) { a += yuv[yy * w + xx]; c++; }
            const int v = c ? (int)(a / c) : 16;
            const int q = v <= 16 ? 0 : v >= 235 ? 15 : (v - 16) * 15 / 219;
            const int k = (oy + y) * GW + ox + x;
            pip.grey[k >> 1] |= (uint8_t)(q << ((k & 1) * 4));
        }
    }
}

static bool decode_idr(const uint8_t *es, uint32_t n, const ps_t *ps, char *info, size_t ni)
{
    static const uint8_t aud[] = {0, 0, 0, 1, 0x09, 0xF0, 0, 0, 0, 1, 0x09, 0xF0};
    const uint32_t tot = ps->nsps + ps->npps + n + sizeof(aud);
    uint8_t *b = heap_caps_malloc(tot, MALLOC_CAP_SPIRAM);
    if (!b) return false;
    uint32_t k = 0;
    memcpy(b + k, ps->sps, ps->nsps); k += ps->nsps;
    memcpy(b + k, ps->pps, ps->npps); k += ps->npps;
    memcpy(b + k, es, n); k += n;
    memcpy(b + k, aud, sizeof(aud)); k += sizeof(aud);
    esp_h264_dec_cfg_sw_t cfg = {.pic_type = ESP_H264_RAW_FMT_I420};
    esp_h264_dec_handle_t d = NULL;
    bool got = false;
    if (esp_h264_dec_sw_new(&cfg, &d) == ESP_H264_ERR_OK && esp_h264_dec_open(d) == ESP_H264_ERR_OK) {
        esp_h264_dec_in_frame_t in = {.raw_data = {.buffer = b, .len = k}};
        esp_h264_dec_out_frame_t out;
        for (int guard = 0; in.raw_data.len && guard < 4000 && !got; guard++) {
            memset(&out, 0, sizeof(out));
            if (esp_h264_dec_process(d, &in, &out) != ESP_H264_ERR_OK) break;
            if (out.outbuf && out.out_size) {
                esp_h264_dec_param_sw_handle_t ph;
                esp_h264_resolution_t res = {0};
                if (esp_h264_dec_sw_get_param_hd(d, &ph) == ESP_H264_ERR_OK) esp_h264_dec_get_resolution(ph, &res);
                if (res.width >= 64 && res.height >= 48 && (uint32_t)res.width * res.height * 3u / 2u <= out.out_size) {
                    scale_into_pip(out.outbuf, res.width, res.height);
                    snprintf(info, ni, "H.264 %ux%u", (unsigned)res.width, (unsigned)res.height);
                    got = true;
                }
            }
            if (!in.consume) break;
            in.raw_data.buffer += in.consume;
            in.raw_data.len -= in.consume;
        }
    }
    if (d) { esp_h264_dec_close(d); esp_h264_dec_del(d); }
    heap_caps_free(b);
    return got;
}

bool pdx_pip_from_ts(const uint8_t *ts, const uint8_t *ok, uint32_t np, char *info, size_t ni)
{
    snprintf(info, ni, "no video");
    uint8_t vt = 0;
    const int vpid = find_video(ts, ok, np, &vt);
    if (vpid < 0) return false;
    if (vt != 0x1B) { snprintf(info, ni, vt == 0x24 ? "H.265" : "MPEG-2"); return false; }
    uint8_t *pes = heap_caps_malloc(PES_MAX, MALLOC_CAP_SPIRAM);
    ps_t *ps = heap_caps_calloc(1, sizeof(ps_t), MALLOC_CAP_SPIRAM);
    if (!pes || !ps) { heap_caps_free(pes); heap_caps_free(ps); snprintf(info, ni, "memory"); return false; }
    /* first pass: SPS and PPS from any intact PES; second pass: first intact IDR that decodes */
    bool got = false;
    unsigned idr_seen = 0;
    for (int pass = 0; pass < 2 && !got; pass++) {
        uint32_t len = 0;
        bool coll = false, good = false;
        int cc = -1;
        for (uint32_t k = 0; k <= np && !got; k++) {
            const uint8_t *p = k < np ? ts + 188 * k : NULL;
            const int pid = p ? (((p[1] & 0x1F) << 8) | p[2]) : -1;
            if (p && pid != vpid) continue;
            const bool start = !p || (p[1] & 0x40);
            if (start && coll && good && len) {                        /* PES finished and intact */
                const bool idr = scan_nals(pes, len, ps);
                if (pass == 1 && idr && ps->nsps && ps->npps) {
                    idr_seen++;
                    got = decode_idr(pes, len, ps, info, ni);
                }
            }
            if (!p) break;
            const int afc = (p[3] >> 4) & 3;
            int off = 4 + ((afc & 2) ? 1 + p[4] : 0);
            const int c = p[3] & 15;
            if (!(afc & 1) || off >= 188) continue;
            if (start) {
                coll = true; good = ok[k] != 0; len = 0; cc = c;
                const uint8_t *h = p + off;
                if (off + 9 > 188 || h[0] || h[1] || h[2] != 1) { good = false; continue; }
                off += 9 + h[8];
                if (off > 188) { good = false; continue; }
            } else {
                if (!coll) continue;
                if (!ok[k] || c != ((cc + 1) & 15)) good = false;
                cc = c;
            }
            const uint32_t m = 188u - (uint32_t)off;
            if (len + m > PES_MAX) { good = false; continue; }
            memcpy(pes + len, p + off, m);
            len += m;
        }
    }
    if (!got) snprintf(info, ni, idr_seen ? "H.264 IDR not decodable" : "H.264 without intact IDR");
    heap_caps_free(pes);
    heap_caps_free(ps);
    if (got) {
        char l[28];
        snprintf(l, sizeof(l), "RX H.264");                    /* resolution only in the log */
        pip_seal(l);
    }
    return got;
}

void pdx_pip_paste(uint8_t *yuyv, int w, int h, int x, int y)
{
    if (!pdx_pip_valid()) return;
    x &= ~1;
    const int pw = pdx_pip_w(), ph = pdx_pip_h();
    if (x < 2 || y < 2 || x + pw + 2 > w || y + ph + 2 > h) return;
    pdx_ovl_box(yuyv, w, h, x - 2, y - 2, pw + 4, ph + 4, 235, 128, 128);   /* white border */
    for (int r = 0; r < ph; r++) {
        uint8_t *d = yuyv + ((size_t)(y + r) * w + x) * 2;
        for (int c = 0; c < pw; c += 2, d += 4) {
            if (pip.kind == PIP_CST) {
                /* dark background, grey axes, white points with green chrominance */
                const int ctr = CST_S / 2;
                uint8_t y0 = (r == ctr || c == ctr) ? 70 : 20, y1 = (r == ctr || c + 1 == ctr) ? 70 : 20;
                const int k = r * CST_S + c;
                const bool p0 = pip.bits[k >> 3] & (1u << (k & 7)), p1 = pip.bits[(k + 1) >> 3] & (1u << ((k + 1) & 7));
                if (p0) y0 = 235;
                if (p1) y1 = 235;
                const uint8_t ch = (p0 || p1) ? 60 : 128;
                d[0] = y0; d[1] = ch; d[2] = y1; d[3] = ch;
            } else {
                const int k = (r / 2) * GW + c / 2;                   /* enlarged x2 */
                const int v = 16 + ((pip.grey[k >> 1] >> ((k & 1) * 4)) & 15) * 219 / 15;
                d[0] = d[2] = (uint8_t)v; d[1] = d[3] = 128;
            }
        }
    }
}

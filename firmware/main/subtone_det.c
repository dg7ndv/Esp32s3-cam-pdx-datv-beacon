/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Recognizer of sub-audio tone pairs: same rules as tools/subtone/subtone.py (after the T1 fix of the
 * "tones too different" check, done on the levels). See subtone_det.h and docs/TELECONTROLLO.md. */
#include "subtone_det.h"

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"

/* 30/11: the two working buffers (19.8 KB in total) were in internal RAM and with v1.3.0-dev the camera no longer found
 * the 30 KB contiguous for its DMA buffer (largest block 8.7 KB on board B): now they are in PSRAM */
static void *psram_buf(size_t n)
{
    void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : heap_caps_malloc(n, MALLOC_CAP_8BIT);
}

const float st_tones_hz[ST_NTONES] = {91.5f, 110.9f, 127.3f, 141.3f, 162.2f, 192.8f, 210.7f};

#define SNR_MIN_DB    12.0f
#define GAP_DB         8.0f
#define TWIST_DB      15.0f
#define ABS_MIN_DBFS (-60.0f)
#define HALF_SNR_DB    8.0f
#define CUTOFF_HZ    300.0f
#define PI_F 3.14159265358979f

static const float noise_offsets[] = {4, 5, 6, 7, 8, 9};
#define N_OFFS (sizeof(noise_offsets) / sizeof(noise_offsets[0]))

void st_channel_tones(int ch, int *a, int *b)
{
    int k = 0;
    for (int i = 0; i < ST_NTONES; i++)
        for (int j = i + 1; j < ST_NTONES; j++, k++)
            if (k == ch) { *a = i; *b = j; return; }
    *a = *b = -1;
}

static int channel_of(int a, int b)
{
    if (a > b) { int t = a; a = b; b = t; }
    int k = 0;
    for (int i = 0; i < ST_NTONES; i++)
        for (int j = i + 1; j < ST_NTONES; j++, k++)
            if (i == a && j == b) return k;
    return -1;
}

/* ------------------------------------------------------------------------------------------------ decimator */

bool st_decim_init(st_decim_t *d, uint32_t fs)
{
    memset(d, 0, sizeof(*d));
    if (fs < 8000 || fs > 96000) return false;
    d->fs = fs;
    d->decim = (fs + 500u) / 1000u;
    d->fs_low = (float)fs / (float)d->decim;
    /* Blackman window x sinc, normalized to gain 1 at DC (like _lowpass_taps) */
    double sum = 0;
    double *h = psram_buf(ST_NTAPS * sizeof(double));      /* 3.8 KB: neither on the task stack nor in internal RAM */
    if (!h) return false;
    for (int i = 0; i < ST_NTAPS; i++) {
        const double m = i - (ST_NTAPS - 1) / 2.0;
        const double x = 2.0 * CUTOFF_HZ / fs * m;
        const double sinc = (m == 0) ? 1.0 : sin(M_PI * x) / (M_PI * x);
        const double bl = 0.42 - 0.5 * cos(2 * M_PI * i / (ST_NTAPS - 1)) + 0.08 * cos(4 * M_PI * i / (ST_NTAPS - 1));
        h[i] = sinc * bl;
        sum += h[i];
    }
    for (int i = 0; i < ST_NTAPS; i++) d->taps[i] = (float)(h[ST_NTAPS - 1 - i] / sum);
    heap_caps_free(h);
    return true;
}

static inline void push1(st_decim_t *d, float v)
{
    d->ring[d->pos] = v;
    if (++d->pos == ST_NTAPS) d->pos = 0;
    if (d->filled < ST_NTAPS) { if (++d->filled < ST_NTAPS) return; d->since = 0; }
    /* outputs at samples 480, 480+D, ... (the first complete window, then every D: like to_1khz) */
    if (d->since) { if (++d->since == d->decim) d->since = 0; return; }
    d->since = d->decim > 1 ? 1 : 0;
    if (d->nlow >= ST_LOW_MAX) return;
    /* ring[pos] is the oldest sample of the window: y = sum x[k+i] * taps_rev[i] */
    float acc = 0;
    uint32_t p = d->pos;
    for (int i = 0; i < ST_NTAPS; i++) {
        acc += d->ring[p] * d->taps[ST_NTAPS - 1 - i];
        if (++p == ST_NTAPS) p = 0;
    }
    d->low[d->nlow++] = acc;
}

void st_decim_push(st_decim_t *d, const float *x, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) push1(d, x[i]);
}

void st_decim_push_s16(st_decim_t *d, const int16_t *x, uint32_t n, uint32_t channels)
{
    if (channels < 1) channels = 1;
    for (uint32_t i = 0; i < n; i++) {
        int32_t s = 0;
        for (uint32_t c = 0; c < channels; c++) s += x[i * channels + c];
        push1(d, (float)s / (32768.0f * (float)channels));
    }
}

/* ------------------------------------------------------------------------------------------------ Goertzel */

/* |sum y[n] e^{-j w n}|^2 / N^2 on the already windowed signal */
static float power_at(const float *yw, uint32_t n, float f, float fs)
{
    const float w = 2.0f * PI_F * f / fs;
    const float c = 2.0f * cosf(w);
    float s1 = 0, s2 = 0;
    for (uint32_t i = 0; i < n; i++) {
        const float s0 = yw[i] + c * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    const float p = s1 * s1 + s2 * s2 - c * s1 * s2;
    return p / ((float)n * (float)n);
}

static float median(float *v, int n)
{
    for (int i = 1; i < n; i++) {                           /* insertion sort: n <= 12 */
        const float t = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > t) { v[j + 1] = v[j]; j--; }
        v[j + 1] = t;
    }
    return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

static float *win_buf;                                      /* ST_LOW_MAX floats in PSRAM, allocated at the first analysis */

/* S/N (and levels, if lev is not NULL) of the 7 tones on y: mean removed, Hann window (np.hanning) */
static void snr_db(const float *y, uint32_t n, float fs, float *snr, float *lev)
{
    if (!win_buf) win_buf = psram_buf(ST_LOW_MAX * sizeof(float));
    if (!win_buf || n > ST_LOW_MAX) {                       /* without memory: no tone (never a false command) */
        for (int t = 0; t < ST_NTONES; t++) { snr[t] = -99.0f; if (lev) lev[t] = -200.0f; }
        return;
    }
    double mean = 0;
    for (uint32_t i = 0; i < n; i++) mean += y[i];
    mean /= n;
    for (uint32_t i = 0; i < n; i++)
        win_buf[i] = (float)(y[i] - mean) * (0.5f - 0.5f * cosf(2.0f * PI_F * (float)i / (float)(n - 1)));
    for (int t = 0; t < ST_NTONES; t++) {
        const float f = st_tones_hz[t];
        float refs[2 * N_OFFS];
        int nr = 0;
        for (unsigned k = 0; k < N_OFFS; k++)
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                const float r = f + sgn * noise_offsets[k];
                float dmin = 1e9f;
                for (int g = 0; g < ST_NTONES; g++) dmin = fminf(dmin, fabsf(r - st_tones_hz[g]));
                if (dmin >= 3.5f) refs[nr++] = power_at(win_buf, n, r, fs);
            }
        const float noise = median(refs, nr) + 1e-20f;
        const float p = power_at(win_buf, n, f, fs);
        snr[t] = 10.0f * log10f(p / noise + 1e-20f);
        if (lev) lev[t] = 10.0f * log10f(p + 1e-30f) + 20.0f * log10f(4.0f);
    }
}

void st_detect(const float *y, uint32_t n, float fs_low, st_result_t *r)
{
    memset(r, 0, sizeof(*r));
    r->channel = -1;
    r->seconds = n / fs_low;
    r->half_db[0] = r->half_db[1] = NAN;
    if (n > ST_LOW_MAX) n = ST_LOW_MAX;
    if (r->seconds < ST_MIN_S || n < 800) {
        for (int t = 0; t < ST_NTONES; t++) r->level_dbfs[t] = -200.0f;
        r->reason = "audio too short";
        return;
    }
    snr_db(y, n, fs_low, r->snr_db, r->level_dbfs);
    int a = -1, b = -1, c = -1;                              /* the three tones with the highest S/N */
    for (int t = 0; t < ST_NTONES; t++) {
        const float s = r->snr_db[t];
        if (a < 0 || s > r->snr_db[a]) { c = b; b = a; a = t; }
        else if (b < 0 || s > r->snr_db[b]) { c = b; b = t; }
        else if (c < 0 || s > r->snr_db[c]) { c = t; }
    }
    if (r->snr_db[b] < SNR_MIN_DB) { r->reason = "fewer than two tones"; return; }
    if (r->snr_db[c] > r->snr_db[b] - GAP_DB) { r->reason = "more than two tones"; return; }
    if (fabsf(r->level_dbfs[a] - r->level_dbfs[b]) > TWIST_DB) { r->reason = "tones too different"; return; }
    if (fminf(r->level_dbfs[a], r->level_dbfs[b]) < ABS_MIN_DBFS) { r->reason = "tones below the minimum level"; return; }
    const uint32_t h = n / 2;
    float s1[ST_NTONES], s2[ST_NTONES];
    snr_db(y, h, fs_low, s1, NULL);
    snr_db(y + h, n - h, fs_low, s2, NULL);
    r->half_db[0] = fminf(s1[a], s1[b]);
    r->half_db[1] = fminf(s2[a], s2[b]);
    if (fminf(r->half_db[0], r->half_db[1]) < HALF_SNR_DB) { r->reason = "tones not present for the whole capture"; return; }
    r->channel = channel_of(a, b);
    r->reason = "ok";
}

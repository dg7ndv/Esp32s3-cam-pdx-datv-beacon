/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control: recognizer of sub-audio tone pairs (C port of tools/subtone/subtone.py, T1 rules).
 * Portable C, no allocations: the audio comes in at any sampling rate (48 kHz for DATV AAC),
 * goes through the 300 Hz FIR computed only at the output points and is decimated to about 1 kHz; then Goertzel on the 7 tones. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define ST_NTONES   7
#define ST_NCH      21                  /* CH00..CH20 = coppie (0,1),(0,2)..(5,6) */
#define ST_NTAPS    481
#define ST_LOW_MAX  4096                /* samples at ~1 kHz kept: up to ~4 s */
#define ST_MIN_S    0.9f                /* minimum audio to decide (T1: 1.0 s holds up as well as 1.9 s; the FIR consumes 10 ms) */

extern const float st_tones_hz[ST_NTONES];

typedef struct {
    float taps[ST_NTAPS];               /* FIR already flipped */
    float ring[ST_NTAPS];
    uint32_t fs, decim, filled, pos, since;
    float fs_low;
    float low[ST_LOW_MAX];
    uint32_t nlow;
} st_decim_t;

typedef struct {
    int channel;                        /* 0..20, -1 = none */
    float snr_db[ST_NTONES], level_dbfs[ST_NTONES];
    float half_db[2];                   /* minimum S/N of the two tones in each half (if evaluated) */
    float seconds;                      /* audio analyzed */
    const char *reason;
} st_result_t;

/* prepares the decimator for fs Hz (8000..96000); false if fs is not supported */
bool st_decim_init(st_decim_t *d, uint32_t fs);
/* adds n samples (float in -1..1); the ~1 kHz samples accumulate in d->low (beyond ST_LOW_MAX they are discarded) */
void st_decim_push(st_decim_t *d, const float *x, uint32_t n);
void st_decim_push_s16(st_decim_t *d, const int16_t *x, uint32_t n, uint32_t channels);
/* recognition on y (n samples at fs_low Hz) */
void st_detect(const float *y, uint32_t n, float fs_low, st_result_t *r);
void st_channel_tones(int ch, int *a, int *b);

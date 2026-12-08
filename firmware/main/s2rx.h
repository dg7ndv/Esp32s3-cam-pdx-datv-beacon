/* ESP32-S3_PDX Parrot - IZ7PDX - GPL-3.0
 * DVB-S2 receiver (QPSK, CCM, one TS) on an int8 I/Q capture at 1 Msps (0.5 Msps for SR below 100 kS): C port of tools/parrot/s2_rx.py.
 * Portable C (also compiled on the PC for comparison with the prototype): memory from the environment's functions. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    void *(*alloc)(size_t n);        /* large memory (PSRAM on the S3) */
    void (*release)(void *p);
    void (*log)(const char *s);      /* optional */
    uint32_t (*ms)(void);            /* optional: milliseconds, for the timings */
    void (*on_call)(const char *call);   /* optional: callsign read from the SDT during decoding */
    int16_t *cst;                    /* optional: symbols of a frame for the constellation, I/Q x 8192 / average |s| */
    uint32_t cst_max;                /* I/Q pairs that cst can hold */
} s2rx_env_t;

typedef struct {
    bool detected;
    float peak_db, width_hz, freq_hz;
    uint32_t sr;
    int plframes, frames, ldpc_ok, bb_ok, ldpc_iter_sum;
    int modcod;                      /* QPSK MODCOD 1..11 */
    bool shortf, pilots;
    char fec[6];
    float mer_db, d_margin_db;
    uint32_t ts_packets, ts_crc_ok, ts_crc_bad;
    uint32_t cst_n;                  /* symbols put into env->cst */
    char service[48], provider[48], call[16];
    uint8_t vtype, atype;            /* stream_type of video and audio (PMT) */
    uint32_t ms_front, ms_sync, ms_frames, ms_total;
} s2rx_report_t;

/* iq: n int8 interleaved complex samples (I, Q), already with upright spectrum. sr_hint: 0 = estimated.
 * ts_out (optional): up to ts_max packets of 188 bytes; ts_ok (optional): CRC result of each packet
 * (1 good, 0 bad, 2 not verifiable). Returns the number of reconstructed TS packets. */
uint32_t s2rx_run(const int8_t *iq, uint32_t n, float fs, uint32_t sr_hint, const s2rx_env_t *env,
                  s2rx_report_t *rep, uint8_t *ts_out, uint32_t ts_max, uint8_t *ts_ok);

/* quick check (spectrum only) for listening: true if there is a signal at least 50 kHz wide and at least min_db above the noise */
bool s2rx_detect(const int8_t *iq, uint32_t n, float fs, const s2rx_env_t *env, float min_db, float *center,
                 float *width, float *peak_db);

/* true if the capture comes from the decimator of the board (RXSTREAM, PARROT): the detector compensates its response;
 * false for captures loaded from the PC (RXLOAD) */
void s2rx_set_board_capture(bool on);

/* true for narrow signals (SR 40..100 kS) captured with the LO shifted 80 kHz above the signal: the detector
 * ignores +-35 kHz around the LO (radio hump), looks for the signal only from -150 to -20 kHz and s2rx_detect accepts
 * widths from 32 to 90 kHz (carriers rejected) */
void s2rx_set_narrow(bool on);

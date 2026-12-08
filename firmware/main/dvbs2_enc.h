/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * DVB-S2 encoder on the ESP32-S3 (QPSK, CCM, a single TS): C port of tools/dvbs2/encoder.py, according to
 * ETSI EN 302 307-1 (5.1 mode adaptation, 5.2 BB scrambling, 5.3 BCH + LDPC, 5.4.1 QPSK, 5.5 PL framing). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const void *tab;           /* pdx_s2_table_t */
    bool shortf, pilots;
    uint32_t kbch, dfl, nldpc, kldpc, nk;   /* bit */
    uint32_t slots, nsym;      /* slots of 90 symbols of the code; symbols per PLFRAME (header included) */
    uint32_t deg;              /* BCH degree */
    uint32_t (*bch_tab)[6];    /* 256 entries, remainder of degree deg aligned at the top in 192 bits */
    uint8_t hdr[90];           /* PLHEADER: 2-bit codes (bit 0 = I, bit 1 = Q, 1 = +1) */
    uint8_t *prbs;             /* BB scrambler sequence, kbch bits */
    uint8_t *rot;              /* PL scrambling R(i), 4 per byte, nsym - 90 values */
    uint8_t *cw;               /* codeword: kldpc information bits + nk parity bits */
    uint32_t (*ldpc_rows)[12]; /* LDPC parity in q rows of 360 bits (work area) */
    uint32_t t_bch_us, t_ldpc_us, t_map_us;  /* times of the last frame */
} pdx_s2_t;

/* rate "1/4" ... "9/10"; returns NULL on success, otherwise the reason */
const char *pdx_s2_init(pdx_s2_t *s, const char *rate, bool shortf, bool pilots);
void pdx_s2_free(pdx_s2_t *s);
double pdx_s2_ts_bitrate(const pdx_s2_t *s, uint32_t sr);   /* useful TS bitrate, bit/s */

/* writer of 2-bit symbols, 4 per byte, first symbol in the low bits (format of the reader) */
typedef struct {
    uint8_t *buf;
    uint32_t pos;              /* symbols written */
} pdx_s2_out_t;

/* a PLFRAME from the DATA FIELD (dfl/8 bytes, already with the CRC-8 in place of the sync bytes) and from the SYNCD */
void pdx_s2_frame(pdx_s2_t *s, const uint8_t *data_field, uint16_t syncd, pdx_s2_out_t *out);

/* mode adaptation (5.1.4): replaces the sync byte of each TS packet with the CRC-8 of the previous one */
uint8_t pdx_s2_crc8(const uint8_t *p, uint32_t n);

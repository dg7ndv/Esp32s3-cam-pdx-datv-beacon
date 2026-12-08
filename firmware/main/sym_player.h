/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Player of the symbols prepared on the PC ("symbols" partition). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "rf_s3.h"

/* header of the symbol file (64 bytes, little endian), followed by the symbols: 4 per byte */
#define PDX_SYM_MAGIC "PDXSYM01"
typedef struct __attribute__((packed)) {
    char magic[8];
    uint32_t sr;          /* symbol rate, S/s */
    uint32_t nsym;        /* symbols in the loop (multiple of 4) */
    uint32_t crc32;       /* CRC-32 (zlib) of the nsym/4 bytes of symbols */
    uint32_t flags;       /* reserved */
    char label[40];       /* description, terminated by 0 */
} pdx_sym_header_t;

/* opens the partition and checks header and CRC; why receives the reason if it fails */
bool pdx_sym_open(pdx_sym_header_t *hdr, const char **why);
/* circular buffer of the symbols (also for live_tx.c) */
pdx_rf_ring_t *pdx_sym_ring(void);
/* transmits the loop for ms milliseconds with the QPSK RRC modulator */
uint32_t pdx_sym_play(int amp, int dci, int dcq, uint32_t ms, pdx_rf_abort_fn abort_fn);

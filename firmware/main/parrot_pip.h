/* ESP32-S3_PDX Parrot - IZ7PDX - GPL-3.0
 * Box of the QSO reply (P4, 06/11): the received image (H.264: an intact IDR picture decoded and reduced
 * to 160x90) or the QPSK constellation (H.265 or non-decodable image). Kept in uninitialized PSRAM
 * (EXT_RAM_NOINIT_ATTR) with CRC: it survives the software restart between the decoding and the reply TX. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PDX_PIP_W 160
#define PDX_PIP_H 90

/* image from the received TS (packets of 188 bytes, ok[i] != 0 = good CRC); false if no decodable H.264 IDR.
 * info: short text for the logs and for the label (e.g. "H.264 640x360") */
bool pdx_pip_from_ts(const uint8_t *ts, const uint8_t *ok, uint32_t np, char *info, size_t n);
/* constellation from the symbols (I/Q x 8192 / average |s|, see s2rx_env_t.cst) */
void pdx_pip_from_const(const int16_t *iq, uint32_t n, const char *label);
void pdx_pip_clear(void);
bool pdx_pip_valid(void);
int pdx_pip_w(void);                       /* size of the box (0 if absent) */
int pdx_pip_h(void);
const char *pdx_pip_label(void);          /* "RX H.264 640x360" o "RX H.265 QPSK"... */
/* copies the box (with a white border of 2 px) into a YUYV image w x h, top left corner of the image x, y */
void pdx_pip_paste(uint8_t *yuyv, int w, int h, int x, int y);

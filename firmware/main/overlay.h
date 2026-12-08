/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Overlay on YUYV images (YUV 4:2:2, Y0 U Y1 V): boxes and text with the 8x16 font. */
#pragma once
#include <stdint.h>

/* solid box (x rounded to pixel pairs for the chrominance) */
void pdx_ovl_box(uint8_t *yuyv, int w, int h, int x, int y, int bw, int bh, uint8_t Y, uint8_t U, uint8_t V);
/* 50% transparent box on the image */
void pdx_ovl_box50(uint8_t *yuyv, int w, int h, int x, int y, int bw, int bh, uint8_t Y, uint8_t U, uint8_t V);
/* white text on a 50% dark background, enlarged scale times; returns the width in pixels */
int pdx_ovl_text(uint8_t *yuyv, int w, int h, int x, int y, const char *s, int scale);
/* testo scuro su una fascia piena colorata (telecontrollo: righe del comando in giallo), larga bw pixel */
void pdx_ovl_text_band(uint8_t *yuyv, int w, int h, int x, int y, int bw, const char *s, uint8_t Y, uint8_t U, uint8_t V);

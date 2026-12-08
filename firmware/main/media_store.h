/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Beacon images and videos in the "symbols" partition (offsets relative to the partition, which starts at 0x210000):
 *
 *   0x000000  precomputed DVB-S2 symbols (PLAY, tests)
 *   0x600000  STANDARD test card, PDXES001 elementary streams (tools/make_es.py)          protected
 *   0x700000  CUSTOM test card video, PDXES001, up to 3 MB                                writable
 *   0xA00000  STANDARD PiP background, PDXIMG01 320x240 YUYV image (tools/make_bg.py)     protected
 *   0xA40000  CUSTOM image, PDXIMG01 320x240 YUYV                                         writable
 *   0xC00000  test vectors of the DVB-S2 encoder (S2TEST)
 *
 * "Protected": the firmware has no command that writes or erases the standard areas; writes (web page,
 * serial port) are accepted only inside the two custom areas. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PDX_ES_STD_OFF  0x600000u
#define PDX_ES_STD_SIZE 0x100000u
#define PDX_ES_USR_OFF  0x700000u
#define PDX_ES_USR_SIZE 0x300000u
#define PDX_IMG_STD_OFF 0xA00000u
#define PDX_IMG_USR_OFF 0xA40000u
#define PDX_IMG_SIZE    0x40000u

#define PDX_IMG_W 320
#define PDX_IMG_H 240
#define PDX_IMG_HDR 64u
#define PDX_IMG_BYTES (PDX_IMG_HDR + PDX_IMG_W * PDX_IMG_H * 2u)

typedef enum { PDX_MEDIA_ES_STD, PDX_MEDIA_ES_USR, PDX_MEDIA_IMG_STD, PDX_MEDIA_IMG_USR } pdx_media_t;

/* header of the images: magic "PDXIMG01", width, height, format (1 = YUYV), data bytes, CRC-32 of the data,
 * label[36] */
typedef struct {
    char magic[8];
    uint16_t w, h;
    uint32_t fmt, len, crc;
    char label[36];
    uint8_t rsv[4];
} pdx_img_header_t;

/* file mapped and verified (header and sizes; for images also the CRC); NULL if missing or invalid */
const uint8_t *pdx_media_map(pdx_media_t m, const char **why);
/* short description for the web page and the serial port ("missing" if absent) */
void pdx_media_describe(pdx_media_t m, char *out, size_t n);

/* writing of a custom area: begin erases as it goes, write appends, end verifies the content */
const char *pdx_media_write_begin(pdx_media_t m, uint32_t total);
const char *pdx_media_write(const uint8_t *data, uint32_t len);
const char *pdx_media_write_end(void);
const char *pdx_media_erase_user(pdx_media_t m);

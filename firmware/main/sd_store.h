/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * microSD of the board (phases 2a/2b/2c, 30/11/2026): FAT mount, information and list of the test cards
 * PDXES001 in the /beacon folder. 1-bit SDMMC bus: CMD 38, CLK 39, D0 40 (Freenove-type ESP32-S3 CAM boards). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PDX_SD_MOUNT "/sd"
#define PDX_SD_DIR   "/sd/beacon"
#define PDX_SD_MAX_FILES 32
#define PDX_SD_FILE_MAX  (4u * 1024u * 1024u)   /* a test card from the SD sits entirely in PSRAM during the TX */

typedef struct {
    char name[64];          /* name of the file in the /beacon folder */
    uint32_t size;          /* byte */
    bool valid;             /* PDXES001 header consistent */
    char desc[80];          /* "label, H.265, loop 19.2 s" or the reason for the rejection */
} pdx_sd_file_t;

/* formats the microSD as FAT32 (erases everything) and creates /beacon; NULL if OK. Only from the SDFORMAT CONFERMO command */
const char *pdx_sd_format(void);
/* mounts the card if not already mounted (never formats); NULL if OK, otherwise the reason */
const char *pdx_sd_mount(void);
bool pdx_sd_mounted(void);
/* capacity and free space in MB (after a successful mount) */
void pdx_sd_space(uint32_t *total_mb, uint32_t *free_mb, char *card, size_t card_n);
/* list of the .bin files in /beacon (at most max); returns how many it wrote, -1 if the card cannot be mounted */
int pdx_sd_list(pdx_sd_file_t *out, int max);
/* prints card, space and list on the serial port (SDINFO command) */
void pdx_sd_print(void);

/* phase 2b: the test card name from /beacon read into a PSRAM buffer and verified; NULL if it fails (desc = reason,
 * otherwise the description). The buffer stays valid until the next load or pdx_sd_release() */
const uint8_t *pdx_sd_load(const char *name, uint32_t *size, char *desc, size_t dn);
void pdx_sd_release(void);
/* phase 2c: upload from the dashboard (temporary file, verified, then renamed) and deletion */
const char *pdx_sd_write_begin(const char *name, uint32_t total);
const char *pdx_sd_write(const uint8_t *d, uint32_t n);
const char *pdx_sd_write_end(bool ok, char *desc, size_t dn);
const char *pdx_sd_delete(const char *name);
/* {"ok":true,"card":"SP64G","mb":..,"free":..,"max":..,"files":[{"name":..,"size":..,"ok":..,"desc":..}]} */
int pdx_sd_json(char *b, unsigned n);

/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Correction of the 40 MHz crystal (15/11/2026, test on the DevKitC-1 at +28 ppm): the S3 derives both the TX and the
 * RX LO from the crystal, so the same error shifts the TX and the Parrot listening.
 * Estimated crystal error in ppm (positive = the board transmits higher than it should):
 *     e(T) = p0 + c1 (T - Tref) + c2 (T - Tref)^2       T = chip temperature (internal sensor)
 * The frequency programmed into the PLL is f_true / (1 + e/1e6): corrected at every tuning (start of every beacon
 * segment, every Parrot look). Within a segment the drift is not followed (changing the PLL in TX = phase jump).
 * Configuration in NVS (namespace "beacon", key "xtal"), separate from the beacon one; factory default all 0. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_XTAL_VERSION 1
#define PDX_XTAL_PPM_MAX 100.0f

typedef struct {
    uint16_t version;
    uint8_t on;                   /* 0 = no correction */
    uint8_t reserved;
    float p0;                     /* ppm a Tref */
    float c1;                     /* ppm/°C */
    float c2;                     /* ppm/°C^2 */
    float tref;                   /* °C */
} pdx_xtal_t;

extern pdx_xtal_t pdx_xtal;

bool pdx_xtal_load(void);
bool pdx_xtal_save(void);
void pdx_xtal_print(void);

float pdx_xtal_temp(void);        /* chip temperature (read at most once per second), NAN if absent */
float pdx_xtal_ppm(void);         /* error estimated now (0 if off) */
/* correction in Hz to add to the true frequency to get the one to program (negative if the crystal is fast) */
int32_t pdx_xtal_corr_hz(uint64_t f_hz);

/* keys: xtal (on/off), xtalp0, xtalc1, xtalc2, xtaltref */
bool pdx_xtal_key(const char *key);
const char *pdx_xtal_set(const char *key, const char *value);
int pdx_xtal_json(char *b, unsigned n);   /* {"on":..,"p0":..,"c1":..,"c2":..,"tref":..,"t":..,"ppm":..,"hz":..} */

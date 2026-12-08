/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control T2a: configuration (NVS, "beacon" namespace, key "tele", separate from the beacon configuration
 * so that going back to v1.2.0 loses nothing): channel -> function mapping, authorized callsigns, frequencies
 * F1-F6 for QSY, automatic return to the base frequency, optional PIN, "safe" configuration (key "safe"). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "beacon_cfg.h"

#define PDX_TELE_VERSION 1
#define PDX_TELE_WIFI_S 600          /* WIFI SETUP: access point on for 10 minutes (extended while a phone is connected) */
#define PDX_TELE_MIG_WIFI 0x01       /* reserved[0]: free CH19 already moved to WIFI SETUP (T2a/T2b configurations) */
#define PDX_TELE_CH      21       /* CH00..CH20 */
#define PDX_TELE_CALLS   10
#define PDX_TELE_QSY     6        /* F1..F6 */
#define PDX_TELE_QSY_WINDOW_S 120 /* after a CH03 (QSY menu) the QSY channels F1-F6 are valid for 120 s */

/* channel functions (the order is the one saved in NVS: only append at the end) */
enum {
    PDX_TF_NONE, PDX_TF_HELP, PDX_TF_RESUME, PDX_TF_OFF, PDX_TF_QSY_MENU,
    PDX_TF_QSY1, PDX_TF_QSY2, PDX_TF_QSY3, PDX_TF_QSY4, PDX_TF_QSY5, PDX_TF_QSY6,
    PDX_TF_LVL_DOWN, PDX_TF_LVL_UP, PDX_TF_SR_NEXT, PDX_TF_STATUS, PDX_TF_MONO_STD, PDX_TF_MONO_USR,
    PDX_TF_CAM, PDX_TF_SAFE, PDX_TF_REBOOT, PDX_TF_TEST, PDX_TF_WIFI,
    PDX_TF_N
};

typedef struct {
    uint16_t version;
    uint8_t enabled;                          /* 0 = tones are recognized but no command is executed */
    uint8_t ret_h;                            /* return to the base frequency after N hours without commands (0 = never) */
    uint8_t ch_fn[PDX_TELE_CH];               /* PDX_TF_* for each channel */
    uint8_t reserved[3];
    char calls[PDX_TELE_CALLS][12];           /* authorized base callsigns ("" = free) */
    uint32_t qsy_khz[PDX_TELE_QSY];           /* IF frequencies F1-F6, kHz (0 = not set) */
    char pin[9];                              /* PIN in the SDT provider of the remote station ("" = not required) */
    uint8_t off;                              /* 1 = BEACON OFF from remote control: no cycle, listen only */
    uint16_t cam_saved_s;                     /* camera duration before a remote CAMERA OFF */
    uint32_t base_khz;                        /* frequency before the first QSY (0 = no QSY active) */
} pdx_tele_t;

extern pdx_tele_t pdx_tele;                   /* configuration in use (protected by pdx_cfg_lock like the beacon one) */

void pdx_tele_defaults(pdx_tele_t *t);
bool pdx_tele_load(void);                     /* false = no saved configuration (defaults remain) */
bool pdx_tele_save(void);
void pdx_tele_print(void);
/* chiavi: tele, toff, tret, tpin, tch0..tch20, tcall0..tcall9, tqsy1..tqsy6; NULL if successful, otherwise the reason.
 * pdx_tele_key() tells whether a key belongs to remote control (for /api/set and SET) */
bool pdx_tele_key(const char *key);
const char *pdx_tele_set(const char *key, const char *value);
int pdx_tele_json(char *b, unsigned n);       /* {"on":..,"ret":..,"ch":[..],"calls":[..],"qsy":[..],"pin":0|1,"safe":..} */

const char *pdx_tele_fn_id(int fn);           /* "help", "qsy1"... */
const char *pdx_tele_fn_label(int fn);        /* short text for the help test card: "HELP", "QSY F1"... */
/* base callsign: the longest piece between the "/" with letters and digits (IZ7PDX/P -> IZ7PDX, EA/IZ7PDX -> IZ7PDX) */
void pdx_tele_base_call(const char *call, char *out, unsigned n);
bool pdx_tele_authorized(const char *call);

/* "safe" beacon configuration for the SAFE channel: the applied configuration saved separately */
bool pdx_tele_safe_store(const pdx_cfg_t *c);
bool pdx_tele_safe_load(pdx_cfg_t *c);

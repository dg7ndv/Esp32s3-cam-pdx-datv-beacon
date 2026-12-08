/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Configuration of the functions added on 30/11/2026 (NVS, namespace "beacon", key "ext", separate from the
 * beacon configuration so that earlier versions lose nothing):
 *   - playlist of test cards on the microSD (monosrc SD), one file per cycle in rotation;
 *   - Wi-Fi client: with TX stopped the beacon connects to a fixed network (fallback to the access point), time from NTP;
 *   - Parrot Mute: no cycle, listening only; reply with N QRK to whoever transmits on the same frequency and SR;
 *   - time from GPS (NEO-6M, NMEA 9600 baud on a GPIO) and synchronized TX/RX slots (FT8/WSPR style);
 *   - automatic QSO between beacons in the slots, with a maximum number of repetitions per step. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_EXT_VERSION 1
#define PDX_EXT_SD_N    8         /* files in the playlist */
#define PDX_EXT_SD_NAME 48        /* name of a file in /beacon (with .bin) */

enum { PDX_SLOT_PAR_EVEN, PDX_SLOT_PAR_ODD };          /* TX in even / odd slots */
enum { PDX_QSO_ANSWER, PDX_QSO_CQ };                   /* automatic QSO: reply only / CQ call */

typedef struct {
    uint16_t version;
    /* microSD */
    uint8_t sd_n;                                      /* files in the playlist (0 = empty) */
    uint8_t rsv0;
    char sd[PDX_EXT_SD_N][PDX_EXT_SD_NAME];
    /* Wi-Fi client */
    uint8_t sta_on;
    uint8_t rsv1[3];
    char sta_ssid[33];
    char sta_pass[64];
    /* Parrot Muto */
    uint8_t mute_on;
    uint8_t mute_n;                                    /* QRK replies in a row (1..10), each of parrot_reply s */
    uint8_t mute_hold_min;                             /* no reply to the same callsign for N minutes (0..240) */
    uint8_t mute_sr_tol;                               /* tolerance of the received symbol rate, % (1..30) */
    /* ora e slot */
    uint8_t gps_on;                                    /* NMEA GPS connected */
    uint8_t gps_pin;                                   /* GPIO of the GPS TX (input of the ESP) */
    uint8_t gps_loc;                                   /* locator taken from the GPS */
    uint8_t slot_on;
    uint16_t slot_s;                                   /* duration of a slot (30, 60, 120 s) */
    uint8_t slot_par;                                  /* PDX_SLOT_PAR_* */
    /* automatic QSO */
    uint8_t qso_on;
    uint8_t qso_mode;                                  /* PDX_QSO_* */
    uint8_t qso_cq_every;                              /* CQ every N free TX slots (1..10) */
    uint8_t qso_tries;                                 /* maximum repetitions of a step (1..10) */
    uint8_t rsv2;
} pdx_ext_t;

extern pdx_ext_t pdx_ext;                              /* protected by pdx_cfg_lock like the beacon configuration */

void pdx_ext_defaults(pdx_ext_t *x);
bool pdx_ext_load(void);
bool pdx_ext_save(void);
void pdx_ext_print(void);

/* keys: sdlist, wsta, wssid, wspass, mute, muten, muteh, mutetol, gps, gpspin, gpsloc, slot, slots, slotpar, qso,
 * qsomode, qsoevery, qsotries */
bool pdx_ext_key(const char *key);
const char *pdx_ext_set(const char *key, const char *value);
/* {"sd":[..],"sta":..,"ssid":"..","spass":0|1,"mute":..,...}: the password is never sent out */
int pdx_ext_json(char *b, unsigned n);

/* safe JSON string (printable characters without quotes and backslashes) */
void pdx_json_safe(char *s);

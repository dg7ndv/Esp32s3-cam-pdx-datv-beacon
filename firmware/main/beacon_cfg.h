/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Beacon configuration saved in NVS and autonomous cycle (test card / camera / pause). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "rf_s3.h"

#define PDX_CFG_VERSION 6

typedef struct {
    uint16_t version;
    uint8_t auto_tx;        /* 1 = at power-on it starts by itself after boot_wait_s */
    uint8_t reserved;
    uint32_t freq_khz;      /* 2300000..2450000 */
    int16_t amp;            /* 1..PDX_RF_AMP_MAX */
    int16_t dci, dcq;       /* DC correction of the modulator */
    uint16_t mono_s;        /* duration of the test card in each cycle, s (0 = skipped) */
    uint16_t cam_s;         /* duration of the live camera in each cycle, s (0 = skipped) */
    uint16_t pause_s;       /* TX off between one cycle and the next, s */
    uint16_t boot_wait_s;   /* wait before the automatic start, s (minimum 10) */
    char callsign[16];
    char ap_pass[24];       /* WPA2 password of the configuration access point (8..23 characters) */
    /* since version 3 */
    uint8_t mono_src;       /* PDX_MONO_*: standard test card, custom video, custom image */
    uint8_t cam_mode;       /* PDX_CAMMODE_*: camera full screen or as PiP on the test card */
    uint8_t pip_bg;         /* PiP background: 0 standard, 1 custom image */
    uint8_t ovl;            /* overlay with callsign and frequency on the live videos */
    char fec[6];            /* "1/2" ... "9/10" (DVB-S2 QPSK, normal frames with pilots) */
    /* since version 4: output used as IF towards an external mixer (transverter) */
    uint32_t lo_khz;        /* external local oscillator, kHz (0 = no mixer: transmit on the IF) */
    uint8_t xvtr;           /* PDX_XVTR_*: final frequency = LO + IF or |LO - IF| */
    uint8_t led;            /* PDX_LED_*: 0 normal, 1 minimum, 2 off (was reserved: 0 in the saved configurations) */
    uint8_t telem;          /* telemetry line in the overlay: chip temperature, power-on time, cycle */
    uint8_t sr_sel;         /* PDX_SR_*: symbol rate (was reserved: 0 = 333 kS also in the configurations saved before) */
    /* since version 5 */
    char locator[8];        /* QTH locator Maidenhead (4 or 6 characters, "" = not shown) */
    /* since version 6 (v1.2.0) */
    uint8_t cam_flip;       /* bit 0: camera flipped horizontally, bit 1: vertically */
    uint8_t parrot_on;      /* Parrot: listening during the cycle pauses, reply with QRZ and QRK */
    uint8_t parrot_reply;   /* duration of the reply, s (10..250) */
    uint8_t parrot_stab;    /* wait between the signal found and the capture, s (0..30) */
} pdx_cfg_t;

#define PDX_PARROT_PAUSE_MIN 30u   /* minimum recommended pause with the Parrot: peeks + capture + decoding ~25 s */

#define PDX_CAMFLIP_H 1u
#define PDX_CAMFLIP_V 2u

/* PDX_MONO_SD (30/11): scaletta di monoscopi .bin sulla microSD, un file per ciclo a rotazione (ext_cfg.h) */
enum { PDX_MONO_STD, PDX_MONO_USR_VIDEO, PDX_MONO_USR_IMAGE, PDX_MONO_LIVE, PDX_MONO_SD, PDX_MONO_N };
enum { PDX_XVTR_SUM, PDX_XVTR_DIFF };
/* in fondo le velocità basse (aggiunte dopo: gli indici salvati in NVS restano validi) */
enum { PDX_SR_333, PDX_SR_125, PDX_SR_250, PDX_SR_500, PDX_SR_1000, PDX_SR_40, PDX_SR_50, PDX_SR_66, PDX_SR_100, PDX_SR_N };
#define PDX_SR_SHORTF 100000u   /* sotto questo SR frame corti (16200 bit): il primo frame arriva prima (ESP32-ATV) */
uint32_t pdx_cfg_sr(const pdx_cfg_t *c);   /* symbol rate in S/s */

#define PDX_LO_MAX_KHZ 100000000u   /* 100 GHz */
/* final on-air frequency for an IF; *inverted = spectrum inverted by the mixer (LO above the IF, difference product) */
uint64_t pdx_cfg_final_khz(const pdx_cfg_t *c, uint32_t if_khz, bool *inverted);
/* provider name in the SDT, with the final frequency ("BEACON 10368.250 MHz"): the receiver shows it */
const char *pdx_cfg_provider(const pdx_cfg_t *c, uint32_t if_khz);
/* telemetry line for the overlay ("TEMP 41C  UP 3h12m  CYCLE 5"); NULL if disabled */
const char *pdx_cfg_telemetry(const pdx_cfg_t *c, uint32_t cycle);
enum { PDX_CAMMODE_FULL, PDX_CAMMODE_PIP };

/* output level in THEORETICAL dB relative to the maximum (amplitude PDX_RF_AMP_MAX = 0 dB, -6 dB = half amplitude):
 * the value 1..480 is the digital amplitude of the DAC; the real dBm at the connector require a measured calibration */
#define PDX_LEVEL_MIN_DB (-40.0)
#define PDX_LEVEL_CFG_MAX_DB (-5.0)   /* maximum for the beacon: beyond it compression starts (test of 30/10) */
int pdx_level_to_amp(double db);
double pdx_amp_to_level(int amp);
/* "-7.6", "-7.6dB" or "0dB" = level in dB; a positive number without "dB" = amplitude 1..480; -1 if invalid */
int pdx_parse_amp(const char *s);

void pdx_cfg_defaults(pdx_cfg_t *c);
bool pdx_cfg_load(pdx_cfg_t *c);          /* false = no saved configuration (the default values remain) */
bool pdx_cfg_save(const pdx_cfg_t *c);
void pdx_cfg_print(const pdx_cfg_t *c);
/* SET <key> <value>: returns NULL on success, otherwise the reason */
const char *pdx_cfg_set(pdx_cfg_t *c, const char *key, const char *value);

/* beacon cycle until stop: tx_abort is called inside the modulation loops (it must read registers only),
 * idle_abort in the pauses; returns the number of completed cycles */
/* pause between one cycle and the next (s seconds, TX off): false if stopped. With the Parrot on it listens and may restart */
typedef bool (*pdx_pause_fn)(const pdx_cfg_t *c, uint32_t s);
uint32_t pdx_beacon_run(const pdx_cfg_t *c, pdx_rf_abort_fn tx_abort, pdx_pause_fn pause_fn);
/* un segmento del ciclo (monoscopio o camera) di secs secondi, usato anche dagli slot sincronizzati; false se la TX
 * è stata fermata. qso1..qso3 (facoltativi): righe del QSO automatico in sovrimpressione, qso_prov = fornitore SDT */
bool pdx_beacon_segment(const pdx_cfg_t *c, uint32_t cycle, bool mono, uint32_t secs, pdx_rf_abort_fn tx_abort,
                        bool *sent, const char *qso1, const char *qso2, const char *qso_prov);
/* nome del file SD che il prossimo segmento userà (per la seriale e la dashboard), "" se nessuno */
const char *pdx_sd_next_name(void);

/* ultimo errore della camera nel ciclo (NULL = nessuno; count = segmenti camera falliti di fila); vale anche dopo il
 * riavvio software di fine TX */
const char *pdx_cam_last_error(uint32_t *count);

/* numero decimale con la virgola o con il punto (come strtod) */
double pdx_strtod_dec(const char *s, char **end);

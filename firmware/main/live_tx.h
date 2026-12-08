/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * TX with the TS generated on the ESP: multiplexer (ts_mux) -> DVB-S2 (dvbs2_enc) on core 1 -> circular buffer ->
 * QPSK RRC modulator on core 0. Video from the ES file (precoded test card) or H.264 generated live
 * (camera, camera in PiP, still image); the audio always comes from the ES file. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rf_s3.h"

typedef enum { PDX_LV_ES, PDX_LV_CAM, PDX_LV_PIP, PDX_LV_IMG } pdx_live_video_t;

/* maximum SR for the live modes (camera, PiP, image): at 1000 kS the symbol buffer in internal RAM (32 KB = 0.13 s)
 * is shorter than the encoding of one H.264 frame (up to 153 ms) and runs empty (test of 01/11: image missing).
 * Above this SR the standard test card is transmitted. */
#define PDX_LIVE_SR_MAX 500000u

typedef struct {
    uint32_t sr;
    const char *fec;                     /* "3/4" ... */
    bool shortf, pilots;
    int amp, dci, dcq;
    const char *service, *provider;
    pdx_live_video_t video;
    const uint8_t *es;                   /* PDXES001 file: audio always, video with PDX_LV_ES */
    const uint8_t *bg;                   /* PDXIMG01 image for PiP and still image */
    int cam_fps, cam_kbps;               /* 0 = automatic (kbit/s from the TS bitrate) */
    bool ovl_full;                       /* overlay with callsign and frequency (otherwise only the band at the bottom) */
    const char *telem;                   /* telemetry line (NULL = none), prepared before the TX */
    uint64_t freq_khz;                   /* final frequency on air, for the overlay */
    const char *locator;                 /* QTH locator in the overlay (NULL or "" = none) */
    const char *qrk1, *qrk2, *qrk3, *qrk4;   /* Parrot: "QSO <CALL>" and QRK data, on a band (NULL = nothing) */
    int16_t pip_x;                       /* Parrot: x of the received-image box (0 = none): texts and bar stop before it */
    const char *cmd1, *cmd2;             /* remote control: command lines in yellow at the bottom (NULL or "" = nothing) */
    const char (*page)[41];              /* remote control: test card as a page (HELP, QSY, STATUS, TEST); '!' = highlighted */
    int page_n;                          /* lines of the page (0 = normal reply) */
} pdx_live_cfg_t;

const char *pdx_live_video_name(pdx_live_video_t v);
/* diagnosis without RF: TS packets of a live mode printed in hexadecimal (lines "T <hex>") */
const char *pdx_live_dump(const pdx_live_cfg_t *c, uint32_t npk);
/* transmits for ms milliseconds (stop with abort_fn); returns the ms transmitted, why receives any error */
uint32_t pdx_live_play(const pdx_live_cfg_t *c, uint32_t ms, pdx_rf_abort_fn abort_fn, const char **why);

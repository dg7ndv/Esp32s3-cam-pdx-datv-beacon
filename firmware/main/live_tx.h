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
    const uint8_t *es;                   /* file PDXES001: audio sempre, video con PDX_LV_ES */
    const uint8_t *bg;                   /* immagine PDXIMG01 per PiP e immagine fissa */
    int cam_fps, cam_kbps;               /* 0 = automatico (kbit/s dal bitrate del TS) */
    bool ovl_full;                       /* sovrimpressione con QRZ e frequenza (altrimenti solo la fascia in basso) */
    const char *telem;                   /* riga di telemetria (NULL = nessuna), preparata prima della TX */
    uint64_t freq_khz;                   /* frequenza finale in aria, per la sovrimpressione */
    const char *locator;                 /* QTH locator in sovrimpressione (NULL o "" = nessuno) */
    const char *qrk1, *qrk2, *qrk3, *qrk4;   /* Parrot: "QSO <QRZ>" e dati del QRK, su una fascia (NULL = niente) */
    int16_t pip_x;                       /* Parrot: x del riquadro del ricevuto (0 = nessuno): testi e barra si fermano prima */
    const char *cmd1, *cmd2;             /* telecontrollo: righe del comando in giallo in basso (NULL o "" = niente) */
    const char (*page)[41];              /* telecontrollo: monoscopio a pagina (HELP, QSY, STATUS, TEST); '!' = evidenziata */
    int page_n;                          /* righe della pagina (0 = risposta normale) */
} pdx_live_cfg_t;

const char *pdx_live_video_name(pdx_live_video_t v);
/* diagnosis without RF: TS packets of a live mode printed in hexadecimal (lines "T <hex>") */
const char *pdx_live_dump(const pdx_live_cfg_t *c, uint32_t npk);
/* transmits for ms milliseconds (stop with abort_fn); returns the ms transmitted, why receives any error */
uint32_t pdx_live_play(const pdx_live_cfg_t *c, uint32_t ms, pdx_rf_abort_fn abort_fn, const char **why);

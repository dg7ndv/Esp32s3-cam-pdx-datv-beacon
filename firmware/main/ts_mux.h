/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * MPEG-TS multiplexer on the ESP (phase C2): one program, PAT/PMT/SDT, PCR on a dedicated PID, video and audio PES with
 * always increasing timestamps, CBR at the bitrate of the MODCOD (null packets). Source: "PDXES001" elementary streams
 * (tools/make_es.py) repeated in a loop, adding the loop duration at every turn. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_ES_OFFSET 0x600000u          /* PDXES001 file in the "symbols" partition */

typedef struct {
    char magic[8];
    uint32_t nunits, loop_ticks, vtype, atype, data_off;
    char label[36];
} pdx_es_header_t;

typedef struct {
    uint8_t kind, rsv[3];                /* 0 video, 1 audio */
    uint32_t pts, off, len;
} pdx_es_unit_t;

typedef struct {
    const uint8_t *data;                 /* mapped file */
    const pdx_es_header_t *hdr;
    const pdx_es_unit_t *units;
    uint32_t loop;                       /* completed turns of the loop of this stream */
    uint32_t next;                       /* next unit of this type */
    /* PES in progress */
    uint8_t ph[14];
    uint32_t ph_len, ph_pos;
    const uint8_t *pl;
    uint32_t pl_rem;
    bool active;
} pdx_es_cursor_t;

#define PDX_VQ_LEN 4                     /* fotogrammi in coda (modo camera) */
#define PDX_MUX_ABUF 1024                /* byte massimi di un PES audio */
#define PDX_MUX_AGROUP 8                 /* frame AAC massimi in un PES audio (8 x 21,3 ms) */
/* intervalli delle tabelle (s): normale / TS sotto 150 kbit/s */
#define PDX_MUX_PSI_S 0.25
#define PDX_MUX_PSI_LOW_S 0.5
#define PDX_MUX_PCR_S 0.08
#define PDX_MUX_PCR_LOW_S 0.1

typedef struct {
    uint8_t *buf;                        /* provided by the caller, stays valid until the PES has been sent */
    uint32_t len;
    uint64_t pts;                        /* 90 kHz, absolute */
} pdx_vq_entry_t;

typedef struct {
    double rate;                         /* bit/s del TS */
    uint8_t vtype;                       /* stream_type del video nel PMT: 0x24 H.265, 0x1B H.264 */
    uint16_t vpid;                       /* PID del video: diverso per codec, così il ricevitore crea un decoder nuovo */
    uint8_t pmt_ver;                     /* versione del PMT: cambia a ogni segmento */
    uint64_t t0_90k;                     /* tempo del primo pacchetto: prosegue da un segmento all'altro */
    bool vqueue;                         /* video dalla coda (camera) invece che dal file ES */
    bool no_audio;                       /* TS senza audio (PMT con il solo video): SR sotto 100 kS */
    bool lowrate;                        /* TS sotto 150 kbit/s: PAT/PMT ogni 0,5 s e PCR ogni 100 ms */
    pdx_vq_entry_t vq[PDX_VQ_LEN];
    volatile uint32_t vq_r, vq_w;
    bool vq_sending;
    uint64_t n;                          /* packets emitted */
    uint64_t pts_base;                   /* 90 kHz: presentation time of the start of the first turn */
    uint64_t next_psi, next_sdt, next_pcr;   /* in packets */
    uint8_t cc[5];                       /* PAT, PMT, SDT, video, audio */
    uint8_t psi_pending;                 /* 1 = PMT to be sent after the PAT */
    char service[24], provider[40];
    const pdx_es_header_t *es;
    pdx_es_cursor_t v, a;
    uint32_t late;                       /* PES iniziati dopo il loro tempo di decodifica */
    uint8_t abuf[PDX_MUX_ABUF];          /* più frame AAC consecutivi in un solo PES (meno riempimento) */
    uint32_t stats_null, stats_video, stats_audio;
} pdx_mux_t;

/* apre il file ES mappato (audio dal file, se non tolto con no_audio dopo l'apertura; video dal file oppure, con vqueue,
 * dalla coda); NULL se riuscito */
const char *pdx_mux_init(pdx_mux_t *m, const uint8_t *es_file, double rate, const char *service, const char *provider,
                         bool vqueue);
uint64_t pdx_mux_now_90k(const pdx_mux_t *m);           /* tempo del multiplexer (pacchetti emessi) */
bool pdx_mux_vq_space(const pdx_mux_t *m);              /* c'è posto per un fotogramma nella coda */
pdx_vq_entry_t *pdx_mux_vq_slot(pdx_mux_t *m);          /* posto libero: il chiamante riempie buf, len, pts */
void pdx_mux_vq_commit(pdx_mux_t *m);                   /* mette in coda il fotogramma del posto libero */
void pdx_mux_next(pdx_mux_t *m, uint8_t pkt[188]);      /* prossimo pacchetto da 188 byte */
void pdx_mux_before_reboot(void);                       /* il tempo del flusso prosegue dopo il riavvio (RTC) */
/* bit/s che il multiplexer userà davvero per il file ES (pacchetti interi di video e audio raggruppato, PAT/PMT, PCR,
 * SDT) a un TS di rate bit/s: deve restare sotto il rate, altrimenti il video arriva dopo il suo PTS */
double pdx_mux_need_bps(const uint8_t *es_file, bool with_video, bool with_audio, double rate);

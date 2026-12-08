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

#define PDX_VQ_LEN 4                     /* frames in the queue (camera mode) */
#define PDX_MUX_ABUF 1024                /* maximum bytes of an audio PES */
#define PDX_MUX_AGROUP 8                 /* maximum AAC frames in an audio PES (8 x 21.3 ms) */
/* table intervals (s): normal / TS below 150 kbit/s */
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
    double rate;                         /* bit/s of the TS */
    uint8_t vtype;                       /* video stream_type in the PMT: 0x24 H.265, 0x1B H.264 */
    uint16_t vpid;                       /* video PID: different per codec, so the receiver creates a new decoder */
    uint8_t pmt_ver;                     /* PMT version: changes at every segment */
    uint64_t t0_90k;                     /* time of the first packet: continues from one segment to the next */
    bool vqueue;                         /* video from the queue (camera) instead of the ES file */
    bool no_audio;                       /* TS without audio (PMT with video only): SR below 100 kS */
    bool lowrate;                        /* TS below 150 kbit/s: PAT/PMT every 0.5 s and PCR every 100 ms */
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
    uint32_t late;                       /* PES started after their decode time */
    uint8_t abuf[PDX_MUX_ABUF];          /* several consecutive AAC frames in a single PES (less padding) */
    uint32_t stats_null, stats_video, stats_audio;
} pdx_mux_t;

/* opens the mapped ES file (audio from the file, unless removed with no_audio after opening; video from the file or, with vqueue,
 * from the queue); NULL if successful */
const char *pdx_mux_init(pdx_mux_t *m, const uint8_t *es_file, double rate, const char *service, const char *provider,
                         bool vqueue);
uint64_t pdx_mux_now_90k(const pdx_mux_t *m);           /* multiplexer time (packets emitted) */
bool pdx_mux_vq_space(const pdx_mux_t *m);              /* there is room for a frame in the queue */
pdx_vq_entry_t *pdx_mux_vq_slot(pdx_mux_t *m);          /* free slot: the caller fills buf, len, pts */
void pdx_mux_vq_commit(pdx_mux_t *m);                   /* queues the frame of the free slot */
void pdx_mux_next(pdx_mux_t *m, uint8_t pkt[188]);      /* next 188-byte packet */
void pdx_mux_before_reboot(void);                       /* the stream time continues after the restart (RTC) */
/* bit/s that the multiplexer will really use for the ES file (whole packets of video and grouped audio, PAT/PMT, PCR,
 * SDT) at a TS of rate bit/s: it must stay below the rate, otherwise the video arrives after its PTS */
double pdx_mux_need_bps(const uint8_t *es_file, bool with_video, bool with_audio, double rate);

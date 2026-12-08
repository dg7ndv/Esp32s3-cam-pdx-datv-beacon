/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control T1: from the audio of the TS received from the Parrot to channel CH00-CH20.
 * PAT/PMT -> audio PID (AAC ADTS 0x0F, MPEG audio 0x03/0x04) -> intact PES -> esp_audio_codec -> PCM ->
 * decimator and recognizer of subtone_det.c on the longest continuous audio segment. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "subtone_det.h"

typedef struct {
    uint16_t pmt_pid, audio_pid;
    uint8_t stream_type;                /* 0 = no audio in the TS */
    const char *codec;                  /* "AAC", "MPEG", "LATM (unsupported)", "-" */
    uint32_t pes_ok, pes_lost;          /* audio PES decoded / discarded (lost or bad packets) */
    uint32_t frames_ok, frames_bad;     /* audio frames decoded / rejected by the decoder */
    uint32_t segments;                  /* continuous audio segments */
    uint32_t fs, channels, bitrate;
    float best_s, total_s;              /* audio of the analyzed segment / of all segments */
    uint32_t ms;                        /* time of the whole analysis */
    st_result_t res;                    /* recognizer result on the longest segment */
    const char *error;                  /* NULL if the analysis reached the recognizer */
} tele_report_t;

/* ts: np packets of 188 bytes; ok: CRC result of each (0 = bad), may be NULL */
bool tele_from_ts(const uint8_t *ts, const uint8_t *ok, uint32_t np, tele_report_t *rep);
/* one readable line with the result (for the serial port and the log) */
void tele_report_line(const tele_report_t *r, char *out, unsigned n);

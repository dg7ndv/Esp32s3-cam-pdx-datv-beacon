/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Automatic QSO between beacons in synchronized slots (30/11/2026), sequence like FT8. The message travels in the name
 * of the SDT provider (the Parrot receiver reads it without decoding the video), the sender is the service name
 * (QRZ):
 *     QSO CQ <loc>            general call
 *     QSO <dx> <rpt> <loc>    reply to the CQ with the report (MER in dB, e.g. +12)
 *     QSO <dx> R<rpt>         report received, mine for you
 *     QSO <dx> RR73           everything received: valid QSO
 *     QSO <dx> 73             final greetings
 * Each step is repeated at most N times if the expected reply does not arrive from the other side, then it is abandoned.
 * State in RTC_NOINIT (the beacon reboots between TX and RX), log of the last 16 QSOs in NVS (key "qsolog"). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { QM_NONE, QM_CQ, QM_RPT, QM_R, QM_RR73, QM_73 };

typedef struct {
    int type;                         /* QM_* */
    char to[16];                      /* recipient (empty for CQ) */
    int rpt;                          /* report (QM_RPT, QM_R) */
    char loc[7];                      /* locator (QM_CQ, QM_RPT) */
} qso_msg_t;

/* SDT provider text -> message; false if it is not a QSO message */
bool qso_parse(const char *provider, qso_msg_t *m);
/* message -> text for the SDT provider (at most 39 characters) */
void qso_format(const qso_msg_t *m, char *out, unsigned n);

void qso_boot(void);                  /* at boot: state carried over by the reboot (otherwise idle) */
void qso_before_reboot(void);
void qso_reset(void);                 /* idle, no correspondent */

/* TX slot: message to transmit (false = no QSO in progress: the normal beacon is transmitted, or nothing if
 * Parrot Mute). my_call/my_loc of the beacon, cq/cq_every from the configuration */
bool qso_tx(const char *my_loc, bool cq, unsigned cq_every, qso_msg_t *out);
/* RX slot finished: from = QRZ read (NULL if no signal decoded), provider = SDT provider, mer = measured
 * MER (dB). max_tries from the configuration. Returns true if something changed that is worth saying in the log. */
void qso_rx(const char *my_call, const char *from, const char *provider, float mer, unsigned max_tries);
/* status line ("QSO with IK7XXX: sending R+12 (attempt 2/4)" or "idle") */
void qso_state_text(char *out, unsigned n);
const char *qso_dx(void);             /* current correspondent ("" if none) */

/* log */
typedef struct {
    uint32_t unix_s;
    char call[12];
    char loc[7];
    int8_t sent, rcvd;                /* reports sent and received */
} qso_log_t;
#define QSO_LOG_N 16
int qso_log_json(char *b, unsigned n);  /* [{"t":..,"call":"..","loc":"..","s":..,"r":..},...] from the most recent */
void qso_log_print(void);
bool qso_log_clear(void);

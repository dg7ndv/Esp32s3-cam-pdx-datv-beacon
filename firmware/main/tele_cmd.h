/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Remote control T2b: from the channel recognized in the QSO audio to the reply and the execution of the command.
 * Sequence: QSO decoding (Parrot) -> tele_decide() -> reboot -> reply with the texts of tele_reply_texts()
 * -> when the reply is complete tele_execute() -> next step (cycle, listen, BEACON OFF, reboot).
 * The state across software reboots is kept in RTC (decision, last tones, time since power-on); configuration changes
 * are saved in NVS (beacon and remote control) so they survive a power failure. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "beacon_cfg.h"
#include "tele_audio.h"
#include "tele_cfg.h"

/* result of the decision */
enum {
    TV_NONE,            /* no channel in the tones: normal QSO */
    TV_TELE_OFF,        /* channel recognized but remote control off */
    TV_UNASSIGNED,      /* channel without a function */
    TV_UNAUTH,          /* callsign not authorized */
    TV_PIN,             /* PIN required and missing in the SDT provider */
    TV_QSY_NOT_ARMED,   /* QSY F1-F6 outside the listening window that follows the QSY menu */
    TV_QSY_UNSET,       /* frequency F1-F6 not set */
    TV_OK               /* valid command: reply first, then execute */
};

/* step after the reply */
enum { TN_CYCLE, TN_LISTEN30, TN_LISTEN_QSY, TN_OFF, TN_RESTART, TN_WIFI };
#define TN_NAMES {"cycle", "listen 30 s", "listen QSY", "BEACON OFF", "reboot", "WIFI SETUP"}

#define TELE_PAGE_LINES 10
typedef struct {
    char cmd1[41], cmd2[41];                  /* command lines in the normal reply ("" = none) */
    char page[TELE_PAGE_LINES][41];           /* paged test card (HELP, QSY, STATUS, TEST); '!' = highlighted line */
    int page_n;                               /* 0 = normal reply with the QRK */
} tele_texts_t;

/* at boot: clears the RTC state if it is not a software reboot or if it is invalid */
void tele_rt_boot(bool sw_reset);
/* before every software reboot: accumulates the elapsed time */
void tele_rt_before_reboot(void);
uint32_t tele_now_s(void);                    /* seconds since power-on (adding up the software reboots) */

/* after decoding a QSO: channel, callsign, authorization; qsy_window = listening window that follows a QSY menu */
void tele_decide(const char *call, const char *provider, const tele_report_t *tr, bool qsy_window);
int tele_verdict(void);                       /* TV_* of the last decision (TV_NONE if none) */
bool tele_pending(void);                      /* there is a decision to show/execute */
void tele_clear(void);
/* reply texts: computed on copies (nothing changes until it is executed) */
void tele_reply_texts(const pdx_cfg_t *cfg, const char *service, const char *qrk, tele_texts_t *t);
/* executes the command (persist = save to NVS; false for tests) and clears the decision; returns TN_* */
int tele_execute(pdx_cfg_t *cfg, bool persist);
/* automatic return to the base frequency after ret_h hours without commands; true if the frequency changed */
bool tele_check_return(pdx_cfg_t *cfg, bool persist);
/* one line for the serial port */
void tele_decision_line(char *out, unsigned n);

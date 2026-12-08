/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Web configuration interface: Wi-Fi access point "<CALL>-BEACON" and page on http://192.168.4.1.
 * Active only when the TX is stopped: during the TX the Wi-Fi radio acts as the DATV modulator. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "beacon_cfg.h"

void pdx_web_init(pdx_cfg_t *cfg, const char *fw_version);
bool pdx_web_start(void);                  /* access point + server (does nothing if already active) */
void pdx_web_stop(void);                   /* switches off server and access point and puts the Wi-Fi back in the modulator state */
bool pdx_web_running(void);
bool pdx_web_sta(void);                    /* true = server on the fixed network (Wi-Fi client) */
const char *pdx_web_ip(void);              /* address of the page */
int64_t pdx_web_last_access_us(void);      /* esp_timer of the last request to the page (0 = never) */
/* status as JSON added to /api/status as x.run (Parrot Mute, slots, QSO), set by main.c */
extern const char *(*pdx_web_extra_status)(void);

void pdx_web_set_mode(const char *mode);   /* status text shown in the page */

bool pdx_web_take_start_request(void);     /* true once after "START BEACON" from the page */
bool pdx_web_seen_client(void);
int pdx_web_clients(void);                 /* phones currently connected to the access point (0 if off) */
//            /* true if the page has been opened since the last server start */
/* true if the access point has been on since startup: after AP mode DVB-S2 was no longer locked (29/10),
 * so before a TX the board must be restarted (main.c, reboot_and_run) */
bool pdx_web_radio_dirty(void);
void pdx_web_mark_radio_dirty(void);   /* reception (Parrot) has changed the PHY: the next TX restarts */

/* last QSO of the Parrot in JSON ("null" if none), from main.c */
const char *pdx_parrot_json(void);

/* access to the configuration shared with the web server */
void pdx_cfg_lock(void);
void pdx_cfg_unlock(void);

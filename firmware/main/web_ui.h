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
bool pdx_web_sta(void);                    /* true = server sulla rete fissa (Wi-Fi cliente) */
const char *pdx_web_ip(void);              /* indirizzo della pagina */
int64_t pdx_web_last_access_us(void);      /* esp_timer dell'ultima richiesta alla pagina (0 = mai) */
/* stato in JSON aggiunto a /api/status come x.run (Parrot Muto, slot, QSO), impostato da main.c */
extern const char *(*pdx_web_extra_status)(void);

void pdx_web_set_mode(const char *mode);   /* status text shown in the page */

bool pdx_web_take_start_request(void);     /* true una volta dopo "AVVIA BEACON" dalla pagina */
bool pdx_web_seen_client(void);
int pdx_web_clients(void);                 /* telefoni collegati ora all'access point (0 se spento) */
//            /* true se la pagina è stata aperta dall'ultimo avvio del server */
/* true se l'access point è stato acceso dall'avvio: dopo il modo AP il DVB-S2 non è più stato agganciato (29/10),
 * quindi prima di una TX la scheda va riavviata (main.c, reboot_and_run) */
bool pdx_web_radio_dirty(void);
void pdx_web_mark_radio_dirty(void);   /* reception (Parrot) has changed the PHY: the next TX restarts */

/* last QSO of the Parrot in JSON ("null" if none), from main.c */
const char *pdx_parrot_json(void);

/* access to the configuration shared with the web server */
void pdx_cfg_lock(void);
void pdx_cfg_unlock(void);

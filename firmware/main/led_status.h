/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * LED RGB della scheda (WS2812 su GPIO48, schema Freenove / diymore ESP32-S3-CAM): semaforo dello stato, per tutte le
 * funzioni del beacon (richiesta dell'utente del 04/11, al posto del colore "di calore"):
 *   RX        verde fisso al 50%
 *   attesa    giallo fisso al 30% (configurazione, pause del ciclo, decodifica)
 *   TX        rosso al 50% lampeggiante, da 1 Hz a PDX_LED_DB_MIN fino a 5 Hz a PDX_LED_DB_MAX
 *   conferma  giallo lampeggiante lento (Applica / Salva), attività: verde lampeggiante veloce (seriale, web)
 * Modi: normale, minimo (stessi colori alla luminosità più bassa visibile), spento.
 * Il lampeggio è un ciclo hardware dell'RMT: continua da solo mentre il core 0 ha gli interrupt disattivati.
 * XIAO ESP32S3: LED giallo a un colore su GPIO21 (acceso a livello basso), gli stati si distinguono dal ritmo:
 *   RX acceso fisso, attesa un lampo breve ogni 2 s, TX lampeggio da 1 a 5 Hz, QSO / attività ~8 Hz, conferma 1 Hz;
 *   minimo = lampi da 20 ms con lo stesso ritmo. */
#pragma once
#include <stdint.h>
#include "sdkconfig.h"

#if CONFIG_PDX_BOARD_XIAO_S3
#define PDX_LED_GPIO 21
#else
#define PDX_LED_GPIO 48
#endif
#define PDX_LED_DB_MIN (-40.0)       /* scala del livello del beacon (cursore della pagina web) */
#define PDX_LED_DB_MAX (-5.0)

enum { PDX_LED_NORMAL, PDX_LED_MIN, PDX_LED_OFF };   /* minimum / off: for battery power and panel */

void pdx_led_init(void);
void pdx_led_set_mode(int mode);                    /* immediately reapplies the last state */
void pdx_led_idle(void);                            /* steady yellow */
void pdx_led_rx(void);                              /* steady green */
void pdx_led_qso(void);                             /* fast green: callsign acquired by the Parrot, until the reply */
void pdx_led_tx(double level_db);                   /* blinking red */
void pdx_led_rgb(uint8_t r, uint8_t g, uint8_t b);  /* any steady colour */
/* short notices, only when idle (never during TX or RX), then back to the base state:
 * confirmation = slow blinking yellow for 3 s (parameters applied / saved)
 * activity = fast blinking green for 0.4 s (command from the serial port or web request) */
void pdx_led_confirm(void);
void pdx_led_activity(void);

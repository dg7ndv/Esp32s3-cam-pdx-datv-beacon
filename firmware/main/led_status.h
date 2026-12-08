/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * RGB LED of the board (WS2812 on GPIO48, Freenove / diymore ESP32-S3-CAM layout): status traffic light, for all the
 * beacon functions (user request of 04/11, instead of the "heat" colour):
 *   RX        steady green at 50%
 *   wait      steady yellow at 30% (configuration, cycle pauses, decoding)
 *   TX        red at 50% blinking, from 1 Hz at PDX_LED_DB_MIN up to 5 Hz at PDX_LED_DB_MAX
 *   confirm   slow blinking yellow (Apply / Save), activity: fast blinking green (serial, web)
 * Modes: normal, minimum (same colours at the lowest visible brightness), off.
 * The blinking is a hardware loop of the RMT: it continues on its own while core 0 has interrupts disabled.
 * XIAO ESP32S3: single-colour yellow LED on GPIO21 (on at low level), the states are told apart by the rhythm:
 *   RX steady on, wait one short flash every 2 s, TX blinking from 1 to 5 Hz, QSO / activity ~8 Hz, confirm 1 Hz;
 *   minimum = 20 ms flashes with the same rhythm. */
#pragma once
#include <stdint.h>
#include "sdkconfig.h"

#if CONFIG_PDX_BOARD_XIAO_S3
#define PDX_LED_GPIO 21
#else
#define PDX_LED_GPIO 48
#endif
#define PDX_LED_DB_MIN (-40.0)       /* scale of the beacon level (web page slider) */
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

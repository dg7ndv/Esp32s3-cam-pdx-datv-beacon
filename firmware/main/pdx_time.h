/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * UTC time for the synchronized slots (30/11/2026): from the GPS (NEO-6M, NMEA RMC/GGA sentences at 9600 baud on a GPIO, UART1)
 * or from NTP with the Wi-Fi client. The beacon restarts at every TX <-> RX change: the time crosses the restart in
 * RTC_NOINIT, and the restart time is measured with the raw cycles of the RTC counter (which a software restart does not clear).
 * Accuracy: GPS about +-0.15 s (start of the NMEA burst), NTP a few tens of ms; between two synchronizations the
 * 40 MHz crystal counts (a few ppm). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* WEB = clock of the phone or PC that opened the dashboard (when GPS and NTP are missing) */
enum { PDX_TSRC_NONE, PDX_TSRC_GPS, PDX_TSRC_NTP, PDX_TSRC_CARRY, PDX_TSRC_WEB };

void pdx_time_init(void);                      /* at startup: time carried across the restart, if any */
int64_t pdx_time_us(void);                     /* UTC in microseconds since 1970, 0 = time unknown */
int pdx_time_src(void);                        /* PDX_TSRC_*: origin of the last synchronization */
const char *pdx_time_src_name(void);
int32_t pdx_time_age_s(void);                  /* seconds since the last true synchronization (GPS or NTP), -1 = never */
/* known time with the timer instant it refers to */
void pdx_time_set(int64_t unix_us, int64_t timer_us, int src);
void pdx_time_before_reboot(void);             /* to be called right before esp_restart */
/* "2026-11-30 21:04:05" (UTC) o "--" */
void pdx_time_fmt(char *out, unsigned n);

/* GPS on UART1 (receive only: GPS TX -> ESP pin); started once */
bool pdx_gps_start(int pin);
typedef struct {
    bool seen;                                 /* valid NMEA sentences received */
    bool fix;                                  /* RMC with status A */
    int sats;                                  /* satellites in use (GGA) */
    double lat, lon;
    char loc[7];                               /* 6-character Maidenhead locator ("" without position) */
    uint32_t sentences, bad;                   /* good sentences and sentences with bad checksum */
    int64_t last_us;                           /* timer of the last sentence */
} pdx_gps_t;
void pdx_gps_get(pdx_gps_t *g);
/* {"on":..,"seen":..,"fix":..,"sats":..,"loc":"..","lat":..,"lon":..,"n":..,"bad":..} */
int pdx_time_json(char *b, unsigned n);
/* 6-character Maidenhead locator from latitude and longitude */
void pdx_maidenhead(double lat, double lon, char out[7]);

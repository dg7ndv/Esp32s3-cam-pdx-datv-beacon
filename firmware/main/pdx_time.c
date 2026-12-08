/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * UTC time from GPS or NTP, across restarts: see pdx_time.h. */
#include "pdx_time.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_private/esp_clk.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/rtc.h"
#include "ext_cfg.h"

/* anchor: unix_us was base_unix when esp_timer was base_timer */
static volatile int64_t base_unix, base_timer;
static volatile int src = PDX_TSRC_NONE;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t synced_unix;                    /* unix time of the last true synchronization (GPS/NTP), 0 = never */

#define CARRY_MAGIC 0x54494D45u                /* "TIME" */
typedef struct {
    uint32_t magic;
    int64_t unix_us;                           /* time just before the restart */
    uint64_t rtc_cycles;                       /* raw RTC counter at the same instant */
    uint32_t period;                           /* period of the slow clock (calibration of that time) */
    int64_t synced_unix;
    int32_t src;
    uint32_t crc;
} carry_t;
RTC_NOINIT_ATTR static carry_t carry;

static uint32_t carry_crc(void) { return esp_rom_crc32_le(0, (const uint8_t *)&carry, offsetof(carry_t, crc)); }

void pdx_time_set(int64_t unix_us, int64_t timer_us, int s)
{
    taskENTER_CRITICAL(&mux);
    base_timer = timer_us;
    base_unix = unix_us;
    src = s;
    if (s == PDX_TSRC_GPS || s == PDX_TSRC_NTP || s == PDX_TSRC_WEB) synced_unix = unix_us;
    taskEXIT_CRITICAL(&mux);
}

int64_t pdx_time_us(void)
{
    taskENTER_CRITICAL(&mux);
    const int64_t u = base_unix, t = base_timer;
    const int s = src;
    taskEXIT_CRITICAL(&mux);
    if (s == PDX_TSRC_NONE) return 0;
    return u + (esp_timer_get_time() - t);
}

int pdx_time_src(void) { return src; }

const char *pdx_time_src_name(void)
{
    static const char *const N[] = {"-", "GPS", "NTP", "RTC", "WEB"};
    return N[src >= 0 && src <= 4 ? src : 0];
}

int32_t pdx_time_age_s(void)
{
    const int64_t now = pdx_time_us();
    if (!now || !synced_unix) return -1;
    return (int32_t)((now - synced_unix) / 1000000);
}

void pdx_time_before_reboot(void)
{
    const int64_t now = pdx_time_us();
    if (!now) { carry.magic = 0; return; }
    carry.unix_us = now;
    carry.rtc_cycles = rtc_time_get();
    carry.period = esp_clk_slowclk_cal_get();
    carry.synced_unix = synced_unix;
    carry.src = src;
    carry.magic = CARRY_MAGIC;
    carry.crc = carry_crc();
}

void pdx_time_init(void)
{
    const int64_t t = esp_timer_get_time();
    if (carry.magic != CARRY_MAGIC || carry.crc != carry_crc()) { carry.magic = 0; return; }
    carry.magic = 0;                                    /* only once */
    const uint64_t now_c = rtc_time_get();
    if (now_c <= carry.rtc_cycles) return;              /* counter cleared: power-on, not a restart */
    /* the restart lasts a few seconds: the earlier calibration is enough (1 % of 1 s = 10 ms) */
    const uint64_t gap_us = rtc_time_slowclk_to_us(now_c - carry.rtc_cycles, carry.period);
    if (gap_us > 600000000ull) return;                  /* over 10 minutes: not trusted */
    base_timer = t;
    base_unix = carry.unix_us + (int64_t)gap_us;
    synced_unix = carry.synced_unix;
    src = PDX_TSRC_CARRY;
    printf("TIME carried across the restart (%u ms), last synchronization %s %d s ago\n", (unsigned)(gap_us / 1000u),
           carry.src == PDX_TSRC_GPS ? "GPS" : carry.src == PDX_TSRC_NTP ? "NTP" : carry.src == PDX_TSRC_WEB ? "WEB" : "?",
           (int)((base_unix - synced_unix) / 1000000));
}

/* days since 1970-01-01 (H. Hinnant's algorithm) */
static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

static void civil_from_days(int64_t z, int *y, unsigned *m, unsigned *d)
{
    z += 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = (unsigned)(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    *y = (int)(yoe + era * 400) + (*m <= 2);
}

void pdx_time_fmt(char *out, unsigned n)
{
    const int64_t us = pdx_time_us();
    if (!us) { snprintf(out, n, "--"); return; }
    const int64_t s = us / 1000000;
    int y; unsigned mo, d;
    civil_from_days(s / 86400, &y, &mo, &d);
    const unsigned r = (unsigned)(s % 86400);
    snprintf(out, n, "%04d-%02u-%02u %02u:%02u:%02u", y, mo, d, r / 3600, r / 60 % 60, r % 60);
}

void pdx_maidenhead(double lat, double lon, char out[7])
{
    double x = lon + 180.0, y = lat + 90.0;
    if (x < 0 || x >= 360 || y < 0 || y >= 180) { out[0] = 0; return; }
    out[0] = (char)('A' + (int)(x / 20)); out[1] = (char)('A' + (int)(y / 10));
    x = fmod(x, 20); y = fmod(y, 10);
    out[2] = (char)('0' + (int)(x / 2)); out[3] = (char)('0' + (int)y);
    x = fmod(x, 2); y = fmod(y, 1);
    out[4] = (char)('A' + (int)(x * 12)); out[5] = (char)('A' + (int)(y * 24));
    out[6] = 0;
}

/* ------------------------------------------------------------------------------------------------ GPS */

static pdx_gps_t gps;
static bool gps_started;
#define GPS_UART UART_NUM_1

static int hex1(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

/* field n (0 = sentence name) of a sentence without "$" and without checksum */
static const char *field(const char *s, int n, char *out, size_t on)
{
    for (int i = 0; i < n && s; i++) { s = strchr(s, ','); if (s) s++; }
    if (!s) { out[0] = 0; return NULL; }
    size_t k = 0;
    while (s[k] && s[k] != ',' && k + 1 < on) { out[k] = s[k]; k++; }
    out[k] = 0;
    return out;
}

static double nmea_deg(const char *v, const char *hemi, int deg_digits)
{
    if (strlen(v) < (size_t)deg_digits + 2) return NAN;
    char d[4] = {0};
    memcpy(d, v, (size_t)deg_digits);
    double x = atof(d) + atof(v + deg_digits) / 60.0;
    if (hemi[0] == 'S' || hemi[0] == 'W') x = -x;
    return x;
}

/* a complete sentence ("GPRMC,...*hh"); t_burst = timer at the start of the burst of this second */
static void sentence(char *s, int64_t t_burst)
{
    char *star = strrchr(s, '*');
    if (!star || hex1(star[1]) < 0 || hex1(star[2]) < 0) { gps.bad++; return; }
    uint8_t ck = 0;
    for (char *p = s; p < star; p++) ck ^= (uint8_t)*p;
    if (ck != (uint8_t)(hex1(star[1]) * 16 + hex1(star[2]))) { gps.bad++; return; }
    *star = 0;
    gps.sentences++;
    gps.seen = true;
    gps.last_us = esp_timer_get_time();
    char f[16], f2[4];
    if (strlen(s) < 5) return;
    if (!strncmp(s + 2, "GGA", 3)) {
        if (field(s, 7, f, sizeof(f))) gps.sats = atoi(f);
        return;
    }
    if (strncmp(s + 2, "RMC", 3)) return;
    char tm[12], st[4], dt[8];
    field(s, 1, tm, sizeof(tm));
    field(s, 2, st, sizeof(st));
    field(s, 9, dt, sizeof(dt));
    gps.fix = st[0] == 'A';
    if (gps.fix) {
        char la[16], lo[16];
        field(s, 3, la, sizeof(la)); field(s, 4, f2, sizeof(f2));
        gps.lat = nmea_deg(la, f2, 2);
        field(s, 5, lo, sizeof(lo)); field(s, 6, f2, sizeof(f2));
        gps.lon = nmea_deg(lo, f2, 3);
        if (!isnan(gps.lat) && !isnan(gps.lon)) pdx_maidenhead(gps.lat, gps.lon, gps.loc);
    }
    if (!gps.fix || strlen(tm) < 6 || strlen(dt) != 6) return;
    const int hh = (tm[0] - '0') * 10 + tm[1] - '0', mi = (tm[2] - '0') * 10 + tm[3] - '0',
              ss = (tm[4] - '0') * 10 + tm[5] - '0';
    const int dd = (dt[0] - '0') * 10 + dt[1] - '0', mo = (dt[2] - '0') * 10 + dt[3] - '0',
              yy = (dt[4] - '0') * 10 + dt[5] - '0';
    if (hh > 23 || mi > 59 || ss > 60 || dd < 1 || dd > 31 || mo < 1 || mo > 12 || yy < 25) return;
    /* the RMC time is that of the start of the second, i.e. (about) the start of the burst */
    const int64_t unix_s = days_from_civil(2000 + yy, (unsigned)mo, (unsigned)dd) * 86400 + hh * 3600 + mi * 60 + ss;
    pdx_time_set(unix_s * 1000000, t_burst, PDX_TSRC_GPS);
}

static void gps_task(void *arg)
{
    (void)arg;
    static char line[100];
    size_t used = 0;
    uint8_t buf[64];
    int64_t last_rx = 0, t_burst = 0;
    for (;;) {
        const int n = uart_read_bytes(GPS_UART, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n <= 0) continue;
        const int64_t now = esp_timer_get_time();
        /* new burst after a silence of 300 ms: the start is now minus the bytes already arrived (1.04 ms each at 9600) */
        if (now - last_rx > 300000) t_burst = now - (int64_t)n * 1042;
        last_rx = now;
        for (int i = 0; i < n; i++) {
            const char c = (char)buf[i];
            if (c == '$') { used = 0; continue; }
            if (c == '\r' || c == '\n') {
                if (used) { line[used] = 0; sentence(line, t_burst); used = 0; }
                continue;
            }
            if (used < sizeof(line) - 1) line[used++] = c; else used = 0;
        }
    }
}

bool pdx_gps_start(int pin)
{
    if (gps_started) return true;
    const uart_config_t uc = {.baud_rate = 9600, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                              .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                              .source_clk = UART_SCLK_DEFAULT};
    /* driver installed by core 0: during TX and listening its interrupts stay masked like the others (no
     * disturbance to the modulation); sentences lost at those moments are picked up later */
    if (uart_driver_install(GPS_UART, 1024, 0, 0, NULL, 0) != ESP_OK) return false;
    if (uart_param_config(GPS_UART, &uc) != ESP_OK ||
        uart_set_pin(GPS_UART, UART_PIN_NO_CHANGE, pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(GPS_UART);
        return false;
    }
    uart_set_rx_full_threshold(GPS_UART, 4);          /* start of the burst seen within a few ms */
    uart_set_rx_timeout(GPS_UART, 2);
    gpio_pullup_en(pin);                               /* GPS disconnected: input held at rest */
    if (xTaskCreatePinnedToCore(gps_task, "gps", 3072, NULL, 3, NULL, 0) != pdPASS) return false;
    gps_started = true;
    printf("GPS listening on GPIO%d (NMEA 9600 baud)\n", pin);
    return true;
}

void pdx_gps_get(pdx_gps_t *g) { *g = gps; }

int pdx_time_json(char *b, unsigned n)
{
    char t[24];
    pdx_time_fmt(t, sizeof(t));
    const bool live = gps.seen && esp_timer_get_time() - gps.last_us < 5000000;
    return snprintf(b, n,
                    "{\"utc\":\"%s\",\"src\":\"%s\",\"age\":%d,\"gps\":{\"on\":%d,\"seen\":%d,\"fix\":%d,\"sats\":%d,"
                    "\"loc\":\"%s\",\"lat\":%.5f,\"lon\":%.5f,\"n\":%u,\"bad\":%u}}",
                    t, pdx_time_src_name(), (int)pdx_time_age_s(), gps_started ? 1 : 0, live ? 1 : 0,
                    live && gps.fix ? 1 : 0, gps.sats, gps.fix ? gps.loc : "", isnan(gps.lat) ? 0.0 : gps.lat,
                    isnan(gps.lon) ? 0.0 : gps.lon, (unsigned)gps.sentences, (unsigned)gps.bad);
}

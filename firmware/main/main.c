/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * v1.0.0: I/Q modulator of the ESP32-S3 (CW, tone, QPSK RRC, DVB-S2 symbols from flash) autonomous beacon with configuration in NVS and
 * web interface.
 * v1.1.0: symbol rate 125/250/333/500/1000 kS (1000 kS test card only), QTH locator, level slider (-40..-5 dB),
 * temperature in the log at the end of a segment.
 *
 * Commands on UART0 (TTL port, 115200; XIAO ESP32S3: native USB), one per line:
 *   INFO
 *   (<lev> = level in theoretical dB, 0 = maximum, e.g. -7.6dB; or amplitude 1..480)
 *   CW   <MHz> <lev> <seconds>              carrier on the LO
 *   TONE <MHz> <offset_kHz> <lev> <seconds> [fs_kHz]  tone at LO + offset (the residual LO and the image are visible too);
 *        sampling 1000/2000/4000 kHz (default 2000); at the end of the TX the delays of the DAC writes
 *   TONE ... <fs_kHz> <mode>   diagnosis: mode bit 0 = TX switched on again every second, bit 1 = without delay measurement
 *   QPSK <MHz> <SR_kS> <lev> <seconds> [dcI dcQ]  random symbols (PRBS), RRC roll-off 0.35, optional DC correction
 *   SYMINFO                                  describes the symbol file in the "symbols" partition
 *   PLAY <MHz> <lev> <seconds> [dcI dcQ]     transmits the symbols of the partition in a loop (SR from the file)
 *   CAMBENCH <w> <h> <frames> <kbps> <fps>  camera + software H.264 test on core 1 (no RF)
 *   SDINFO                                     microSD: card, free space, test card .bin files in /beacon (read only)
 *   SDFORMAT CONFERMO                          microSD formatted FAT32 (ERASES EVERYTHING) and /beacon folder
 *   (30/11) EXT | TIME | SLOTINFO | QSOLOG [CLEAR] | QSOTEST <from> <MER> <provider...> | QSOTX | QSORESET
 *        microSD playlist (SET sdlist a.bin|b.bin, SET monosrc SD), Wi-Fi client (SET wsta on, wssid, wspass),
 *        Mute Parrot (SET mute on, muten, muteh, mutetol), GPS (SET gps on, gpspin, gpsloc), slots (SET slot on,
 *        slots 30|60|120, slotpar even|odd), automatic QSO (SET qso on, qsomode answer|cq, qsoevery, qsotries)
 *   ESPLAY <MHz> <lev> <s> [fec] [<SR>k] [short] [nopilots] [cam|pip|img|live|user]  TS generated on the ESP: standard test card,
 *        camera, camera in PiP, custom image, custom video
 *   TSDUMP | CAMDUMP | PIPDUMP | IMGDUMP <packets>   TS in hexadecimal without RF (tools/ts_capture.py)
 *   MEDIA | MEDIAERASE VIDEO|IMAGE | MEDIAW VIDEO|IMAGE <bytes> <crc32>   test cards in flash (tools/upload_media.py)
 *   TELEEXEC          test: executes in RAM (without saving) the command decided by the last PARROTDEC [QSY]
 *   TELEOFF           BEACON OFF from the remote control: listening only, reply to valid commands only
 *   TELE | TELESAFE   remote control (SET tele ON|OFF, tret <h>, tpin <PIN|->, tch<0..20> <function>, tcall<0..9> <CALL|->,
 *                     tqsy<1..6> <MHz|0>; SAVE saves these too; TELESAFE = applied configuration stored as "safe")
 *   CONFIG | SET <key> <value> | SAVE | DEFAULTS   beacon configuration (keys: auto freq fec level amp dci dcq
 *        mono monosrc cam cammode pipbg ovl pause wait call loc appass lo xvtr led telem); SAVE writes it to NVS
 *        loc = QTH locator Maidenhead (JN80 or JN80PS, - to remove it), in the overlay next to the frequency
 *        led NORMAL|MIN|OFF = status LED normal, at minimum or off (battery power)
 *        telem ON|OFF = line with chip temperature, power-on time and cycle in the live modes
 *        lo = local oscillator of an external mixer (MHz, 0 = none), xvtr SUM|DIFF: the board always transmits on the IF
 *        (2300..2450 MHz); overlay, SDT and web page show the final frequency
 *   BEACON                                   beacon cycle with the current configuration, until stop
 *   WIFI ON|OFF                              configuration access point "<CALL>-BEACON", page http://192.168.4.1
 *        (on when TX is stopped, off during every TX: the Wi-Fi radio acts as the modulator)
 * At power-on, if AUTO = ON, the beacon starts by itself after the set delay (a key or BOOT cancels it).
 * Any received character or the BOOT button stops the TX. Allowed frequencies 2300..2450 MHz; the test commands
 * transmit for 300 s at most.
 */
#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_chip_info.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_reg.h"
#include "rf_s3.h"
#include "sym_player.h"
#include "cam_bench.h"
#include "sd_store.h"
#include "ext_cfg.h"
#include "pdx_time.h"
#include "qso_auto.h"
#include "esp_private/esp_clk.h"
#include "beacon_cfg.h"
#include "web_ui.h"
#include "live_tx.h"
#include "dvbs2_enc.h"
#include "ts_mux.h"
#include "cam_live.h"
#include "media_store.h"
#include "led_status.h"
#include "chip_temp.h"
#include "rx_s3.h"
#include "s2rx.h"
#include "parrot_pip.h"
#include "tele_audio.h"
#include "tele_cfg.h"
#include "tele_cmd.h"
#include "console.h"
#include "station_seq.h"
#include "xtal_cal.h"
#include "overlay.h"
#include "esp_rom_crc.h"
#include "esp32s3/rom/cache.h"
#include <ctype.h>

int pdx_s2_selftest(void);                  /* s2_test.c */

#define FW_VERSION "v1.3.0"
#define TX_MAX_S   300u

#define BOOT_GPIO 0                 /* BOOT button of the board: pressed = low level */

static pdx_cfg_t cfg;

/* TX with a "clean" radio: if the access point has been on since the start, configuration and command are put into the RTC
 * RAM (it survives the software reset), the board restarts and the command is executed before the Wi-Fi is switched on */
#define RTC_PENDING_MAGIC 0x50445831u
typedef struct {
    uint32_t magic;
    pdx_cfg_t cfg;
    char cmd[128];
    uint32_t crc;
} rtc_pending_t;
RTC_NOINIT_ATTR static rtc_pending_t rtc_pending;
/* Parrot P1b: last decimated capture (int8 I/Q) in PSRAM */
#define RX_BUF_BYTES (3920u * 1024u)                  /* 2.1 s at 1 Msps: the rest of the PSRAM is needed by the receiver */
static uint8_t *rx_buf;
static uint32_t rx_len, rx_fs, rx_lo;
static bool rx_board = true;                    /* the capture in memory comes from the decimator of the board */
/* Parrot: last QSO received, kept in RTC for the reply after the restart (clean radio for the TX) */
#define PARROT_MAGIC 0x50415254u
typedef struct {
    uint32_t magic;
    char call[16], fec[6];
    float mer, d, foff_hz;
    uint32_t sr;
    uint32_t n;                      /* QSOs received since power-on (the RTC memory survives software restarts) */
    float rf_dbfs;                   /* average power of the capture in dBFS (fixed RX gain, not calibrated in dBm) */
    uint8_t shortf;                  /* short frames received: the reply uses them too */
    uint32_t crc;
} parrot_state_t;
static bool beacon_pause(const pdx_cfg_t *c, uint32_t s);
RTC_NOINIT_ATTR static parrot_state_t parrot;
static uint32_t parrot_crc(void) { return esp_rom_crc32_le(0, (const uint8_t *)&parrot, offsetof(parrot_state_t, crc)); }
static bool parrot_valid(void) { return parrot.magic == PARROT_MAGIC && parrot.crc == parrot_crc(); }
static char parrot_l1[24], parrot_l2[32], parrot_l3[32], parrot_l4[24], parrot_prov[40];
static void parrot_texts(void)
{
    /* short lines (16:9, 06/11): on the right of the strip is the box of the received signal */
    snprintf(parrot_l1, sizeof(parrot_l1), "QSO %s", parrot.call);
    snprintf(parrot_l2, sizeof(parrot_l2), "MER %.1fdB  D%.1f", (double)parrot.mer, (double)parrot.d);
    snprintf(parrot_l3, sizeof(parrot_l3), "RF %.0fdBFS %ukS %s", (double)parrot.rf_dbfs,
             (unsigned)((parrot.sr + 500u) / 1000u), parrot.fec);
    snprintf(parrot_l4, sizeof(parrot_l4), "%+.1f kHz", (double)parrot.foff_hz / 1000.0);
    snprintf(parrot_prov, sizeof(parrot_prov), "QRK %s %.1fdB D%.1f", parrot.call, (double)parrot.mer, (double)parrot.d);
}

/* environment of the DVB-S2 receiver (s2rx.c) */
#define RXDEC_TS_MAX 2000u
static void *rxdec_alloc(size_t n) { return heap_caps_malloc(n, MALLOC_CAP_SPIRAM); }
static void rxdec_free(void *p) { heap_caps_free(p); }
static void rxdec_log(const char *s) { printf("RXDEC %s\n", s); fflush(stdout); }
static uint32_t rxdec_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }static const char *current_line = "";      /* line of the command being executed, before it is split into words */

static uint32_t pending_crc(const rtc_pending_t *p)
{
    return esp_rom_crc32_le(0, (const uint8_t *)p, offsetof(rtc_pending_t, crc));
}

static void reboot_and_run(const char *cmd)
{
    pdx_cfg_lock();
    rtc_pending.cfg = cfg;
    pdx_cfg_unlock();
    snprintf(rtc_pending.cmd, sizeof(rtc_pending.cmd), "%s", cmd);
    rtc_pending.magic = RTC_PENDING_MAGIC;
    rtc_pending.crc = pending_crc(&rtc_pending);
    tele_rt_before_reboot();
    pdx_time_before_reboot();                     /* the slot time survives the restart */
    pdx_mux_before_reboot();                      /* the stream time too: PCR always moves forward */
    qso_before_reboot();
    printf("RESTART for TX with a clean radio (access point or reception used): then \"%s\"\n", cmd);
    fflush(stdout);
    con_wait_tx(pdMS_TO_TICKS(200));
    /* the uninitialized PSRAM (QSO box) must be written out of the cache before the restart: without this, at the reply the
     * box was invalid (RF of 06/11) */
    Cache_WriteBack_All();
    esp_restart();
}

/* command pending after the restart: false if there is none */
static bool take_pending(char *cmd, size_t n)
{
    const bool ok = esp_reset_reason() == ESP_RST_SW && rtc_pending.magic == RTC_PENDING_MAGIC &&
                    rtc_pending.crc == pending_crc(&rtc_pending);
    rtc_pending.magic = 0;
    if (!ok) return false;
    cfg = rtc_pending.cfg;
    snprintf(cmd, n, "%s", rtc_pending.cmd);
    return true;
}

/* during the TX the core 0 interrupts are masked and the byte stays in the hardware FIFO; outside the TX the driver
 * moves it at once into its buffer: both must be checked */
static bool con_has_byte(void)
{
    return con_buffered() > 0 || con_rx_pending_hw();
}

/* after a stop: the character that stopped the TX (and whatever arrives right after it) must not end up in the next command */
static void discard_input(void)
{
    vTaskDelay(pdMS_TO_TICKS(200));
    con_flush_input();
}

/* stop during the TX: registers only (serial port FIFO, BOOT pin), few cycles and no memory access. With the core 0
 * interrupts masked the character stays in the hardware FIFO. */
static IRAM_ATTR bool tx_stop_hw(void)
{
    return con_rx_pending_hw() || !(REG_READ(GPIO_IN_REG) & BIT(BOOT_GPIO));
}

/* stop outside the TX (waits, pauses): a character on the serial port or the BOOT button */
static bool stop_requested(void)
{
    return con_has_byte() || gpio_get_level(BOOT_GPIO) == 0;
}

/* end of a TX (or of the cycle): the radio is in the state of the modulator and the access point switched on right after it does not receive
 * well (06/11: the phone sees the network but "wrong password"). It restarts and starts again in configuration with a clean
 * radio, without automatic start. */
static void config_after_tx(void)
{
    while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));   /* BOOT released before the restart */
    pdx_led_idle();
    reboot_and_run("CONFIGMODE");
}

static void run_beacon(void)
{
    pdx_cfg_lock();
    tele_check_return(&cfg, true);                 /* QSY expired: back to the base (saved) frequency */
    const bool off = pdx_tele.off;
    pdx_cfg_unlock();
    if (off) reboot_and_run("TELEOFF");             /* BEACON OFF from the remote control: no cycle, listening only */
    pdx_cfg_lock();
    const bool slots = pdx_ext.slot_on, mute = pdx_ext.mute_on;
    pdx_cfg_unlock();
    if (slots) reboot_and_run("SLOTRUN");           /* 30/11: synchronized slots (timed TX/RX, automatic QSO) */
    if (mute) reboot_and_run("MUTE");               /* 30/11: Mute Parrot, listening and reply only */
    if (pdx_web_radio_dirty()) reboot_and_run("BEACON");
    pdx_cfg_lock();
    const pdx_cfg_t snap = cfg;                    /* the web server must not change the values during the cycle */
    pdx_cfg_unlock();
    pdx_web_set_mode("beacon in TX");
    pdx_web_stop();
    if (!strcmp(snap.callsign, "NOCALL")) printf("WARNING callsign not set (NOCALL)\n");
    printf("BEACON start (a key or BOOT to stop)\n");
    fflush(stdout);
    con_wait_tx(pdMS_TO_TICKS(100));
    con_flush_input();
    const uint32_t n = pdx_beacon_run(&snap, tx_stop_hw, beacon_pause);
    while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));   /* waits for BOOT to be released */
    discard_input();
    printf("BEACON stopped after %u complete cycles: configuration mode\n", (unsigned)n);
    config_after_tx();
}

static bool parse_mhz(const char *s, uint32_t *khz)
{
    char *e;
    double f = pdx_strtod_dec(s, &e);
    if (e == s || *e) return false;
    *khz = (uint32_t)(f * 1000.0 + 0.5);
    return *khz >= PDX_RF_FMIN_KHZ && *khz <= PDX_RF_FMAX_KHZ;
}

/* common part of every TX: frequency, amplitude and duration already read; returns false if the values are not acceptable */
static bool tx_common(const char *f_arg, int amp, uint32_t secs, uint32_t *fkhz)
{
    if (!parse_mhz(f_arg, fkhz)) { printf("ERR frequency outside 2300..2450 MHz\n"); return false; }
    if (amp < 1 || amp > PDX_RF_AMP_MAX) {
        printf("ERR level: dB from -40 to 0 (e.g. -7.6dB) or amplitude 1..%d\n", PDX_RF_AMP_MAX);
        return false;
    }
    if (secs < 1 || secs > TX_MAX_S) { printf("ERR seconds 1..%u\n", (unsigned)TX_MAX_S); return false; }
    if (pdx_web_radio_dirty()) reboot_and_run(current_line);
    pdx_web_set_mode("test TX");
    pdx_web_stop();                                 /* the radio is needed by the modulator */
    if (!pdx_rf_tune(*fkhz)) { printf("ERR tuning\n"); return false; }
    bool inv;
    const uint64_t fin = pdx_cfg_final_khz(&cfg, *fkhz, &inv);
    pdx_rf_set_invert(inv);
    pdx_led_tx(pdx_amp_to_level(amp));
    if (cfg.lo_khz)
        printf("TRANSVERTER LO %.3f MHz: final frequency %.3f MHz%s\n", cfg.lo_khz / 1000.0, fin / 1000.0,
               inv ? " (spectrum inverted by the mixer: compensated)" : "");
    printf("LEVEL %.1f dB theoretical (amplitude %d/%d)\n", pdx_amp_to_level(amp), amp, PDX_RF_AMP_MAX);
    return true;
}

/* CW: one line per second with the chip temperature, to measure the crystal drift (xtal_cal) */
static void cw_tick(uint32_t ms)
{
    printf("CWT %u s %.1f C xtal %+.3f ppm corr %+d Hz\n", (unsigned)(ms / 1000u), (double)pdx_xtal_temp(),
           (double)pdx_xtal_ppm(), (int)pdx_rf_xtal_corr_hz());
}

static void tx_start_note(void)
{
    fflush(stdout);
    con_wait_tx(pdMS_TO_TICKS(100));
    con_flush_input();
}

static void tx_end_note(uint32_t ms, bool stats)
{
    discard_input();
    if (stats) {
        const pdx_rf_stats_t *st = pdx_rf_last_stats();
        printf("STAT fs %u Hz period %u cycles, samples %u, max delay %u cycles, late %u\n", (unsigned)st->fs_hz,
               (unsigned)st->period, (unsigned)st->samples, (unsigned)st->lag_max, (unsigned)st->late);
    }
    printf("TX OFF after %u ms\n", (unsigned)ms);
    config_after_tx();
}

/* parameters of the live TS from the configuration (PiP background and overlay as in the beacon) */
static void live_cfg_from(pdx_live_cfg_t *lc, pdx_live_video_t v, uint32_t freq_khz, int amp, const char *fec)
{
    pdx_cam_set_flip(cfg.cam_flip & PDX_CAMFLIP_H, cfg.cam_flip & PDX_CAMFLIP_V);
    const uint8_t *usr_img = pdx_media_map(PDX_MEDIA_IMG_USR, NULL);
    *lc = (pdx_live_cfg_t){.sr = pdx_cfg_sr(&cfg), .fec = fec, .shortf = pdx_cfg_sr(&cfg) < PDX_SR_SHORTF, .pilots = true, .amp = amp, .dci = cfg.dci, .dcq = cfg.dcq,
                           .service = cfg.callsign, .provider = pdx_cfg_provider(&cfg, freq_khz), .video = v,
                           .es = pdx_media_map(PDX_MEDIA_ES_STD, NULL), .ovl_full = cfg.ovl != 0,
                           .freq_khz = pdx_cfg_final_khz(&cfg, freq_khz, NULL), .telem = pdx_cfg_telemetry(&cfg, 0),
                           .locator = cfg.locator};
    if (v == PDX_LV_IMG) lc->bg = usr_img;
    else lc->bg = cfg.pip_bg && usr_img ? usr_img : pdx_media_map(PDX_MEDIA_IMG_STD, NULL);
}

/* MEDIAW VIDEO|IMAGE <bytes> <crc32>: the PC (tools/upload_media.py) sends binary blocks of 2048 bytes and waits for "ACK <n>"
 * after each one; the firmware writes only into the custom areas and at the end verifies CRC and content */
static void media_upload(int argc, char **argv)
{
    if (argc != 4 || (strcasecmp(argv[1], "VIDEO") && strcasecmp(argv[1], "IMAGE"))) {
        printf("ERR MEDIAW VIDEO|IMAGE <bytes> <crc32 hexadecimal>\n");
        return;
    }
    const pdx_media_t m = !strcasecmp(argv[1], "VIDEO") ? PDX_MEDIA_ES_USR : PDX_MEDIA_IMG_USR;
    const uint32_t total = (uint32_t)strtoul(argv[2], NULL, 10), crc_want = (uint32_t)strtoul(argv[3], NULL, 16);
    const char *e = pdx_media_write_begin(m, total);
    if (e) { printf("ERR %s\n", e); return; }
    static uint8_t blk[2048];
    uint32_t pos = 0, crc = 0;
    printf("READY\n");
    fflush(stdout);
    while (pos < total && !e) {
        const uint32_t want = total - pos < sizeof(blk) ? total - pos : sizeof(blk);
        uint32_t got = 0;
        while (got < want) {
            const int k = con_read(blk + got, want - got, pdMS_TO_TICKS(5000));
            if (k <= 0) { e = "receive timeout"; break; }
            got += (uint32_t)k;
        }
        if (e) break;
        crc = esp_rom_crc32_le(crc, blk, want);
        e = pdx_media_write(blk, want);
        pos += want;
        if (!e) { printf("ACK %u\n", (unsigned)pos); fflush(stdout); }
    }
    if (!e && crc != crc_want) e = "file CRC differs";
    const char *e2 = pdx_media_write_end();
    if (!e) e = e2;
    if (e) {
        pdx_media_erase_user(m);                     /* a half file must not remain in flash */
        printf("ERR %s\n", e);
        return;
    }
    char d[96];
    pdx_media_describe(m, d, sizeof(d));
    printf("OK loaded: %s\n", d);
}

/* ------------------------------------------------------------ Parrot: listening, QSO, cycle pauses */

static uint8_t *parrot_ts, *parrot_ok;          /* rebuilt TS packets and their CRC */
static int16_t *parrot_cst;                     /* symbols for the constellation of the box */
static uint32_t parrot_np;                      /* valid TS packets in parrot_ts (last decoding) */
static tele_report_t tele_last;                 /* remote control: result of the tones of the last decoding */
static bool tele_qsy_window;                    /* listening that follows the QSY menu: channels F1-F6 apply */
static char rx_provider[48];                    /* SDT provider of the last QSO received (automatic QSO messages) */
static float rx_mer;
#define PARROT_CST_MAX 3000u

static bool parrot_bufs(void)
{
    if (!rx_buf) rx_buf = heap_caps_malloc(RX_BUF_BYTES, MALLOC_CAP_SPIRAM);
    if (!parrot_ts) parrot_ts = heap_caps_malloc(188u * RXDEC_TS_MAX, MALLOC_CAP_SPIRAM);
    if (!parrot_ok) parrot_ok = heap_caps_malloc(RXDEC_TS_MAX, MALLOC_CAP_SPIRAM);
    if (!parrot_cst) parrot_cst = heap_caps_malloc(PARROT_CST_MAX * 4u, MALLOC_CAP_SPIRAM);
    return rx_buf && parrot_ts && parrot_ok;
}

/* average power of the capture (int8 I/Q, without the DC): 0 dBFS = I and Q fixed at 127 */
static float capture_dbfs(const int8_t *iq, uint32_t n)
{
    if (!n) return -99.0f;
    int64_t si = 0, sq = 0;
    for (uint32_t i = 0; i < n; i++) { si += iq[2 * i]; sq += iq[2 * i + 1]; }
    const float mi = (float)si / n, mq = (float)sq / n;
    double p = 0;
    for (uint32_t i = 0; i < n; i++) {
        const float a = iq[2 * i] - mi, b = iq[2 * i + 1] - mq;
        p += a * a + b * b;
    }
    p /= n;
    return p > 0 ? (float)(10.0 * log10(p / (2.0 * 127.0 * 127.0))) : -99.0f;
}

/* remote control T1: sub-audio tones in the audio of the TS just decoded (recognition only, no action) */
static void tele_analyse(uint32_t np)
{
    parrot_np = np < RXDEC_TS_MAX ? np : RXDEC_TS_MAX;
    tele_from_ts(parrot_ts, parrot_ok, parrot_np, &tele_last);
    char line[320];
    tele_report_line(&tele_last, line, sizeof(line));
    printf("%s\n", line);
    fflush(stdout);
}

static void parrot_store(const s2rx_report_t *rep, float rf_dbfs)
{
    const uint32_t n = parrot_valid() ? parrot.n + 1u : 1u;
    memset(&parrot, 0, sizeof(parrot));
    parrot.magic = PARROT_MAGIC;
    snprintf(parrot.call, sizeof(parrot.call), "%s", rep->call);
    snprintf(parrot.fec, sizeof(parrot.fec), "%s", rep->fec);
    parrot.mer = rep->mer_db; parrot.d = rep->d_margin_db; parrot.foff_hz = rep->freq_hz; parrot.sr = rep->sr;
    parrot.rf_dbfs = rf_dbfs;
    parrot.shortf = rep->shortf;
    parrot.n = n;
    parrot.crc = parrot_crc();
    snprintf(rx_provider, sizeof(rx_provider), "%s", rep->provider);
    rx_mer = rep->mer_db;
    parrot_texts();
    printf("PARROT QSO %u: %s | %s | %s | %s | SDT \"%s\"\n", (unsigned)n, parrot_l1, parrot_l2, parrot_l3, parrot_l4,
           parrot_prov);
    /* box for the reply: received H.264 image, otherwise the constellation */
    const int64_t t0 = esp_timer_get_time();
    char info[32];
    const uint32_t np = rep->ts_packets < RXDEC_TS_MAX ? rep->ts_packets : RXDEC_TS_MAX;
    if (pdx_pip_from_ts(parrot_ts, parrot_ok, np, info, sizeof(info))) {
        printf("PARROT box: received image %s (%u ms)\n", info, (unsigned)((esp_timer_get_time() - t0) / 1000));
    } else if (rep->cst_n) {
        char l[28];
        snprintf(l, sizeof(l), "H.265 QPSK");   /* short label: it fits under the 84 px box */
        pdx_pip_from_const(parrot_cst, rep->cst_n, !strcmp(info, "H.265") ? l : "RX QPSK");
        printf("PARROT box: constellation (%s, %u symbols)\n", info, (unsigned)rep->cst_n);
    } else {
        pdx_pip_clear();
        printf("PARROT box: none (%s)\n", info);
    }
    tele_analyse(rep->ts_packets);
    tele_decide(rep->call, rep->provider, &tele_last, tele_qsy_window);
}

/* last QSO for the web page (JSON, "null" if none) */
const char *pdx_parrot_json(void)
{
    static char s[160];
    if (!parrot_valid()) return "null";
    snprintf(s, sizeof(s), "{\"n\":%u,\"call\":\"%s\",\"mer\":%.1f,\"d\":%.1f,\"sr\":%u,\"fec\":\"%s\",\"foff\":%.1f}",
             (unsigned)parrot.n, parrot.call, (double)parrot.mer, (double)parrot.d, (unsigned)((parrot.sr + 500u) / 1000u),
             parrot.fec, (double)parrot.foff_hz / 1000.0);
    return s;
}

/* listening on the beacon frequency for listen_s seconds: 60 ms peeks at the spectrum; with a signal, wait
 * stab_s, 2 s capture and decoding. 1 = QSO read (in "parrot"), 0 = no QSO, -1 = stopped or error.
 * After listening the radio is no longer in the modulator state: the next TX requires a restart.
 * Alternating peeks: wide (LO on the frequency, SR from 100 kS up, as before) and narrow (LO 80 kHz above, SR 40..66 kS
 * of ESP32-ATV: the hump of the radio around the LO would cover the signal); a narrow signal is captured with the LO
 * shifted for 4 s at 500 ksps. */
#define PARROT_DET_DB 10.0f   /* detector threshold (06/11: 8 dB gave false alarms at 8.4 dB; real signals 20-27 dB) */
#define PARROT_NARROW_OFS 80000u  /* LO above a narrow signal (as in ESP32-ATV, CHANGELOG 0.18) */
static void parrot_on_call(const char *call)
{
    printf("PARROT callsign %s acquired: fast green LED until the reply\n", call);
    fflush(stdout);
    pdx_led_qso();
}

static int parrot_listen_run(unsigned listen_s, unsigned stab_s)
{
    if (!parrot_bufs()) { printf("ERR memory\n"); return -1; }
    s2rx_env_t env = {rxdec_alloc, rxdec_free, rxdec_log, rxdec_ms, parrot_on_call, parrot_cst, PARROT_CST_MAX};
    s2rx_report_t rep;
    pdx_web_mark_radio_dirty();
    const uint32_t lo = cfg.freq_khz * 1000u;
    const char *e = pdx_rx_start(lo, PDX_RX_GAIN_DEF);
    if (e) { printf("ERR RX %s\n", e); return -1; }
    const uint32_t lo_eff = pdx_rx_lo_hz();                  /* reference of the frequency offset of the QSO */
    s2rx_set_board_capture(true);
    printf("PARROT listening on %.3f MHz for %u s (a key or BOOT to stop)\n", cfg.freq_khz / 1000.0, listen_s);
    fflush(stdout);
    con_wait_tx(pdMS_TO_TICKS(100));
    con_flush_input();
    const int64_t t_end = esp_timer_get_time() + (int64_t)listen_s * 1000000;
    uint32_t looks = 0, fails = 0;
    float best_pk = 0, best_fc = 0, best_w = 0;              /* diagnosis (06/11): best peek below the threshold */
    int64_t t_diag = esp_timer_get_time() + 5000000;
    const int64_t t_warm = esp_timer_get_time() + 1500000;
    pdx_rx_stream_stats_t st;
    /* digital level (13/11, ESP32-ATV a few metres away): with the shift fixed at 8 a strong signal saturates the int8 output
     * (87 % of the values), the spectrum flattens and the detector sees 9 dB instead of 21. The RF gain changes
     * nothing (the ADC does not saturate): the shift is raised until the saturation disappears, lowered with weak signals */
    unsigned shift = 8;
    while (esp_timer_get_time() < t_end) {
        if (stop_requested()) { printf("PARROT listening stopped\n"); return -1; }
        if (esp_timer_get_time() > t_diag) {
            printf("PARROT listening: %u peeks (%u RX errors), max peak %.1f dB at %+.1f kHz width %.0f kHz\n",
                   (unsigned)looks, (unsigned)fails, (double)best_pk, (double)best_fc / 1000.0, (double)best_w / 1000.0);
            fflush(stdout);
            best_pk = 0;
            t_diag = esp_timer_get_time() + 5000000;
        }
        /* radio retuned at every peek: in the pauses the RX chain loses its configuration (RF of 04/11) */
        const bool nar = looks & 1u;                         /* narrow peek: LO shifted, hump ignored */
        const uint32_t lo_look = nar ? lo + PARROT_NARROW_OFS : lo;
        s2rx_set_narrow(nar);
        if (pdx_rx_start(lo_look, PDX_RX_GAIN_DEF) ||
            pdx_rx_stream((int8_t *)rx_buf, 60000u, 16, 3, shift, &st)) { fails++; vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        looks++;
        if (st.clipped > st.samples_out / 25u && shift < 14) {    /* more than 2 % of the I/Q values saturated */
            shift += 2;
            printf("PARROT strong signal (rms %.0f, saturated %u): shift %u\n", (double)st.rms, (unsigned)st.clipped, shift);
            fflush(stdout);
            continue;
        }
        if (shift > 8 && st.rms < 12.0f) shift--;
        /* warm-up (06/11): in the first second after the RX is switched on the spectrum has fake humps (8-11 dB) */
        if (esp_timer_get_time() < t_warm) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        float fc = 0, w = 0, pk = 0;
        if (!s2rx_detect((const int8_t *)rx_buf, st.samples_out, 1e6f, &env, PARROT_DET_DB, &fc, &w, &pk)) {
            if (pk > best_pk) { best_pk = pk; best_fc = fc; best_w = w; }
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }
        {   /* second confirmation peek (06/11): a disturbance at +110 kHz, 104 kHz wide, made the wait and capture be lost */
            float fc2 = 0, w2 = 0, pk2 = 0;
            const bool ok2 = !pdx_rx_start(lo_look, PDX_RX_GAIN_DEF) &&
                             !pdx_rx_stream((int8_t *)rx_buf, 60000u, 16, 3, shift, &st) &&
                             s2rx_detect((const int8_t *)rx_buf, st.samples_out, 1e6f, &env, 6.0f, &fc2, &w2, &pk2) &&
                             fabsf(fc2 - fc) < 30e3f && w2 > 0.7f * w && w2 < 1.4f * w;
            if (!ok2) {
                printf("PARROT discarded: %+.1f kHz width %.0f kHz %.1f dB not confirmed (%+.1f kHz %.0f kHz %.1f dB)\n",
                       (double)fc / 1000.0, (double)w / 1000.0, (double)pk,
                       (double)fc2 / 1000.0, (double)w2 / 1000.0, (double)pk2);
                fflush(stdout);
                continue;
            }
        }
        printf("PARROT signal%s after %u peeks: %+.1f kHz, width %.0f kHz, %.1f dB above the noise; wait %u s\n",
               nar ? " narrow (LO +80 kHz)" : "", (unsigned)looks, (double)fc / 1000.0, (double)w / 1000.0, (double)pk,
               stab_s);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(stab_s * 1000u));
        /* narrow: 4 s at 500 ksps (normal frame of 0.83 s at 40 kS); wide: 2 s at 1 Msps as before */
        if (pdx_rx_start(lo_look, PDX_RX_GAIN_DEF) ||
            pdx_rx_stream((int8_t *)rx_buf, 2000000u, nar ? 32 : 16, 3, shift, &st)) continue;
        rx_len = 2u * st.samples_out; rx_fs = nar ? 500000u : 1000000u; rx_lo = pdx_rx_lo_hz(); rx_board = true;
        s2rx_set_board_capture(true);
        pdx_led_idle();                                      /* decoding: radio not listening */
        printf("PARROT capture of %u s: %u samples at %u ksps, engine beyond the reader %u times; decoding...\n",
               nar ? 4u : 2u, (unsigned)st.samples_out, (unsigned)(rx_fs / 1000u), (unsigned)st.overruns);
        fflush(stdout);
        s2rx_run((const int8_t *)rx_buf, st.samples_out, (float)rx_fs, 0, &env, &rep, parrot_ts, RXDEC_TS_MAX, parrot_ok);
        rep.freq_hz += (float)(int32_t)(rx_lo - lo_eff);    /* offset from the beacon frequency, not from the shifted LO */
        if (rep.call[0]) {
            /* dBFS of the output at shift 8 (scale as before): each shift step is worth 6 dB */
            parrot_store(&rep, capture_dbfs((const int8_t *)rx_buf, st.samples_out) + 6.02f * (float)(shift - 8u));
            pdx_led_qso();                  /* fast green until the reply (already on from on_call in mid-decoding) */
            return 1;
        }
        printf("PARROT no callsign read: retrying while there is time\n");
    }
    printf("PARROT end of listening: no QSO (%u peeks)\n", (unsigned)looks);
    return 0;
}

static int parrot_listen(unsigned listen_s, unsigned stab_s)
{
    const int r = parrot_listen_run(listen_s, stab_s);
    s2rx_set_narrow(false);                                  /* RXDEC and RXSTREAM stay as before */
    return r;
}

/* pause of the beacon cycle: with the Parrot on it listens for the whole pause; then it restarts (clean radio) to
 * reply ("PARROTREPLY <s> BEACON", the cycle resumes after the reply) or to resume the cycle ("BEACON").
 * Returns false if the pause was stopped. */
static bool beacon_pause(const pdx_cfg_t *c, uint32_t s)
{
    if (!c->parrot_on && pdx_ext.sta_on && pdx_ext.sta_ssid[0] && s >= 20) {
        /* 30/11: Wi-Fi client in the pauses (after the restart, clean radio); then the cycle resumes with another restart */
        char cmd[40];
        snprintf(cmd, sizeof(cmd), "NETPAUSE %u", (unsigned)s);
        reboot_and_run(cmd);
    }
    if (!c->parrot_on) {
        const int64_t end = esp_timer_get_time() + (int64_t)s * 1000000;
        while (esp_timer_get_time() < end) {
            if (stop_requested()) return false;
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        return true;
    }
    /* reception starts from a clean radio: after the TX the PHY is in the modulator state (as for the access point) */
    char cmd[40];
    snprintf(cmd, sizeof(cmd), "PARROTPAUSE %u", (unsigned)s);
    reboot_and_run(cmd);                                     /* does not return */
    return false;
}

/* PARROTPAUSE <s> [QSY], after the restart: listening for s seconds, then reply or cycle resume (another restart).
 * QSY = listening that follows the QSY menu of the remote control (channels F1-F6 apply) */
static void parrot_pause_run(uint32_t s, bool qsy)
{
    pdx_web_stop();
    tele_qsy_window = qsy;
    tele_clear();
    printf("BEACON pause %u s: Parrot listening%s\n", (unsigned)s, qsy ? " (QSY window F1-F6)" : "");
    const int r = parrot_listen(s, cfg.parrot_stab);
    if (r > 0 && pdx_tele.off && tele_verdict() != TV_OK) {   /* beacon off: reply only to valid commands */
        printf("TELE beacon OFF: QSO without a valid command, no reply\n");
        tele_clear();
        reboot_and_run("TELEOFF");
    }
    if (r <= 0) pdx_led_idle();                              /* with a QSO the fast green stays until the restart */
    if (r < 0) {                                             /* stopped with BOOT or from the serial port */
        while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
        discard_input();
        printf("BEACON stopped in the pause: configuration mode\n");
        reboot_and_run("CONFIGMODE");
    }
    char cmd[40];
    if (r > 0) snprintf(cmd, sizeof(cmd), "PARROTREPLY %u BEACON", (unsigned)cfg.parrot_reply);
    else snprintf(cmd, sizeof(cmd), "BEACON");
    reboot_and_run(cmd);
}

/* BEACON OFF from the remote control: continuous listening, reply only to valid commands of authorized callsigns */
static void tele_off_run(void)
{
    pdx_web_stop();
    pdx_web_set_mode("BEACON OFF: listening only");
    tele_qsy_window = false;
    printf("TELE BEACON OFF: no cycle, listening only (a key or BOOT to stop)\n");
    for (;;) {
        pdx_cfg_lock();
        tele_check_return(&cfg, true);
        pdx_cfg_unlock();
        tele_clear();
        const int r = parrot_listen(300, cfg.parrot_stab);
        if (r < 0) {
            pdx_led_idle();
            while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
            discard_input();
            printf("TELE listening stopped: configuration mode (the beacon stays OFF until it is switched on again)\n");
            reboot_and_run("CONFIGMODE");
        }
        if (r > 0 && tele_verdict() == TV_OK) {
            char cmd[40];
            snprintf(cmd, sizeof(cmd), "PARROTREPLY %u TELE", (unsigned)cfg.parrot_reply);
            reboot_and_run(cmd);
        }
        if (r > 0) printf("TELE beacon OFF: QSO without a valid command, no reply\n");
        pdx_led_idle();
    }
}

/* WIFI SETUP from the remote control (after the restart, clean radio): access point and dashboard for s seconds, no TX.
 * The time restarts while a phone is connected. On expiry it returns to the previous state: cycle, or listening
 * only if the beacon is in BEACON OFF (what the dashboard saved applies; START BEACON starts at once).
 * A key on the serial port or BOOT: stays in configuration. */
static void tele_wifi_run(uint32_t s, bool dry)
{
    pdx_led_idle();
    pdx_web_set_mode("WIFI SETUP from the remote control");
    pdx_web_start();
    printf("TELE WIFI SETUP: access point for %u s, then the beacon returns to its previous state (a key or BOOT: "
           "stays in configuration)\n", (unsigned)s);
    int64_t end = esp_timer_get_time() + (int64_t)s * 1000000;
    int64_t next_note = 0;
    for (;;) {
        const int64_t now = esp_timer_get_time();
        const int ncli = pdx_web_clients();
        if (ncli > 0 && end - now < 120000000) end = now + 120000000;   /* with a phone connected: at least 2 min */
        if (now >= end) break;
        if (now >= next_note) {
            printf("TELE WIFI SETUP: %u s left, phones connected %d\n", (unsigned)((end - now) / 1000000), ncli);
            next_note = now + 30000000;
        }
        if (pdx_web_take_start_request()) run_beacon();                 /* START BEACON from the page */
        if (stop_requested()) {
            while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
            discard_input();
            printf("TELE WIFI SETUP stopped: configuration mode\n");
            pdx_web_set_mode("configuration");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    pdx_tele_load();                                   /* saved state (BEACON OFF removed from the dashboard and saved) */
    printf("TELE WIFI SETUP finished: %s\n", pdx_tele.off ? "BEACON OFF, listening only" : "the cycle resumes");
    if (dry) {                                         /* test: no restart, no TX */
        printf("TELEWIFI dry: it would now restart in %s\n", pdx_tele.off ? "TELEOFF" : "BEACON");
        pdx_web_set_mode("configuration");
        return;
    }
    reboot_and_run(pdx_tele.off ? "TELEOFF" : "BEACON");
}

/* step after the reply to a command (TN_*) */
static void tele_next(int nx)
{
    static const char *const NAMES[] = TN_NAMES;
    printf("TELE next step: %s\n", NAMES[nx >= 0 && nx <= TN_WIFI ? nx : 0]);
    fflush(stdout);
    char c[40];
    switch (nx) {
    case TN_LISTEN30: reboot_and_run("PARROTPAUSE 30"); break;
    case TN_LISTEN_QSY: snprintf(c, sizeof(c), "PARROTPAUSE %u QSY", (unsigned)PDX_TELE_QSY_WINDOW_S); reboot_and_run(c); break;
    case TN_OFF: reboot_and_run("TELEOFF"); break;
    case TN_RESTART: reboot_and_run("BEACON"); break;
    case TN_WIFI: snprintf(c, sizeof(c), "TELEWIFI %u", (unsigned)PDX_TELE_WIFI_S); reboot_and_run(c); break;
    default: run_beacon(); break;
    }
}

static void handle_cmd(char *line);
/* traffic light: a command that switched reception on (green LED) goes back to idle (yellow) when it ends */
static void handle(char *line)
{
    pdx_rx_led_used = false;
    pdx_led_activity();                                       /* fast green: command from the serial port */
    handle_cmd(line);
    if (pdx_rx_led_used) { pdx_rx_led_used = false; pdx_led_idle(); }
}

/* ------------------------------------------------------------ 30/11: Mute Parrot, network pause, slots, automatic QSO */

/* locator from the GPS (in RAM, not saved): applies to the overlay, the SDT and the automatic QSO */
static void gps_apply_loc(void)
{
    if (!pdx_ext.gps_on || !pdx_ext.gps_loc) return;
    pdx_gps_t g;
    for (int i = 0; i < 30; i++) {                           /* after the restart the first RMC arrives within a second */
        pdx_gps_get(&g);
        if (g.seen) break;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!g.fix || !g.loc[0]) return;
    pdx_cfg_lock();
    if (strcmp(cfg.locator, g.loc)) {
        printf("GPS locator %s (was \"%s\")\n", g.loc, cfg.locator);
        snprintf(cfg.locator, sizeof(cfg.locator), "%s", g.loc);
    }
    pdx_cfg_unlock();
}

/* Mute Parrot: callsigns already replied to (no new reply for mute_hold_min: two Mute Parrots do not
 * bounce replies to each other forever). Time from the RTC counter, which software restarts do not reset */
#define HOLD_N 8
#define HOLD_MAGIC 0x484F4C44u
RTC_NOINIT_ATTR static struct { uint32_t magic; char call[HOLD_N][12]; uint32_t t_s[HOLD_N]; uint32_t next; } hold;

static uint32_t rtc_s(void) { return (uint32_t)(esp_clk_rtc_time() / 1000000ull); }

/* is the QSO just received (in "parrot") fine for the Mute Parrot? If so it marks it in the list */
static bool mute_accept(void)
{
    if (hold.magic != HOLD_MAGIC) { memset(&hold, 0, sizeof(hold)); hold.magic = HOLD_MAGIC; }
    const uint32_t sr = pdx_cfg_sr(&cfg), tol = sr / 100u * pdx_ext.mute_sr_tol;
    const uint32_t d = parrot.sr > sr ? parrot.sr - sr : sr - parrot.sr;
    if (d > tol) {
        printf("MUTE %s ignored: SR %u kS differs from mine %u kS (tolerance %u%%)\n", parrot.call,
               (unsigned)((parrot.sr + 500u) / 1000u), (unsigned)(sr / 1000u), pdx_ext.mute_sr_tol);
        return false;
    }
    /* same frequency: offset within half the symbol rate (at least 30 kHz, for crystals that are far off) */
    const float win = sr / 2u > 30000u ? (float)(sr / 2u) : 30000.0f;
    if (fabsf(parrot.foff_hz) > win) {
        printf("MUTE %s ignored: %+.1f kHz away from my frequency\n", parrot.call, (double)parrot.foff_hz / 1000.0);
        return false;
    }
    char base[16], b2[16];
    pdx_tele_base_call(parrot.call, base, sizeof(base));
    const uint32_t now = rtc_s();
    for (int i = 0; i < HOLD_N; i++) {
        hold.call[i][11] = 0;
        pdx_tele_base_call(hold.call[i], b2, sizeof(b2));
        if (b2[0] && !strcmp(b2, base) && now - hold.t_s[i] < pdx_ext.mute_hold_min * 60u) {
            printf("MUTE %s ignored: already replied %u s ago (hold %u min)\n", parrot.call, (unsigned)(now - hold.t_s[i]),
                   pdx_ext.mute_hold_min);
            return false;
        }
    }
    const uint32_t i = hold.next++ % HOLD_N;
    snprintf(hold.call[i], sizeof(hold.call[i]), "%.11s", base);
    hold.t_s[i] = now;
    return true;
}

/* MUTE: no cycle, continuous listening; reply with N QRK to whoever transmits on my frequency with my SR.
 * Valid remote control commands always get their reply. */
static void mute_run(void)
{
    pdx_web_stop();
    pdx_web_set_mode("Mute Parrot: listening");
    tele_qsy_window = false;
    gps_apply_loc();
    printf("MUTE Mute Parrot: continuous listening on %.3f MHz, reply %u x %u s at SR %u kS (a key or BOOT to stop)\n",
           cfg.freq_khz / 1000.0, pdx_ext.mute_n, cfg.parrot_reply, (unsigned)(pdx_cfg_sr(&cfg) / 1000u));
    for (;;) {
        pdx_cfg_lock();
        tele_check_return(&cfg, true);
        pdx_cfg_unlock();
        tele_clear();
        const int r = parrot_listen(300, cfg.parrot_stab);
        if (r < 0) {
            pdx_led_idle();
            while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
            discard_input();
            printf("MUTE listening stopped: configuration mode\n");
            reboot_and_run("CONFIGMODE");
        }
        if (r > 0) {
            char cmd[48];
            if (tele_verdict() == TV_OK) {
                snprintf(cmd, sizeof(cmd), "PARROTREPLY %u MUTE 1", (unsigned)cfg.parrot_reply);
                reboot_and_run(cmd);
            }
            if (mute_accept()) {
                snprintf(cmd, sizeof(cmd), "PARROTREPLY %u MUTE %u", (unsigned)cfg.parrot_reply, pdx_ext.mute_n);
                reboot_and_run(cmd);
            }
            tele_clear();
        }
        pdx_led_idle();
    }
}

/* NETPAUSE <s>: cycle pause with the dashboard on the wired network (after the restart). An open page extends the
 * pause to 2 minutes after the last request; START BEACON resumes at once; a key or BOOT: stays in configuration */
static void net_pause_run(uint32_t s)
{
    pdx_led_idle();
    pdx_web_set_mode("cycle pause: network");
    const bool up = pdx_web_start();
    printf("BEACON pause %u s with the dashboard on http://%s\n", (unsigned)s, up ? pdx_web_ip() : "-");
    int64_t end = esp_timer_get_time() + (int64_t)s * 1000000;
    const int64_t end_max = end + 600000000;                 /* at most 10 minutes more */
    for (;;) {
        const int64_t now = esp_timer_get_time(), la = pdx_web_last_access_us();
        /* someone is using the page (opening, saves, microSD; NOT the status requested every 5 s by the open
         * page, which kept the beacon paused forever, 30/11/2026) */
        if (la && la + 120000000 > end) end = la + 120000000 < end_max ? la + 120000000 : end_max;
        if (now >= end) break;
        if (pdx_web_take_start_request()) run_beacon();
        if (stop_requested()) {
            while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
            discard_input();
            printf("BEACON pause stopped: configuration mode\n");
            pdx_web_set_mode("configuration");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    reboot_and_run("BEACON");
}

/* ---- synchronized slots */

#define SLOT_MAGIC 0x534C4F54u                               /* "SLOT" */
RTC_NOINIT_ATTR static struct {
    uint32_t magic;
    int64_t rx_done_k;                                       /* last slot already listened to (not listened to again after the restart) */
    uint32_t reply;                                          /* QRK reply (Parrot, Mute or remote control) to give */
    uint32_t reply_n;                                        /* repetitions of the reply */
    uint32_t tx_n;                                           /* slots transmitted (for the overlay) */
} srt;

static void srt_check(void)
{
    if (srt.magic != SLOT_MAGIC) { memset(&srt, 0, sizeof(srt)); srt.magic = SLOT_MAGIC; srt.rx_done_k = -1; }
}

static bool slot_is_tx(int64_t k) { return ((k & 1) == 0) == (pdx_ext.slot_par == PDX_SLOT_PAR_EVEN); }

/* wait with the radio off until t_ms (UTC): false if stopped */
static bool wait_until_ms(int64_t t_ms)
{
    while (pdx_time_us() / 1000 < t_ms) {
        if (stop_requested()) return false;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return true;
}

static void slot_stop(void)
{
    pdx_led_idle();
    while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
    discard_input();
    printf("SLOT stopped: configuration mode\n");
    reboot_and_run("CONFIGMODE");
}

/* time for the slots: GPS up to 2 minutes, or NTP with the wired network (then restart for a clean radio) */
static bool slot_get_time(void)
{
    if (pdx_time_us()) return true;
    if (pdx_ext.gps_on) {
        printf("SLOT waiting for the time from the GPS (120 s at most)...\n");
        for (int i = 0; i < 1200 && !pdx_time_us(); i++) {
            if (stop_requested()) slot_stop();
            if (i % 100 == 0 && i) {
                pdx_gps_t g;
                pdx_gps_get(&g);
                printf("SLOT GPS: %s, %s, %d satellites\n", g.seen ? "NMEA sentences received" : "no NMEA sentence",
                       g.fix ? "valid position" : "no position", g.sats);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    if (!pdx_time_us() && pdx_ext.sta_on && pdx_ext.sta_ssid[0]) {
        printf("SLOT time from the network (NTP)...\n");
        if (pdx_web_start() && pdx_web_sta())
            for (int i = 0; i < 200 && pdx_time_src() != PDX_TSRC_NTP; i++) vTaskDelay(pdMS_TO_TICKS(100));
        pdx_web_stop();
        if (pdx_time_us()) reboot_and_run("SLOTRUN");      /* the radio went through the Wi-Fi: restart */
    }
    return pdx_time_us() != 0;
}

/* SLOTRUN [dry]: synchronized slots (after every restart). In its own TX slots: pending QRK reply, otherwise
 * the automatic QSO message, otherwise the beacon (nothing with the Mute Parrot: then it listens). In the other
 * slots it listens. dry: says what it would do now, without RF. */
static void slot_run(bool dry)
{
    srt_check();
    if (!dry) { pdx_web_stop(); pdx_web_set_mode("synchronized slots"); }
    tele_qsy_window = false;
    if (!slot_get_time()) {
        printf("SLOT ERR time unknown: connect the GPS (SET gps on) or use the Wi-Fi client (NTP)\n");
        pdx_web_set_mode("slot: time unknown");
        return;
    }
    gps_apply_loc();
    const int64_t L = (int64_t)pdx_ext.slot_s * 1000;
    for (;;) {
        if (!dry && stop_requested()) slot_stop();
        const int64_t ms = pdx_time_us() / 1000, k = ms / L, pos = ms % L, left = L - pos;
        const bool my = slot_is_tx(k);
        char tnow[24];
        pdx_time_fmt(tnow, sizeof(tnow));
        if (my && pos < 4000) {
            /* start of my TX slot: what to transmit */
            const uint32_t secs = (uint32_t)((left - 2500) / 1000);   /* 2.5 s left free at the end for the other beacon */
            qso_msg_t m;
            const bool qso = pdx_ext.qso_on && !srt.reply &&
                             (dry ? false : qso_tx(cfg.locator, pdx_ext.qso_mode == PDX_QSO_CQ, pdx_ext.qso_cq_every, &m));
            const char *what = srt.reply ? "QRK reply" : qso ? "automatic QSO" : pdx_ext.mute_on ? NULL : "beacon";
            printf("SLOT %s UTC slot %lld (TX, %u s): %s\n", tnow, (long long)k, (unsigned)secs, what ? what : "nothing (Mute Parrot): listening");
            if (dry) { char q[96]; qso_state_text(q, sizeof(q)); printf("SLOT dry: QSO %s\n", q); return; }
            if (what) {
                if (!wait_until_ms(k * L + 500)) slot_stop();
                srt.tx_n++;
                if (srt.reply) {
                    char cmd[48];
                    const unsigned n = srt.reply_n ? srt.reply_n : 1;
                    srt.reply = 0;
                    /* the repetitions fit in the slot: duration of each = slot / n */
                    snprintf(cmd, sizeof(cmd), "PARROTREPLY %u SLOT %u", (unsigned)(secs / n < 10 ? 10 : secs / n), n);
                    handle(cmd);                                  /* does not return: restart into SLOTRUN */
                    reboot_and_run("SLOTRUN");
                }
                bool sent = false;
                if (qso) {
                    static char q1[48], q2[48];
                    qso_format(&m, q1, sizeof(q1));
                    snprintf(q2, sizeof(q2), "AUTO QSO  SLOT %lld", (long long)k);
                    printf("SLOT TX QSO \"%s\"\n", q1);
                    pdx_beacon_segment(&cfg, srt.tx_n, true, secs, tx_stop_hw, &sent, q1, q2, q1);
                } else {
                    const bool mono = cfg.mono_s || !cfg.cam_s;
                    pdx_beacon_segment(&cfg, srt.tx_n, mono, secs, tx_stop_hw, &sent, NULL, NULL, NULL);
                }
                if (stop_requested() || gpio_get_level(BOOT_GPIO) == 0) slot_stop();
                reboot_and_run("SLOTRUN");
            }
        }
        if (k == srt.rx_done_k || left < 12000) {
            /* slot already listened to or almost over: wait for the next one */
            if (dry) { printf("SLOT %s UTC slot %lld: waiting for the next slot (%lld ms)\n", tnow, (long long)k, (long long)left); return; }
            if (!wait_until_ms((k + 1) * L)) slot_stop();
            continue;
        }
        /* listen until 1 s before the end of the slot */
        const unsigned ls = (unsigned)((left - 1000) / 1000);
        printf("SLOT %s UTC slot %lld (%s, listening %u s)\n", tnow, (long long)k, my ? "mine, nothing to transmit" : "RX", ls);
        if (dry) return;
        srt.rx_done_k = k;
        tele_clear();
        rx_provider[0] = 0;
        const int r = parrot_listen(ls < 5 ? 5 : ls, cfg.parrot_stab);
        if (r < 0) slot_stop();
        qso_msg_t m;
        const bool is_qso = r > 0 && qso_parse(rx_provider, &m);
        if (pdx_ext.qso_on) qso_rx(cfg.callsign, r > 0 ? parrot.call : NULL, rx_provider, rx_mer, pdx_ext.qso_tries);
        if (r > 0 && !is_qso) {
            if (tele_verdict() == TV_OK) { srt.reply = 1; srt.reply_n = 1; }
            else if (pdx_ext.mute_on ? mute_accept() : cfg.parrot_on) { srt.reply = 1; srt.reply_n = pdx_ext.mute_on ? pdx_ext.mute_n : 1; }
            if (srt.reply) printf("SLOT QRK reply to %s in my next slot\n", parrot.call);
        }
        if (r > 0 && is_qso && !pdx_ext.qso_on) printf("SLOT QSO message from %s ignored (automatic QSO off)\n", parrot.call);
        pdx_led_idle();
        reboot_and_run("SLOTRUN");                           /* clean radio for the next slot */
    }
}

/* status for the dashboard (x.run of /api/status) */
static const char *extra_json(void)
{
    static char s[420];
    char q[96], dx[16], nm[PDX_EXT_SD_NAME];
    qso_state_text(q, sizeof(q));
    snprintf(dx, sizeof(dx), "%s", qso_dx());
    snprintf(nm, sizeof(nm), "%s", pdx_sd_next_name());
    pdx_json_safe(q); pdx_json_safe(dx); pdx_json_safe(nm);
    const int64_t ms = pdx_time_us() / 1000, L = (int64_t)pdx_ext.slot_s * 1000;
    snprintf(s, sizeof(s), "{\"slot\":{\"on\":%d,\"len\":%u,\"pos\":%d,\"tx\":%d},\"qso\":\"%s\",\"dx\":\"%s\",\"sdnext\":\"%s\","
             "\"mute\":%d}",
             pdx_ext.slot_on, pdx_ext.slot_s, ms ? (int)((ms % L) / 1000) : -1, ms ? (int)slot_is_tx(ms / L) : -1, q, dx,
             nm, pdx_ext.mute_on);
    return s;
}

static void handle_cmd(char *line)
{
    char raw[128];
    snprintf(raw, sizeof(raw), "%s", line);
    current_line = raw;
    char *argv[8] = {0};
    int argc = 0;
    for (char *t = strtok(line, " \t"); t && argc < 8; t = strtok(NULL, " \t")) argv[argc++] = t;
    if (!argc) return;
    uint32_t fkhz;

    if (!strcasecmp(argv[0], "INFO")) {
        esp_chip_info_t ci;
        esp_chip_info(&ci);
        printf("OK %s ESP32-S3 rev %d, LO %.3f Hz, limits %u..%u kHz\n", FW_VERSION, ci.revision, pdx_rf_lo_hz(),
               (unsigned)PDX_RF_FMIN_KHZ, (unsigned)PDX_RF_FMAX_KHZ);
        /* real CPU frequency: cycles counted in 200 ms of the system timer */
        const int64_t t0 = esp_timer_get_time();
        const uint32_t c0 = esp_cpu_get_cycle_count();
        while (esp_timer_get_time() - t0 < 200000) {}
        const uint32_t c1 = esp_cpu_get_cycle_count();
        const int64_t t1 = esp_timer_get_time();
        printf("TEMP chip %.1f C (internal sensor)\n", pdx_temp_read());
        { char t[24]; pdx_time_fmt(t, sizeof(t)); printf("TIME %s UTC (%s)\n", t, pdx_time_src_name()); }
        printf("CPU %.3f MHz measured (expected 240)\n", (double)(c1 - c0) / (double)(t1 - t0));
        printf("free internal RAM %u KB (max DMA block %u KB), free PSRAM %u KB\n",
               (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >> 10),
               (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA) >> 10),
               (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) >> 10));

    } else if (!strcasecmp(argv[0], "CW")) {                 /* CW <MHz> <amp> <s> */
        if (argc != 4) { printf("ERR arguments\n"); return; }
        const int amp = pdx_parse_amp(argv[2]);
        const uint32_t secs = (uint32_t)atoi(argv[3]);
        if (!tx_common(argv[1], amp, secs, &fkhz)) return;
        printf("TX ON CW %.3f MHz (LO %.3f Hz) amp %d for %u s\n", fkhz / 1000.0, pdx_rf_lo_hz(), amp, (unsigned)secs);
        tx_start_note();
        tx_end_note(pdx_rf_tx_cw(amp, secs * 1000u, tx_stop_hw), false);

    } else if (!strcasecmp(argv[0], "TONE")) {               /* TONE <MHz> <off_kHz> <amp> <s> [fs_kHz [mode]] */
        if (argc < 5 || argc > 7) { printf("ERR arguments\n"); return; }
        const int32_t off_hz = (int32_t)(atof(argv[2]) * 1000.0);
        const int amp = pdx_parse_amp(argv[3]);
        const uint32_t secs = (uint32_t)atoi(argv[4]);
        const uint32_t fs_hz = argc >= 6 ? (uint32_t)atoi(argv[5]) * 1000u : 2000000u;
        const uint32_t mode = argc == 7 ? (uint32_t)atoi(argv[6]) & 3u : 0u;
        if (fs_hz != 1000000u && fs_hz != 2000000u && fs_hz != 4000000u) { printf("ERR fs 1000/2000/4000 kHz\n"); return; }
        const int32_t off_max = (int32_t)fs_hz / 2 - 50000;
        if (off_hz < -off_max || off_hz > off_max) { printf("ERR offset beyond fs/2\n"); return; }
        if (!tx_common(argv[1], amp, secs, &fkhz)) return;
        printf("TX ON TONE %.3f MHz (LO %.3f Hz) offset %+ld Hz amp %d fs %u kHz mode %u for %u s\n", fkhz / 1000.0,
               pdx_rf_lo_hz(), (long)off_hz, amp, (unsigned)(fs_hz / 1000u), (unsigned)mode, (unsigned)secs);
        tx_start_note();
        tx_end_note(pdx_rf_tx_tone(amp, off_hz, fs_hz, secs * 1000u, mode, tx_stop_hw), true);

    } else if (!strcasecmp(argv[0], "QPSK")) {               /* QPSK <MHz> <SR_kS> <amp> <s> [dcI dcQ] */
        if (argc != 5 && argc != 7) { printf("ERR arguments\n"); return; }
        const uint32_t sr = (uint32_t)(atof(argv[2]) * 1000.0 + 0.5);
        const int amp = pdx_parse_amp(argv[3]);
        const uint32_t secs = (uint32_t)atoi(argv[4]);
        const int dci = argc == 7 ? atoi(argv[5]) : 0, dcq = argc == 7 ? atoi(argv[6]) : 0;
        if (sr < PDX_RF_SR_MIN || sr > PDX_RF_SR_MAX) {
            printf("ERR SR %u..%u kS\n", (unsigned)(PDX_RF_SR_MIN / 1000u), (unsigned)(PDX_RF_SR_MAX / 1000u));
            return;
        }
        if (dci < -100 || dci > 100 || dcq < -100 || dcq > 100) { printf("ERR dc -100..100\n"); return; }
        if (!tx_common(argv[1], amp, secs, &fkhz)) return;
        const uint32_t sps = pdx_rf_qpsk_sps(sr);
        printf("TX ON QPSK %.3f MHz (LO %.3f Hz) SR %u S/s, %u samples/symbol (fs %u Hz), RRC 0.35, amp %d dc %d/%d for %u s\n",
               fkhz / 1000.0, pdx_rf_lo_hz(), (unsigned)sr, (unsigned)sps, (unsigned)(sr * sps), amp, dci, dcq, (unsigned)secs);
        tx_start_note();
        tx_end_note(pdx_rf_tx_qpsk(amp, sr, dci, dcq, secs * 1000u, tx_stop_hw), true);

    } else if (!strcasecmp(argv[0], "SYMINFO") || !strcasecmp(argv[0], "PLAY")) {   /* PLAY <MHz> <amp> <s> [dcI dcQ] */
        const bool play = !strcasecmp(argv[0], "PLAY");
        if (play && argc != 4 && argc != 6) { printf("ERR arguments\n"); return; }
        pdx_sym_header_t h;
        const char *why = "";
        if (!pdx_sym_open(&h, &why)) { printf("ERR symbols: %s\n", why); return; }
        printf("OK symbols \"%s\": SR %u S/s, %u symbols = %.2f s of loop\n", h.label, (unsigned)h.sr, (unsigned)h.nsym,
               (double)h.nsym / h.sr);
        if (!play) return;
        const int amp = pdx_parse_amp(argv[2]);
        const uint32_t secs = (uint32_t)atoi(argv[3]);
        const int dci = argc == 6 ? atoi(argv[4]) : 0, dcq = argc == 6 ? atoi(argv[5]) : 0;
        if (dci < -100 || dci > 100 || dcq < -100 || dcq > 100) { printf("ERR dc -100..100\n"); return; }
        if (!tx_common(argv[1], amp, secs, &fkhz)) return;
        printf("TX ON PLAY %.3f MHz (LO %.3f Hz) SR %u S/s, %u samples/symbol, RRC 0.35, amp %d dc %d/%d for %u s\n",
               fkhz / 1000.0, pdx_rf_lo_hz(), (unsigned)h.sr, (unsigned)pdx_rf_qpsk_sps(h.sr), amp, dci, dcq, (unsigned)secs);
        tx_start_note();
        const uint32_t rx0 = pdx_rf_rx_frames();
        const uint32_t ms = pdx_sym_play(amp, dci, dcq, secs * 1000u, tx_stop_hw);
        vTaskDelay(pdMS_TO_TICKS(100));                /* the Wi-Fi task (core 0) recovers the frames that arrived during the TX */
        printf("STAT symbol buffer empty %u times, Wi-Fi frames received during the TX %u\n",
               (unsigned)pdx_rf_last_stats()->underruns, (unsigned)(pdx_rf_rx_frames() - rx0));
        tx_end_note(ms, true);

    } else if (!strcasecmp(argv[0], "MEDIA")) {               /* images and videos in flash */
        static const char *const names[] = {"standard test card   ", "custom video         ", "standard PiP background",
                                            "custom image           "};
        for (int m = 0; m < 4; m++) {
            char d[96];
            pdx_media_describe((pdx_media_t)m, d, sizeof(d));
            printf("MEDIA %s %s\n", names[m], d);
        }

    } else if (!strcasecmp(argv[0], "MEDIAERASE")) {          /* MEDIAERASE VIDEO|IMAGE: custom areas only */
        const pdx_media_t m = argc == 2 && !strcasecmp(argv[1], "VIDEO") ? PDX_MEDIA_ES_USR
                            : argc == 2 && !strcasecmp(argv[1], "IMAGE") ? PDX_MEDIA_IMG_USR : PDX_MEDIA_ES_STD;
        const char *e = m == PDX_MEDIA_ES_STD ? "MEDIAERASE VIDEO|IMAGE (the standard test card cannot be erased)"
                                              : pdx_media_erase_user(m);
        printf(e ? "ERR %s\n" : "OK erased%s\n", e ? e : "");

    } else if (!strcasecmp(argv[0], "MEDIAW")) {              /* MEDIAW VIDEO|IMAGE <bytes> <crc32>: binary upload */
        media_upload(argc, argv);

    } else if (!strcasecmp(argv[0], "TSDUMP")) {              /* TSDUMP <packets>: TS of the standard test card */
        if (argc != 2) { printf("ERR TSDUMP <packets>\n"); return; }
        const uint32_t n = (uint32_t)atoi(argv[1]);
        const char *why;
        const uint8_t *es = pdx_media_map(PDX_MEDIA_ES_STD, &why);
        if (!es) { printf("ERR standard test card: %s\n", why); return; }
        pdx_s2_t s2;
        if (pdx_s2_init(&s2, "3/4", false, true)) { printf("ERR s2\n"); return; }
        const double rate = pdx_s2_ts_bitrate(&s2, pdx_cfg_sr(&cfg));
        pdx_s2_free(&s2);
        static pdx_mux_t mux;
        const char *e = pdx_mux_init(&mux, es, rate, cfg.callsign, "IZ7PDX BEACON", false);
        if (e) { printf("ERR %s\n", e); return; }
        printf("TSDUMP %u packets at %.0f bit/s\n", (unsigned)n, rate);
        uint8_t pk[188];
        for (uint32_t i = 0; i < n; i++) {
            pdx_mux_next(&mux, pk);
            printf("T ");
            for (int k = 0; k < 188; k++) printf("%02x", pk[k]);
            printf("\n");
        }
        printf("TSDUMP end: video %u audio %u null %u, late PES %u\n", (unsigned)mux.stats_video,
               (unsigned)mux.stats_audio, (unsigned)mux.stats_null, (unsigned)mux.late);

    } else if (!strcasecmp(argv[0], "CAMDUMP") || !strcasecmp(argv[0], "PIPDUMP") || !strcasecmp(argv[0], "IMGDUMP")) {
        /* <mode>DUMP <packets>: TS of a live mode with the current configuration, without RF */
        if (argc != 2) { printf("ERR %s <packets>\n", argv[0]); return; }
        pdx_live_cfg_t lc;
        const pdx_live_video_t v = toupper((unsigned char)argv[0][0]) == 'C' ? PDX_LV_CAM
                                 : toupper((unsigned char)argv[0][0]) == 'P' ? PDX_LV_PIP : PDX_LV_IMG;
        live_cfg_from(&lc, v, cfg.freq_khz, cfg.amp, cfg.fec);
        printf("%s %u packets\n", argv[0], (unsigned)atoi(argv[1]));
        const char *e = pdx_live_dump(&lc, (uint32_t)atoi(argv[1]));
        if (e) printf("ERR %s\n", e);

    } else if (!strcasecmp(argv[0], "ESPLAY")) {              /* ESPLAY <MHz> <amp> <s> [fec] [short] [nopilots] [mode] */
        if (argc < 4) { printf("ERR ESPLAY <MHz> <amp> <s> [fec] [short] [nopilots] [cam|pip|img|live|user]\n"); return; }
        pdx_live_cfg_t lc;
        live_cfg_from(&lc, PDX_LV_ES, 0, pdx_parse_amp(argv[2]), "3/4");
        lc.shortf = false;                                   /* test: short frames only with "short" */
        for (int i = 4; i < argc; i++) {
            if (!strcasecmp(argv[i], "short")) lc.shortf = true;
            else if (!strcasecmp(argv[i], "nopilots")) lc.pilots = false;
            else if (!strcasecmp(argv[i], "cam")) lc.video = PDX_LV_CAM;
            else if (!strcasecmp(argv[i], "pip")) lc.video = PDX_LV_PIP;
            else if (!strcasecmp(argv[i], "img")) { lc.video = PDX_LV_IMG; lc.bg = pdx_media_map(PDX_MEDIA_IMG_USR, NULL); }
            else if (!strcasecmp(argv[i], "live")) { lc.video = PDX_LV_IMG; lc.bg = pdx_media_map(PDX_MEDIA_IMG_STD, NULL); lc.ovl_full = true; }
            else if (!strcasecmp(argv[i], "user")) lc.es = pdx_media_map(PDX_MEDIA_ES_USR, NULL);
            else if (isdigit((unsigned char)argv[i][0]) && toupper((unsigned char)argv[i][strlen(argv[i]) - 1]) == 'K') {
                const uint32_t sr = (uint32_t)atoi(argv[i]) * 1000u;     /* "500k": symbol rate */
                if (sr < PDX_RF_SR_MIN || sr > PDX_RF_SR_MAX) { printf("ERR SR %u..%u kS\n", (unsigned)(PDX_RF_SR_MIN / 1000u),
                                                                       (unsigned)(PDX_RF_SR_MAX / 1000u)); return; }
                lc.sr = sr;
            }
            else lc.fec = argv[i];
        }
        const uint32_t secs = (uint32_t)atoi(argv[3]);
        if (!tx_common(argv[1], lc.amp, secs, &fkhz)) return;
        lc.freq_khz = pdx_cfg_final_khz(&cfg, fkhz, NULL);
        lc.provider = pdx_cfg_provider(&cfg, fkhz);
        printf("TX ON ESPLAY %.3f MHz SR %u FEC %s %s %s, amp %d for %u s, video: %s\n", fkhz / 1000.0, (unsigned)lc.sr,
               lc.fec, lc.shortf ? "short" : "normal", lc.pilots ? "pilots" : "no pilots", lc.amp, (unsigned)secs,
               pdx_live_video_name(lc.video));
        tx_start_note();
        const char *why = NULL;
        /* PARROTREPLY <s> MUTE|SLOT <n>: n replies in a row (Mute Parrot) */
        const unsigned reps = argc >= 4 ? (unsigned)atoi(argv[3]) : 1u;
        uint32_t ms = 0;
        for (unsigned rr = 0; rr < (reps >= 1 && reps <= 10 ? reps : 1u); rr++) {
            if (rr) printf("PARROT reply %u of %u\n", rr + 1, reps);
            ms = pdx_live_play(&lc, secs * 1000u, tx_stop_hw, &why);
            if (why || ms + 50u < secs * 1000u) break;
        }
        if (why) printf("ERR %s\n", why);
        tx_end_note(ms, true);

    } else if (!strcasecmp(argv[0], "RXCAP")) {               /* RXCAP <MHz> [gain 0..127]: Parrot P1a, raw capture */
        if (argc < 2) { printf("ERR RXCAP <MHz LO> [gain 0..127]\n"); return; }
        const double mhz = atof(argv[1]);
        const unsigned gain = argc >= 3 ? (unsigned)atoi(argv[2]) : PDX_RX_GAIN_DEF;
        if (mhz < 2210.0 || mhz > 2790.0 || gain > 127) { printf("ERR LO 2210..2790 MHz, gain 0..127\n"); return; }
        pdx_web_set_mode("reception");
        pdx_web_stop();
        pdx_web_mark_radio_dirty();                           /* the next TX starts from a restart */
        const int64_t t0 = esp_timer_get_time();
        const char *e = pdx_rx_start((uint32_t)(mhz * 1e6 + 0.5), gain);
        if (e) { printf("ERR RX %s\n", e); return; }
        const uint32_t t_tune = (uint32_t)((esp_timer_get_time() - t0) / 1000);
        const uint32_t *d;
        const uint32_t w = pdx_rx_capture(PDX_RX_PAIRS, &d);
        unsigned rf, bb;
        pdx_rx_gains(&rf, &bb);
        printf("RXCAP LO %u Hz fs %u gain %u (rf %u bb %u) tuning %u ms, pairs written %u/%u\n",
               (unsigned)pdx_rx_lo_hz(), (unsigned)PDX_RX_FS_HZ, gain, rf, bb, (unsigned)t_tune, (unsigned)w,
               (unsigned)PDX_RX_PAIRS);
        for (uint32_t i = 0; i < PDX_RX_PAIRS; i += 64) {
            printf("R ");
            for (uint32_t k = 0; k < 64; k++) printf("%08" PRIx32, d[i + k]);
            printf("\n");
        }
        printf("RXCAP end (the next TX restarts the board to bring the radio back to the modulator state)\n");

    } else if (!strcasecmp(argv[0], "RXSTREAM")) {           /* RXSTREAM <MHz> <gain> <ms> [decim 8|16|32] [order 2|3] [shift] */
        if (argc < 4) { printf("ERR RXSTREAM <MHz> <gain> <ms> [decim 8|16|32] [order 2|3] [shift]\n"); return; }
        const double mhz = atof(argv[1]);
        const unsigned gain = (unsigned)atoi(argv[2]), ms = (unsigned)atoi(argv[3]);
        const unsigned decim = argc >= 5 ? (unsigned)atoi(argv[4]) : 16, order = argc >= 6 ? (unsigned)atoi(argv[5]) : 3;
        const unsigned shift = argc >= 7 ? (unsigned)atoi(argv[6]) : decim >= 16 ? (order == 3 ? 8u : 4u) : (order == 3 ? 3u : 2u);
        if (mhz < 2210.0 || mhz > 2790.0 || gain > 127) { printf("ERR LO 2210..2790 MHz, gain 0..127\n"); return; }
        const uint32_t fs = PDX_RX_FS_HZ / (decim ? decim : 16);
        const uint32_t n = (uint32_t)((uint64_t)ms * fs / 1000u);
        if (!rx_buf) rx_buf = heap_caps_malloc(RX_BUF_BYTES, MALLOC_CAP_SPIRAM);
        if (!rx_buf) { printf("ERR PSRAM memory\n"); return; }
        if (!n || 2u * n + 8192u > RX_BUF_BYTES) { printf("ERR duration: at most %u ms at %u S/s\n", (unsigned)(RX_BUF_BYTES / 2u * 1000u / fs), (unsigned)fs); return; }
        pdx_web_set_mode("reception");
        pdx_web_stop();
        pdx_web_mark_radio_dirty();
        const char *e = pdx_rx_start((uint32_t)(mhz * 1e6 + 0.5), gain);
        if (e) { printf("ERR RX %s\n", e); return; }
        printf("RXSTREAM LO %u Hz, %u ms at %u S/s (CIC%u /%u, shift %u)\n", (unsigned)pdx_rx_lo_hz(), ms, (unsigned)fs,
               order, decim, shift);
        fflush(stdout);
        con_wait_tx(pdMS_TO_TICKS(100));
        pdx_rx_stream_stats_t st;
        e = pdx_rx_stream((int8_t *)rx_buf, n, decim, order, shift, &st);
        if (e) {
            extern uint32_t rx_diag[12];
            printf("ERR %s | blocks done %u, max processing %u cycles | start %u wi %u wsw %u bank %u placeholder %u | words %08x %08x %08x %08x | index after %u | new bank placeholder %u\n", e,
                   (unsigned)(rx_diag[4] & 0xFFFFu), (unsigned)rx_diag[11], (unsigned)rx_diag[0], (unsigned)rx_diag[1], (unsigned)rx_diag[2], (unsigned)rx_diag[3], (unsigned)(rx_diag[4] >> 16), (unsigned)rx_diag[5],
                   (unsigned)rx_diag[6], (unsigned)rx_diag[7], (unsigned)rx_diag[8], (unsigned)rx_diag[9], (unsigned)rx_diag[10]);
            return;
        }
        rx_len = 2u * st.samples_out;
        rx_fs = fs;
        rx_board = true;
        rx_lo = pdx_rx_lo_hz();
        printf("RXSTREAM end: %u pairs read, %u samples, %.2f cycles/pair, engine beyond the reader %u times, "
               "rms %.1f, saturated %u, max delay %u pairs\n", (unsigned)st.pairs_in, (unsigned)st.samples_out,
               st.pairs_in ? (double)st.cycles / st.pairs_in : 0.0, (unsigned)st.overruns, (double)st.rms,
               (unsigned)st.clipped, (unsigned)st.max_lag);
        printf("RXSTREAM first samples (I,Q):");
        for (int k = 0; k < 24; k++) printf(" %d,%d", (int)(int8_t)rx_buf[1000 + 2 * k], (int)(int8_t)rx_buf[1001 + 2 * k]);
        printf("\n");

    } else if (!strcasecmp(argv[0], "RXBANK")) {             /* RXBANK <selection value> <us>: which banks the engine writes */
        extern void pdx_rx_banktest(uint32_t, uint32_t, uint32_t[4], uint32_t *, uint32_t *);
        if (argc < 3) { printf("ERR RXBANK <sel> <us>\n"); return; }
        pdx_web_stop();
        pdx_web_mark_radio_dirty();
        const char *e = pdx_rx_start(2375000000u, PDX_RX_GAIN_DEF);
        if (e) { printf("ERR RX %s\n", e); return; }
        uint32_t c[4], i0, i1;
        pdx_rx_banktest((uint32_t)atoi(argv[1]), (uint32_t)atoi(argv[2]), c, &i0, &i1);
        printf("RXBANK sel %s: written bank A(0x3FCC) %u, bank B(0x3FCD) %u, index %u -> %u\n", argv[1],
               (unsigned)c[1], (unsigned)c[2], (unsigned)(i0 & 16383u), (unsigned)(i1 & 16383u));
    } else if (!strcasecmp(argv[0], "RXSWITCH")) {           /* RXSWITCH <usA> <usB>: bank switch during the run */
        extern void pdx_rx_switchtest(uint32_t, uint32_t, uint32_t[8]);
        if (argc < 3) { printf("ERR RXSWITCH <usA> <usB>\n"); return; }
        pdx_web_stop();
        pdx_web_mark_radio_dirty();
        const char *e = pdx_rx_start(2375000000u, PDX_RX_GAIN_DEF);
        if (e) { printf("ERR RX %s\n", e); return; }
        uint32_t o[8];
        pdx_rx_switchtest((uint32_t)atoi(argv[1]), (uint32_t)atoi(argv[2]), o);
        printf("RXSWITCH index: before the switch %u, right after %u, after 5 us %u, at the end %u | A: %u pairs (from %u to %u) | "
               "B: %u pairs (from %u to %u)\n", (unsigned)(o[0] & 16383u), (unsigned)(o[1] & 16383u), (unsigned)(o[2] & 16383u),
               (unsigned)(o[3] & 16383u), (unsigned)(o[4] & 0xFFFFu), (unsigned)(o[4] >> 16), (unsigned)o[5],
               (unsigned)(o[6] & 0xFFFFu), (unsigned)(o[6] >> 16), (unsigned)o[7]);
    } else if (!strcasecmp(argv[0], "RXBENCH")) {            /* RXBENCH <decim> <order>: cycles per pair of the decimator */
        extern float pdx_rx_bench(unsigned, unsigned, uint32_t);
        if (argc < 3) { printf("ERR RXBENCH <decim 8|16> <order 2|3>\n"); return; }
        pdx_web_stop();
        printf("RXBENCH decim %s order %s: %.2f cycles/pair (limit 15.0 at 16 Msps)\n", argv[1], argv[2],
               (double)pdx_rx_bench((unsigned)atoi(argv[1]), (unsigned)atoi(argv[2]), 20));
    } else if (!strcasecmp(argv[0], "RXDUMP")) {             /* binary capture at 230400 baud, with CRC32 (at 460800 the CH340 loses bytes) */
        if (!rx_len) { printf("ERR no capture\n"); return; }
        const uint32_t crc = esp_rom_crc32_le(0, rx_buf, rx_len);
        printf("RXDUMP %u %08" PRIx32 " %u %u\n", (unsigned)rx_len, crc, (unsigned)rx_fs, (unsigned)rx_lo);
        fflush(stdout);
        con_wait_tx(pdMS_TO_TICKS(200));
        /* RXDUMP [first block] [number of blocks]: 4 KB blocks, each A5 5A, index (u32), length (u16),
         * data, CRC32 (u32): the PC requests only the damaged ones */
        const uint32_t nblk = (rx_len + 4095u) / 4096u;
        const uint32_t b0 = argc >= 2 ? (uint32_t)atoi(argv[1]) : 0, bn = argc >= 3 ? (uint32_t)atoi(argv[2]) : nblk;
        con_set_baud(230400);
        vTaskDelay(pdMS_TO_TICKS(800));                       /* the PC changes speed */
        for (uint32_t b = b0; b < b0 + bn && b < nblk; b++) {
            const uint32_t off = b * 4096u, k = rx_len - off < 4096u ? rx_len - off : 4096u;
            const uint32_t c = esp_rom_crc32_le(0, rx_buf + off, k);
            const uint8_t h[8] = {0xA5, 0x5A, (uint8_t)b, (uint8_t)(b >> 8), (uint8_t)(b >> 16), (uint8_t)(b >> 24),
                                  (uint8_t)k, (uint8_t)(k >> 8)};
            con_write((const char *)h, 8);
            con_write((const char *)rx_buf + off, k);
            con_write((const char *)&c, 4);
        }
        con_wait_tx(pdMS_TO_TICKS(120000));
        vTaskDelay(pdMS_TO_TICKS(300));
        con_set_baud(115200);
        vTaskDelay(pdMS_TO_TICKS(100));
        printf("\nRXDUMP end\n");

    } else if (!strcasecmp(argv[0], "RXBOARD")) {           /* test: the capture loaded with RXLOAD comes from the board */
        rx_board = true;
        printf("OK capture treated as from the board (decimator compensation)\n");
    } else if (!strcasecmp(argv[0], "REBOOTCFG")) {        /* test: software restart without TX (RTC and box are kept) */
        reboot_and_run("CONFIGMODE");
    } else if (!strcasecmp(argv[0], "CONFIGMODE")) {       /* after the restart at the end of a TX: configuration only */
        printf("OK configuration mode (clean radio, access point)\n");

    } else if (!strcasecmp(argv[0], "PARROTPAUSE")) {       /* cycle pause with the Parrot (after the restart) */
        const long s = argc >= 2 ? atol(argv[1]) : 0;
        if (s < 5 || s > 3600) { printf("ERR PARROTPAUSE <5..3600 s> [dry]\n"); return; }
        bool qsy = false;
        for (int i = 2; i < argc; i++) if (!strcasecmp(argv[i], "QSY")) qsy = true;
        bool dry = false;
        for (int i = 2; i < argc; i++) if (!strcasecmp(argv[i], "dry")) dry = true;
        if (dry) {                                           /* test: real listening, no restart and no TX */
            tele_qsy_window = qsy;
            const int r = parrot_listen((unsigned)s, cfg.parrot_stab);
            printf("PARROTPAUSE dry: after the pause %s\n", r > 0 ? "reply (PARROTREPLY ... BEACON)" : r == 0 ? "cycle resume (BEACON)" : "configuration (stopped)");
            return;
        }
        parrot_pause_run((uint32_t)s, qsy);

    } else if (!strcasecmp(argv[0], "TELEWIFI")) {          /* TELEWIFI <s>: WIFI SETUP from the remote control (after the restart) */
        const long s = argc >= 2 ? atol(argv[1]) : PDX_TELE_WIFI_S;
        if (s < 10 || s > 3600) { printf("ERR TELEWIFI <10..3600 s> [dry]\n"); return; }
        tele_wifi_run((uint32_t)s, argc >= 3 && !strcasecmp(argv[2], "dry"));

    } else if (!strcasecmp(argv[0], "TELEOFF")) {           /* BEACON OFF from the remote control (after the restart) */
        tele_off_run();

    } else if (!strcasecmp(argv[0], "TELEEXEC")) {
        /* test without RF: executes in RAM (does NOT save) the decision of the last PARROTDEC and says the next step */
        char l[160];
        tele_decision_line(l, sizeof(l));
        printf("%s\n", l);
        pdx_cfg_lock();
        const int nx = tele_execute(&cfg, false);
        pdx_cfg_unlock();
        static const char *const NAMES[] = TN_NAMES;
        printf("TELEEXEC next step: %s (not executed)\n", NAMES[nx >= 0 && nx <= TN_WIFI ? nx : 0]);
        pdx_cfg_print(&cfg);
        pdx_tele_print();

    } else if (!strcasecmp(argv[0], "PARROT") || !strcasecmp(argv[0], "PARROTDEC")) {
        /* PARROT <listen_s> <reply_s> [settling_s] [dry]: listens on the beacon frequency, captures 2 s,
         * decodes, then restarts and replies with QRZ and QRK in the overlay (dry: without TX).
         * PARROTDEC: only the decoding of the capture in memory (tests without RF). */
        const bool only_dec = !strcasecmp(argv[0], "PARROTDEC");
        const unsigned listen_s = !only_dec && argc >= 2 ? (unsigned)atoi(argv[1]) : 0;
        const unsigned reply_s = !only_dec && argc >= 3 ? (unsigned)atoi(argv[2]) : 60;
        const unsigned stab_s = !only_dec && argc >= 4 ? (unsigned)atoi(argv[3]) : 3;
        bool dry = false;
        for (int i = 1; i < argc; i++) if (!strcasecmp(argv[i], "dry")) dry = true;
        if (!only_dec && (listen_s < 5 || listen_s > 3600 || reply_s < 10 || reply_s > TX_MAX_S)) {
            printf("ERR PARROT <listen 5..3600 s> <reply 10..%u s> [settling s] [dry]\n", (unsigned)TX_MAX_S);
            return;
        }
        if (!parrot_bufs()) { printf("ERR memory\n"); return; }
        pdx_web_set_mode("Parrot: listening");
        pdx_web_stop();
        if (only_dec) {
            if (!rx_len) { printf("ERR no capture\n"); return; }
            tele_qsy_window = argc >= 2 && !strcasecmp(argv[1], "QSY");
            s2rx_env_t env = {rxdec_alloc, rxdec_free, rxdec_log, rxdec_ms, parrot_on_call, parrot_cst, PARROT_CST_MAX};
            s2rx_report_t rep;
            s2rx_set_board_capture(rx_board);
            s2rx_set_narrow(rx_board && rx_fs == 500000u);   /* narrow Parrot capture (shifted LO) */
            s2rx_run((const int8_t *)rx_buf, rx_len / 2u, (float)rx_fs, 0, &env, &rep, parrot_ts, RXDEC_TS_MAX, parrot_ok);
            pdx_led_idle();
            if (!rep.call[0]) { printf("PARROT no callsign read\n"); tele_analyse(rep.ts_packets); return; }
            parrot_store(&rep, capture_dbfs((const int8_t *)rx_buf, rx_len / 2u));
        } else if (parrot_listen(listen_s, stab_s) <= 0) {
            return;
        }
        if (only_dec || dry) { pdx_led_idle(); printf("PARROT %s: no TX\n", only_dec ? "decoding only" : "dry run"); return; }
        char c[32];
        snprintf(c, sizeof(c), "PARROTREPLY %u", reply_s);
        reboot_and_run(c);

    } else if (!strcasecmp(argv[0], "PARROTREPLY") || !strcasecmp(argv[0], "PARROTDUMP")) {
        /* PARROTREPLY <s>: reply on TX (bars + overlay with QRZ and QRK); PARROTDUMP <packets>: the same TS
         * in hexadecimal, without RF */
        if (!parrot_valid()) { printf("ERR no QSO in memory (PARROT or PARROTDEC)\n"); return; }
        const bool dump = !strcasecmp(argv[0], "PARROTDUMP");
        const uint32_t secs = argc >= 2 ? (uint32_t)atoi(argv[1]) : 60u;
        parrot_texts();
        pdx_live_cfg_t lc;
        live_cfg_from(&lc, PDX_LV_IMG, cfg.freq_khz, cfg.amp, cfg.fec);
        lc.bg = pdx_media_map(PDX_MEDIA_IMG_STD, NULL);              /* standard bars with the data in the overlay */
        /* remote control: command lines or page (HELP, QSY, STATUS, TEST) */
        static tele_texts_t tt;
        static char qrk_line[48];
        snprintf(qrk_line, sizeof(qrk_line), "QSO %s MER %.1fdB D%.1f %ukS", parrot.call, (double)parrot.mer,
                 (double)parrot.d, (unsigned)((parrot.sr + 500u) / 1000u));
        tele_reply_texts(&cfg, cfg.callsign, qrk_line, &tt);
        if (tt.page_n) { lc.page = (const char (*)[41])tt.page; lc.page_n = tt.page_n; }
        lc.cmd1 = tt.cmd1;
        lc.cmd2 = tt.cmd2;
        if (tt.page_n || tt.cmd1[0]) {
            for (int i = 0; i < tt.page_n; i++) printf("TELE page %d: %s\n", i, tt.page[i]);
            if (tt.cmd1[0]) printf("TELE reply: %s | %s\n", tt.cmd1, tt.cmd2);
        }
        if (!pdx_pip_valid() && !tt.page_n) printf("PARROT box missing or invalid after the restart\n");
        if (lc.bg && pdx_pip_valid() && !tt.page_n) {
            /* box of the received signal (H.264 image or constellation) at the bottom right, below the QRK band */
            static uint8_t *bgp;
            if (!bgp) bgp = heap_caps_malloc(PDX_IMG_BYTES, MALLOC_CAP_SPIRAM);
            if (bgp) {
                memcpy(bgp, lc.bg, PDX_IMG_BYTES);
                /* coordinates in the 16:9 320x180 frame, which is the central strip (rows 30..209) of the background */
                uint8_t *img = bgp + PDX_IMG_HDR + (size_t)PDX_SRC_Y0 * PDX_IMG_W * 2;
                const int pw = pdx_pip_w(), px = (PDX_CAM_W - pw - 8) & ~1, py = 60;
                pdx_pip_paste(img, PDX_CAM_W, PDX_CAM_H, px, py);
                /* label below the box, inside the image (border 8 px from the sides) */
                /* with the yellow command lines (y 144..176) the label goes inside the box, on the bottom edge */
                pdx_ovl_text(img, PDX_CAM_W, PDX_CAM_H, px + 2, tt.cmd1[0] ? py + pdx_pip_h() - 17 : py + pdx_pip_h() + 4,
                             pdx_pip_label(), 1);
                lc.bg = bgp;
                lc.pip_x = (int16_t)px;
                printf("PARROT box in the reply: %s %dx%d at x=%d\n", pdx_pip_label(), pw, pdx_pip_h(), px);
            }
        }
        lc.ovl_full = true;
        lc.qrk1 = parrot_l1;
        lc.qrk2 = parrot_l2;
        lc.qrk3 = parrot_l3;
        lc.qrk4 = parrot_l4;
        lc.provider = parrot_prov;
        /* the reply uses the symbol rate and the frame length of the received station (its receiver is already there),
         * from 40 to 500 kS; below 100 kS a still image without audio (live_tx) */
        { static const uint32_t SRS[] = {40000, 50000, 66666, 100000, 125000, 250000, 333000, 400000, 500000};
          const unsigned ns = sizeof(SRS) / sizeof(SRS[0]);
          uint32_t b = SRS[0];
          for (unsigned i = 0; i < ns; i++) if ((parrot.sr > SRS[i] ? parrot.sr - SRS[i] : SRS[i] - parrot.sr) < (parrot.sr > b ? parrot.sr - b : b - parrot.sr)) b = SRS[i];
          lc.sr = b;
          lc.shortf = parrot.shortf; }
        if (dump) {
            printf("PARROTDUMP %u packets\n", (unsigned)secs);
            const char *e = pdx_live_dump(&lc, secs);
            if (e) printf("ERR %s\n", e);
            return;
        }
        char fa[16];
        snprintf(fa, sizeof(fa), "%.3f", cfg.freq_khz / 1000.0);
        uint32_t fkhz;
        if (!tx_common(fa, lc.amp, secs, &fkhz)) return;
        lc.freq_khz = pdx_cfg_final_khz(&cfg, fkhz, NULL);
        printf("TX ON PARROT reply to %s for %u s: %s | %s\n", parrot.call, (unsigned)secs, parrot_l1, parrot_l2);
        tx_start_note();
        const char *why;
        const uint32_t ms = pdx_live_play(&lc, secs * 1000u, tx_stop_hw, &why);
        if (why) printf("ERR %s\n", why);
        /* PARROTREPLY <s> BEACON|TELE: reply given inside the beacon cycle (or in BEACON OFF); when the reply is complete
         * any remote control command is executed and it goes to the next step (the radio is already in the
         * modulator state); if the reply was stopped it goes to configuration as always, executing nothing */
        const bool in_cycle = argc >= 3 && (!strcasecmp(argv[2], "BEACON") || !strcasecmp(argv[2], "TELE") ||
                                            !strcasecmp(argv[2], "MUTE") || !strcasecmp(argv[2], "SLOT"));
        if (in_cycle && ms + 50u >= secs * 1000u) {
            discard_input();
            pdx_led_idle();
            if (tele_pending()) {
                printf("TX OFF after %u ms: executing the command\n", (unsigned)ms);
                pdx_cfg_lock();
                const int nx = tele_execute(&cfg, true);
                pdx_cfg_unlock();
                tele_next(nx);
                return;
            }
            tele_clear();
            printf("TX OFF after %u ms: the beacon cycle resumes\n", (unsigned)ms);
            if (!strcasecmp(argv[2], "TELE")) reboot_and_run("TELEOFF");
            if (!strcasecmp(argv[2], "MUTE")) reboot_and_run("MUTE");
            if (!strcasecmp(argv[2], "SLOT")) reboot_and_run("SLOTRUN");
            run_beacon();
            return;
        }
        if (tele_pending()) printf("TELE command NOT executed (reply stopped or outside the cycle)\n");
        tele_clear();
        tx_end_note(ms, true);

    } else if (!strcasecmp(argv[0], "RXLOAD")) {             /* RXLOAD <bytes> <fs>: capture from the PC into PSRAM (tests) */
        if (argc < 3) { printf("ERR RXLOAD <byte> <fs>\n"); return; }
        const uint32_t len = (uint32_t)atoi(argv[1]);
        if (!rx_buf) rx_buf = heap_caps_malloc(RX_BUF_BYTES, MALLOC_CAP_SPIRAM);
        if (!rx_buf || len > RX_BUF_BYTES) { printf("ERR memory or length\n"); return; }
        pdx_web_stop();
        printf("RXLOAD ready at 230400 baud\n");
        fflush(stdout);
        con_wait_tx(pdMS_TO_TICKS(200));
        con_set_baud(230400);
        static uint8_t *blk;
        if (!blk) blk = heap_caps_malloc(4096 + 12, MALLOC_CAP_SPIRAM);
        if (!blk) { printf("ERR memory\n"); return; }
        const uint32_t nblk = (len + 4095u) / 4096u;
        uint32_t got = 0;
        int64_t t_last = esp_timer_get_time();
        uint8_t *seen = calloc(nblk, 1);
        while (got < nblk && esp_timer_get_time() - t_last < 20000000) {
            /* looks for A5 5A, then header, data and CRC */
            uint8_t c;
            if (con_read(&c, 1, pdMS_TO_TICKS(100)) != 1 || c != 0xA5) continue;
            if (con_read(&c, 1, pdMS_TO_TICKS(100)) != 1 || c != 0x5A) continue;
            if (con_read(blk, 6, pdMS_TO_TICKS(200)) != 6) continue;
            const uint32_t idx = blk[0] | blk[1] << 8 | blk[2] << 16 | (uint32_t)blk[3] << 24, k = blk[4] | blk[5] << 8;
            if (idx >= nblk || k > 4096u) { const char n = 'N'; con_write(&n, 1); continue; }
            if (con_read(blk, k + 4u, pdMS_TO_TICKS(1000)) != (int)(k + 4u)) {
                const char n = 'N'; con_write(&n, 1); continue;
            }
            uint32_t crc;
            memcpy(&crc, blk + k, 4);
            if (esp_rom_crc32_le(0, blk, k) != crc) { const char n = 'N'; con_write(&n, 1); continue; }
            memcpy(rx_buf + idx * 4096u, blk, k);
            if (seen && !seen[idx]) { seen[idx] = 1; got++; }
            const char a = 'K';
            con_write(&a, 1);
            t_last = esp_timer_get_time();
        }
        free(seen);
        con_wait_tx(pdMS_TO_TICKS(200));
        vTaskDelay(pdMS_TO_TICKS(300));
        con_set_baud(115200);
        vTaskDelay(pdMS_TO_TICKS(100));
        if (got == nblk) { rx_len = len; rx_fs = (uint32_t)atoi(argv[2]); rx_board = false; }
        printf("\nRXLOAD end: %u/%u blocks%s\n", (unsigned)got, (unsigned)nblk, got == nblk ? "" : " (incomplete)");

    } else if (!strcasecmp(argv[0], "RXDEC")) {              /* RXDEC [SR]: DVB-S2 decoding of the capture in PSRAM */
        if (!rx_len) { printf("ERR no capture\n"); return; }
        static uint8_t *ts;
        static uint8_t *ok;
        if (!ok) ok = heap_caps_malloc(RXDEC_TS_MAX, MALLOC_CAP_SPIRAM);
        if (!ts) ts = heap_caps_malloc(188u * RXDEC_TS_MAX, MALLOC_CAP_SPIRAM);
        if (!ts || !ok) { printf("ERR memory\n"); return; }
        pdx_web_stop();
        s2rx_env_t env = {rxdec_alloc, rxdec_free, rxdec_log, rxdec_ms, NULL, NULL, 0};
        s2rx_report_t rep;
        printf("RXDEC %u samples at %u S/s, free PSRAM %u KB\n", (unsigned)(rx_len / 2u), (unsigned)rx_fs,
               (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024u));
        s2rx_set_board_capture(rx_board);
        s2rx_set_narrow(rx_board && rx_fs == 500000u);       /* narrow Parrot capture (shifted LO) */
        const uint32_t np = s2rx_run((const int8_t *)rx_buf, rx_len / 2u, (float)rx_fs, argc >= 2 ? (uint32_t)atoi(argv[1]) : 0u,
                                     &env, &rep, ts, RXDEC_TS_MAX, ok);
        printf("RXDEC result: detected %d SR %u freq %+.1f Hz MER %.1f dB D %.1f frame %d LDPC %d BB %d TS %u (bad %u) "
               "QRZ %s | time %u ms (front-end %u, lock %u, frame %u) free PSRAM %u KB\n", rep.detected,
               (unsigned)rep.sr, (double)rep.freq_hz, (double)rep.mer_db, (double)rep.d_margin_db, rep.frames, rep.ldpc_ok,
               rep.bb_ok, (unsigned)np, (unsigned)rep.ts_crc_bad, rep.call[0] ? rep.call : "-", (unsigned)rep.ms_total,
               (unsigned)rep.ms_front, (unsigned)rep.ms_sync, (unsigned)rep.ms_frames,
               (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024u));
    } else if (!strcasecmp(argv[0], "TONEDEC")) {            /* TONEDEC: tones in the audio of the last decoded TS */
        if (!parrot_np) { printf("ERR no TS decoded (first PARROTDEC after RXLOAD)\n"); return; }
        tele_analyse(parrot_np);

    } else if (!strcasecmp(argv[0], "TONETEST")) {
        /* TONETEST <ch> <dBFS per tone> [seconds] [noise dBFS rms]: synthetic tones at 48 kHz into the decimator and the
         * firmware recognizer (test of the C code without AAC) */
        const int ch = argc >= 2 ? atoi(argv[1]) : 0;
        const float lev = argc >= 3 ? (float)atof(argv[2]) : -24.0f;
        const float secs = argc >= 4 ? (float)atof(argv[3]) : 1.9f;
        const float noise = argc >= 5 ? (float)atof(argv[4]) : -200.0f;
        int a, b;
        st_channel_tones(ch, &a, &b);
        if (a < 0 || secs < 0.2f || secs > 4.0f) { printf("ERR TONETEST <0..20> <dBFS> [0.2..4 s] [noise dBFS]\n"); return; }
        st_decim_t *d = heap_caps_malloc(sizeof(st_decim_t), MALLOC_CAP_SPIRAM);
        if (!d || !st_decim_init(d, 48000)) { free(d); printf("ERR memory\n"); return; }
        const int64_t t0 = esp_timer_get_time();
        const float amp = powf(10.0f, lev / 20.0f), namp = powf(10.0f, noise / 20.0f) * 1.7320508f;
        const uint32_t n = (uint32_t)(secs * 48000.0f);
        uint32_t seed = 12345;
        static float buf[256];
        float pa = 0, pb = 0;
        const float wa = 2.0f * (float)M_PI * st_tones_hz[a] / 48000.0f, wb = 2.0f * (float)M_PI * st_tones_hz[b] / 48000.0f;
        for (uint32_t i = 0; i < n; i += 256) {
            const uint32_t k = n - i < 256 ? n - i : 256;
            for (uint32_t j = 0; j < k; j++) {
                seed = seed * 1664525u + 1013904223u;
                const float w = ((float)(seed >> 8) / 8388608.0f - 1.0f) * namp;   /* uniform, rms = namp/sqrt(3) */
                buf[j] = amp * (sinf(pa) + sinf(pb + 1.0f)) + w;                  /* incremental phase: no double */
                pa += wa; if (pa > 2.0f * (float)M_PI) pa -= 2.0f * (float)M_PI;
                pb += wb; if (pb > 2.0f * (float)M_PI) pb -= 2.0f * (float)M_PI;
            }
            st_decim_push(d, buf, k);
        }
        const int64_t t1 = esp_timer_get_time();
        st_result_t r;
        st_detect(d->low, d->nlow, d->fs_low, &r);
        const int64_t t2 = esp_timer_get_time();
        printf("TONETEST CH%02d %.0f dBFS %.1f s noise %.0f dBFS -> %s%02d (%s) S/N %.1f/%.1f dB levels %.2f/%.2f dBFS "
               "half %.1f/%.1f | %u samples at %.1f Hz, decimator %u ms, recognizer %u ms\n",
               ch, (double)lev, (double)secs, (double)noise, r.channel >= 0 ? "CH" : "none ", r.channel >= 0 ? r.channel : 0,
               r.reason, (double)r.snr_db[a], (double)r.snr_db[b], (double)r.level_dbfs[a], (double)r.level_dbfs[b],
               (double)r.half_db[0], (double)r.half_db[1], (unsigned)d->nlow, (double)d->fs_low,
               (unsigned)((t1 - t0) / 1000), (unsigned)((t2 - t1) / 1000));
        printf("TONETEST S/N 7 tones:");
        for (int t = 0; t < ST_NTONES; t++) printf(" %.1f", (double)r.snr_db[t]);
        printf("\n");
        free(d);

    } else if (!strcasecmp(argv[0], "LEDTEST")) {            /* LED traffic light without RF: green, yellow, red at 3 levels */
        printf("LED steady green (RX) for 3 s\n"); fflush(stdout);
        pdx_led_rx();
        vTaskDelay(pdMS_TO_TICKS(3000));
        printf("LED steady yellow (idle) for 3 s\n"); fflush(stdout);
        pdx_led_idle();
        vTaskDelay(pdMS_TO_TICKS(3000));
        static const int lv[3] = {-40, -20, -5};
        for (int i = 0; i < 3; i++) {
            printf("LED blinking red (TX at %d dB) for 4 s\n", lv[i]); fflush(stdout);
            pdx_led_tx(lv[i]);
            vTaskDelay(pdMS_TO_TICKS(4000));
        }
        pdx_led_idle();
        printf("OK LED idle again (yellow)\n");

    } else if (!strcasecmp(argv[0], "S2TEST")) {             /* DVB-S2 encoder of the firmware against the one on the PC */
        pdx_s2_selftest();

    } else if (!strcasecmp(argv[0], "HEAPS")) {              /* diagnosis: heap regions (the DAC bank must stay out of them) */
        heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);
        heap_caps_print_heap_info(MALLOC_CAP_SPIRAM);

    } else if (!strcasecmp(argv[0], "CONFIG")) {
        pdx_cfg_print(&cfg);
        pdx_tele_print();
        pdx_seq_print();
        pdx_xtal_print();

    } else if (!strcasecmp(argv[0], "XTAL")) {               /* XTAL = crystal correction; keys with SET (xtal, xtalp0...) */
        pdx_xtal_print();

    } else if (!strcasecmp(argv[0], "SEQ")) {                /* SEQ = relay sequencer; keys with SET (seq, seqen1, seqd1...) */
        pdx_seq_print();

    } else if (!strcasecmp(argv[0], "SEQTEST")) {            /* SEQTEST [cycles] [ms]: TX/RX of the relays WITHOUT RF, bench test */
        const int nc = argc >= 2 ? atoi(argv[1]) : 1, ms = argc >= 3 ? atoi(argv[2]) : 2000;
        if (!pdx_seq.on) { printf("ERR sequencer off (SET seq on)\n"); return; }
        if (nc < 1 || nc > 50 || ms < 100 || ms > 20000) { printf("ERR SEQTEST [1..50] [100..20000 ms]\n"); return; }
        for (int i = 0; i < nc && !stop_requested(); i++) {
            int64_t t0 = esp_timer_get_time();
            pdx_seq_tx();
            printf("SEQTEST %d TX in %lld ms\n", i + 1, (long long)((esp_timer_get_time() - t0) / 1000));
            pdx_seq_print();
            vTaskDelay(pdMS_TO_TICKS(ms));
            t0 = esp_timer_get_time();
            pdx_seq_rx_now();
            printf("SEQTEST %d RX in %lld ms\n", i + 1, (long long)((esp_timer_get_time() - t0) / 1000));
            pdx_seq_print();
            vTaskDelay(pdMS_TO_TICKS(ms));
        }
        discard_input();

    } else if (!strcasecmp(argv[0], "TELE")) {               /* TELE = remote control; keys with SET (tele, tch5, tcall0...) */
        pdx_tele_print();

    } else if (!strcasecmp(argv[0], "TELESAFE")) {           /* the applied configuration becomes the "safe" one */
        pdx_cfg_lock();
        const bool ok = pdx_tele_safe_store(&cfg);
        pdx_cfg_unlock();
        printf(ok ? "OK safe configuration saved\n" : "ERR saving\n");

    } else if (!strcasecmp(argv[0], "SET")) {                /* SET <key> <value>  (then SAVE to save) */
        /* the new keys (wired network name) may have spaces in the value: the rest of the line is taken */
        const char *ext_val = argc >= 3 ? argv[2] : "";
        if (argc >= 3 && pdx_ext_key(argv[1])) {
            const char *p = current_line;
            for (int w = 0; w < 2; w++) { while (*p == ' ' || *p == '\t') p++; while (*p && *p != ' ' && *p != '\t') p++; }
            while (*p == ' ' || *p == '\t') p++;
            ext_val = p;
        } else if (argc != 3) { printf("ERR SET <key> <value>\n"); return; }
        pdx_cfg_lock();
        const bool tk = pdx_tele_key(argv[1]), sk = pdx_seq_key(argv[1]), xk = pdx_xtal_key(argv[1]), ek = pdx_ext_key(argv[1]);
        const char *why = xk ? pdx_xtal_set(argv[1], argv[2]) : sk ? pdx_seq_set(argv[1], argv[2])
                        : tk ? pdx_tele_set(argv[1], argv[2]) : ek ? pdx_ext_set(argv[1], ext_val)
                        : pdx_cfg_set(&cfg, argv[1], argv[2]);
        pdx_cfg_unlock();
        if (why) { printf("ERR %s\n", why); return; }
        printf("OK ");
        if (xk) pdx_xtal_print(); else if (sk) pdx_seq_print(); else if (tk) pdx_tele_print(); else if (ek) pdx_ext_print(); else pdx_cfg_print(&cfg);

    } else if (!strcasecmp(argv[0], "SAVE")) {
        pdx_cfg_lock();
        const bool saved = pdx_cfg_save(&cfg) && pdx_tele_save() && pdx_seq_save() && pdx_xtal_save() && pdx_ext_save();
        pdx_cfg_unlock();
        printf(saved ? "OK configuration saved\n" : "ERR saving\n");
        if (saved) pdx_led_confirm();                         /* slow yellow: confirmation */

    } else if (!strcasecmp(argv[0], "DEFAULTS")) {
        pdx_cfg_defaults(&cfg);
        printf("OK default values (SAVE to keep them) ");
        pdx_cfg_print(&cfg);

    } else if (!strcasecmp(argv[0], "BEACON")) {
        run_beacon();

    } else if (!strcasecmp(argv[0], "WIFI")) {              /* WIFI ON|OFF: configuration access point */
        if (argc == 2 && !strcasecmp(argv[1], "OFF")) pdx_web_stop();
        else if (argc == 2 && !strcasecmp(argv[1], "ON")) pdx_web_start();
        else printf("ERR WIFI ON|OFF\n");

    } else if (!strcasecmp(argv[0], "CAMBENCH")) {           /* CAMBENCH <w> <h> <frames> <kbps> <fps> */
        if (argc != 6) { printf("ERR arguments\n"); return; }
        const int frames = atoi(argv[3]);
        if (frames < 1 || frames > 1000) { printf("ERR frames 1..1000\n"); return; }
        pdx_cam_bench(atoi(argv[1]), atoi(argv[2]), frames, atoi(argv[4]), atoi(argv[5]));

    } else if (!strcasecmp(argv[0], "SDINFO")) {             /* microSD: card, space, .bin files in /beacon (read only) */
        pdx_sd_print();
        if (pdx_ext.sd_n) printf("SD next in the playlist: %s\n", pdx_sd_next_name());

    } else if (!strcasecmp(argv[0], "SDLOAD")) {             /* SDLOAD <file.bin>: read into PSRAM and verify (no RF) */
        if (argc != 2) { printf("ERR SDLOAD <file.bin>\n"); return; }
        uint32_t sz;
        char d[96];
        const int64_t t0 = esp_timer_get_time();
        const uint8_t *es = pdx_sd_load(argv[1], &sz, d, sizeof(d));
        if (es) printf("OK %s %u byte in %u ms: %s\n", argv[1], (unsigned)sz, (unsigned)((esp_timer_get_time() - t0) / 1000), d);
        else printf("ERR %s\n", d);

    } else if (!strcasecmp(argv[0], "EXT")) {
        pdx_ext_print();

    } else if (!strcasecmp(argv[0], "TIME")) {               /* time, source and GPS */
        char t[24];
        pdx_time_fmt(t, sizeof(t));
        pdx_gps_t g;
        pdx_gps_get(&g);
        printf("TIME %s UTC, source %s, last synchronization %d s ago\n", t, pdx_time_src_name(), (int)pdx_time_age_s());
        printf("GPS %s | sentences %u (bad %u) | %s | satellites %d | %.5f %.5f | locator %s\n",
               pdx_ext.gps_on ? "on" : "off", (unsigned)g.sentences, (unsigned)g.bad,
               g.fix ? "valid position" : "no position", g.sats, g.fix ? g.lat : 0.0, g.fix ? g.lon : 0.0,
               g.fix ? g.loc : "-");

    } else if (!strcasecmp(argv[0], "TIMESET")) {            /* TIMESET <unix ms>: time set by hand (tests, PC without GPS) */
        if (argc != 2 || atoll(argv[1]) < 1767225600000LL) { printf("ERR TIMESET <ms since 1970, UTC>\n"); return; }
        pdx_time_set(atoll(argv[1]) * 1000, esp_timer_get_time(), PDX_TSRC_WEB);
        char t[24];
        pdx_time_fmt(t, sizeof(t));
        printf("OK time %s UTC\n", t);

    } else if (!strcasecmp(argv[0], "SLOTINFO")) {           /* what the slots would do now (no RF) */
        slot_run(true);

    } else if (!strcasecmp(argv[0], "SLOTRUN")) {            /* synchronized slots (after the restart) */
        slot_run(false);

    } else if (!strcasecmp(argv[0], "MUTE")) {               /* Mute Parrot (after the restart) */
        mute_run();

    } else if (!strcasecmp(argv[0], "NETPAUSE")) {           /* NETPAUSE <s>: pause with the wired network (after the restart) */
        const long s = argc >= 2 ? atol(argv[1]) : 0;
        if (s < 5 || s > 3600) { printf("ERR NETPAUSE <5..3600 s>\n"); return; }
        net_pause_run((uint32_t)s);

    } else if (!strcasecmp(argv[0], "QSOLOG")) {
        if (argc == 2 && !strcasecmp(argv[1], "CLEAR")) printf(qso_log_clear() ? "OK log cleared\n" : "ERR NVS\n");
        else qso_log_print();

    } else if (!strcasecmp(argv[0], "QSOTEST")) {            /* QSOTEST <from> <MER> <provider...>: simulated RX, no RF */
        if (argc < 4) { printf("ERR QSOTEST <from> <MER> <SDT provider>\n"); return; }
        const char *pv = current_line;                    /* the provider is the rest of the line after three words */
        for (int w = 0; w < 3; w++) { while (*pv == ' ' || *pv == '\t') pv++; while (*pv && *pv != ' ' && *pv != '\t') pv++; }
        while (*pv == ' ' || *pv == '\t') pv++;
        qso_rx(cfg.callsign, argv[1], pv, (float)atof(argv[2]), pdx_ext.qso_tries);
        char q[96];
        qso_state_text(q, sizeof(q));
        printf("QSOTEST state: %s\n", q);

    } else if (!strcasecmp(argv[0], "QSOTX")) {              /* QSOTX: what the next slot would transmit (no RF) */
        qso_msg_t m;
        if (qso_tx(cfg.locator, pdx_ext.qso_mode == PDX_QSO_CQ, pdx_ext.qso_cq_every, &m)) {
            char t[48];
            qso_format(&m, t, sizeof(t));
            printf("QSOTX \"%s\" (service %s)\n", t, cfg.callsign);
        } else printf("QSOTX no message: normal beacon\n");

    } else if (!strcasecmp(argv[0], "QSORESET")) {
        qso_reset();
        printf("OK automatic QSO idle\n");

    } else if (!strcasecmp(argv[0], "SDFORMAT")) {           /* SDFORMAT CONFERMO: FAT32 + /beacon (erases everything) */
        if (argc != 2 || strcmp(argv[1], "CONFERMO")) {
            printf("ERR formatting erases the whole microSD: SDFORMAT CONFERMO\n");
            return;
        }
        printf("SD FAT32 formatting in progress (a few seconds)...\n");
        fflush(stdout);
        const char *why = pdx_sd_format();
        if (why) printf("SD ERR %s\n", why);
        else { printf("OK SD formatted FAT32, /beacon folder created\n"); pdx_sd_print(); }

    } else {
        printf("ERR unknown command\n");
    }
}

/* automatic start: only if AUTO = ON, after boot_wait_s seconds in which a key or BOOT cancels it */
static void autostart(void)
{
    if (!cfg.auto_tx) {
        printf("AUTO TX OFF: no transmission until a command arrives (BEACON to start)\n");
        return;
    }
    printf("AUTO TX ON: start in %u s. A key, the BOOT button or opening the web page cancel it.\n",
           cfg.boot_wait_s);
    pdx_web_set_mode("AUTO TX waiting");
    pdx_web_start();
    for (int s = cfg.boot_wait_s; s > 0; s--) {
        if (s % 5 == 0 || s <= 3) { printf("AUTO TX in %d s\n", s); fflush(stdout); }
        for (int k = 0; k < 20; k++) {
            if (pdx_web_take_start_request()) break;      /* START from the page: at once */
            if (stop_requested() || pdx_web_seen_client()) {
                while (gpio_get_level(BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(20));
                discard_input();
                printf("AUTO TX cancelled: configuration mode\n");
                pdx_web_set_mode("configuration");
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    run_beacon();
}

void app_main(void)
{
    pdx_seq_early_init();                          /* station relays: outputs low (RX) before anything else */
    con_init();
    gpio_config_t boot_pin = {.pin_bit_mask = 1ull << BOOT_GPIO, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&boot_pin);
    printf("\n=== ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - %s ===\n", FW_VERSION);
    pdx_rf_init();
    printf("PHY ready, LO %.3f Hz\n", pdx_rf_lo_hz());
    printf(pdx_cfg_load(&cfg) ? "configuration loaded\n" : "no saved configuration: default values\n");
    pdx_cfg_print(&cfg);
    if (!pdx_tele_load()) printf("remote control: no saved configuration, default values\n");
    pdx_tele_print();
    if (!pdx_seq_load()) printf("sequencer: no saved configuration, default values (off)\n");
    pdx_seq_print();
    pdx_web_init(&cfg, FW_VERSION);
    pdx_led_set_mode(cfg.led);
    pdx_led_init();
    pdx_temp_init();
    if (!pdx_xtal_load()) printf("crystal: no saved correction (off)\n");
    pdx_xtal_print();
    if (!pdx_ext_load()) printf("30/11 functions: no saved configuration, default values\n");
    pdx_ext_print();
    pdx_time_init();
    qso_boot();
    if (pdx_ext.gps_on && !pdx_gps_start(pdx_ext.gps_pin)) printf("GPS ERR UART1 on GPIO%u\n", pdx_ext.gps_pin);
    pdx_web_extra_status = extra_json;
    pdx_rf_cw_tick = cw_tick;
    tele_rt_boot(esp_reset_reason() == ESP_RST_SW);
    char pending[128];
    if (take_pending(pending, sizeof(pending))) {
        printf("command after the restart: %s\n", pending);
        pdx_cfg_print(&cfg);
        handle(pending);                            /* TX with the radio never switched to AP mode */
    } else {
        autostart();
    }
    pdx_web_start();

    char line[128];
    size_t used = 0;
    for (;;) {
        uint8_t c;
        if (pdx_web_take_start_request()) {         /* START BEACON from the web page */
            run_beacon();
            used = 0;
        }
        if (con_read(&c, 1, pdMS_TO_TICKS(50)) != 1) continue;
        if (c == '\r') continue;
        if (c != '\n') {
            if (used < sizeof(line) - 1) line[used++] = (char)c;
            continue;
        }
        line[used] = 0;
        used = 0;
        handle(line);
        fflush(stdout);
    }
}

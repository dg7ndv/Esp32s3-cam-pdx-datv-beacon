/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * WS2812 RGB LED with the RMT peripheral, traffic-light style (see led_status.h).
 * The TX blinking is done by the RMT in a continuous hardware loop (loop_count = -1): the sequence
 * "reset pause, red, pause, off, pause" sits entirely in the channel memory and repeats without CPU, so it
 * continues even with the interrupts of core 0 disabled during the TX. */
#include <stdint.h>
#include <string.h>
#include "led_status.h"

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#if CONFIG_PDX_BOARD_XIAO_S3
#define MONO 1
#define RES_HZ   1000000u            /* LED a un colore: 1 us per tick, mezzo simbolo fino a 32 ms */
#else
#define MONO 0
#define RES_HZ   2500000u            /* 0,4 us per tick: WS2812 bit 0 = 1+2 tick, bit 1 = 2+1 tick (valori nominali) */
#endif
#define MEM_SYM  96u                 /* due blocchi da 48 simboli: tutta la sequenza del lampeggio */
#define LOW_MAX  32767u              /* durata massima di metà simbolo, in tick */

static rmt_channel_handle_t chan;
static rmt_encoder_handle_t enc;
static int led_mode;
static rmt_symbol_word_t pat[MEM_SYM];
static int last_kind;                /* 0 steady, 1 blinking */
static uint8_t last_rgb[3];
static uint32_t last_half_ms;
static SemaphoreHandle_t mtx;
static esp_timer_handle_t tmr;
static void ovl_end(void *arg);

void pdx_led_init(void)
{
    if (chan) return;
    const rmt_tx_channel_config_t cc = {
        .gpio_num = PDX_LED_GPIO, .clk_src = RMT_CLK_SRC_DEFAULT, .resolution_hz = RES_HZ,
        .mem_block_symbols = MEM_SYM, .trans_queue_depth = 2, .flags.invert_out = MONO,   /* XIAO: acceso a 0 */
    };
    const rmt_copy_encoder_config_t ec = {};
    if (rmt_new_tx_channel(&cc, &chan) != ESP_OK || rmt_new_copy_encoder(&ec, &enc) != ESP_OK ||
        rmt_enable(chan) != ESP_OK) {
        chan = NULL;
        return;
    }
    mtx = xSemaphoreCreateMutex();
    const esp_timer_create_args_t ta = {.callback = ovl_end, .name = "led"};
    if (esp_timer_create(&ta, &tmr) != ESP_OK) tmr = NULL;
    pdx_led_idle();
}

/* colour with the mode applied (minimum: strongest channel at 2 out of 255; off: black) */
static void apply_mode(uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (led_mode == PDX_LED_OFF) {
        *r = *g = *b = 0;
    } else if (led_mode == PDX_LED_MIN) {
        const int mx = *r > *g ? (*r > *b ? *r : *b) : (*g > *b ? *g : *b);
        if (mx > 2) {
            *r = (uint8_t)((*r * 2 + mx / 2) / mx);
            *g = (uint8_t)((*g * 2 + mx / 2) / mx);
            *b = (uint8_t)((*b * 2 + mx / 2) / mx);
        }
    }
}

static unsigned put_low(unsigned n, uint32_t ticks)                 /* pause at low level, in pieces of 2 x 32767 */
{
    while (ticks && n < MEM_SYM) {
        const uint32_t a = ticks > LOW_MAX ? LOW_MAX : ticks;
        ticks -= a;
        const uint32_t b = ticks > LOW_MAX ? LOW_MAX : ticks;
        ticks -= b;
        pat[n++] = (rmt_symbol_word_t){.level0 = 0, .duration0 = a, .level1 = 0, .duration1 = b ? b : 1};
    }
    return n;
}

static unsigned put_rgb(unsigned n, uint8_t r, uint8_t g, uint8_t b)  /* 24 bits, order G R B, MSB first */
{
    const uint32_t v = (uint32_t)g << 16 | (uint32_t)r << 8 | b;
    for (int i = 23; i >= 0 && n < MEM_SYM; i--)
        pat[n++] = (v >> i) & 1u ? (rmt_symbol_word_t){.level0 = 1, .duration0 = 2, .level1 = 0, .duration1 = 1}
                                 : (rmt_symbol_word_t){.level0 = 1, .duration0 = 1, .level1 = 0, .duration1 = 2};
    return n;
}

/* stops any cycle in progress and sends the new sequence */
static void send(unsigned n, bool loop)
{
    if (!chan || !n) return;
    rmt_disable(chan);                                   /* also interrupts the infinite loop */
    rmt_enable(chan);
    const rmt_transmit_config_t tc = {.loop_count = loop ? -1 : 0};
    rmt_transmit(chan, enc, pat, n * sizeof(rmt_symbol_word_t), &tc);
    if (!loop) rmt_tx_wait_all_done(chan, 50);           /* the LED must be updated before the TX */
}

#if MONO
/* livello fisso per "ticks", a pezzi da 2 x 32767 (come put_low) */
static unsigned put_level(unsigned n, unsigned lvl, uint32_t ticks)
{
    while (ticks && n < MEM_SYM) {
        const uint32_t a = ticks > LOW_MAX ? LOW_MAX : ticks;
        ticks -= a;
        const uint32_t b = ticks > LOW_MAX ? LOW_MAX : ticks;
        ticks -= b;
        pat[n++] = (rmt_symbol_word_t){.level0 = lvl, .duration0 = a, .level1 = lvl, .duration1 = b ? b : 1};
    }
    return n;
}

/* ciclo acceso on_ms / spento off_ms (off_ms = 0: fisso); colore nero o modo spento = LED spento, minimo = lampi da 20 ms
 * con lo stesso ritmo */
static void show_mono(uint8_t r, uint8_t g, uint8_t b, uint32_t on_ms, uint32_t off_ms)
{
    const uint32_t period = off_ms ? on_ms + off_ms : 300;  /* fisso: nel modo minimo lampi da 20 ms ogni 0,3 s */
    uint32_t on = led_mode != PDX_LED_OFF && (r | g | b) ? on_ms : 0;
    if (!off_ms && on) on = period;
    if (led_mode == PDX_LED_MIN && on > 20) on = 20;
    unsigned n = put_level(0, 1, on * (RES_HZ / 1000u));
    n = put_level(n, 0, (period - on) * (RES_HZ / 1000u));
    send(n, true);
}
#endif

static void show_fixed(void)
{
#if MONO
    /* attesa (giallo): un lampo breve ogni 2 s; gli altri colori fissi (RX verde): acceso */
    if (last_rgb[0] == 77 && last_rgb[1] == 60) show_mono(1, 1, 1, 60, 1940);
    else show_mono(last_rgb[0], last_rgb[1], last_rgb[2], 300, 0);
    return;
#endif
    uint8_t r = last_rgb[0], g = last_rgb[1], b = last_rgb[2];
    apply_mode(&r, &g, &b);
    unsigned n = put_low(0, 750);                        /* 300 us di reset */
    n = put_rgb(n, r, g, b);
    n = put_low(n, 750);
    send(n, false);
}

static void show_blink(void)
{
#if MONO
    show_mono(last_rgb[0], last_rgb[1], last_rgb[2], last_half_ms, last_half_ms);
    return;
#endif
    uint8_t r = last_rgb[0], g = last_rgb[1], b = last_rgb[2];
    apply_mode(&r, &g, &b);
    const uint32_t half = last_half_ms * (RES_HZ / 1000u);
    unsigned n = put_low(0, 750);
    n = put_rgb(n, r, g, b);                             /* on */
    n = put_low(n, half);
    n = put_rgb(n, 0, 0, 0);                             /* off */
    n = put_low(n, half);
    send(n, true);
}

/* ---- short notices on top of the idle state (06/11): slow yellow = parameters applied / saved,
 * fast green = activity on the serial port or on the web. Then back to the base state. Never during TX or RX. */
static int ovl_kind;                 /* 0 none, 1 confirmation, 2 activity */
static void lock(void) { if (mtx) xSemaphoreTake(mtx, portMAX_DELAY); }
static void unlock(void) { if (mtx) xSemaphoreGive(mtx); }

static void show_base(void) { if (last_kind) show_blink(); else show_fixed(); }

static void show_pattern(uint8_t r, uint8_t g, uint8_t b, uint32_t half_ms)
{
#if MONO
    show_mono(r, g, b, half_ms, half_ms);
    return;
#endif
    apply_mode(&r, &g, &b);
    const uint32_t half = half_ms * (RES_HZ / 1000u);
    unsigned n = put_low(0, 750);
    n = put_rgb(n, r, g, b);
    n = put_low(n, half);
    n = put_rgb(n, 0, 0, 0);
    n = put_low(n, half);
    send(n, true);
}

static void ovl_end(void *arg)
{
    (void)arg;
    lock();
    if (ovl_kind) { ovl_kind = 0; show_base(); }
    unlock();
}

static void notify(int kind, uint32_t dur_ms)
{
    if (!chan || !mtx) return;
    lock();
    if (last_kind == 0 && last_rgb[1] != 128 && !(kind == 2 && ovl_kind == 1)) {   /* only when idle; the confirmation wins */
        if (ovl_kind != kind) {
            if (kind == 1) show_pattern(128, 100, 0, 500);                /* yellow, 1 Hz */
            else show_pattern(0, 128, 0, 60);                            /* verde, ~8 Hz */
            ovl_kind = kind;
        }
        esp_timer_stop(tmr);
        esp_timer_start_once(tmr, (uint64_t)dur_ms * 1000u);
    }
    unlock();
}

void pdx_led_confirm(void) { notify(1, 3000); }
void pdx_led_activity(void) { notify(2, 400); }

static void set_base(void)                                /* new state: cancels the notice in progress */
{
    if (tmr) esp_timer_stop(tmr);
    ovl_kind = 0;
}

void pdx_led_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    lock();
    set_base();
    last_rgb[0] = r; last_rgb[1] = g; last_rgb[2] = b;
    last_kind = 0;
    show_fixed();
    unlock();
}

void pdx_led_idle(void) { pdx_led_rgb(77, 60, 0); }                  /* idle: steady yellow at 30% (user, 04/11) */
void pdx_led_rx(void) { pdx_led_rgb(0, 128, 0); }                     /* reception: steady green at 50% */

void pdx_led_tx(double level_db)
{
    /* TX: red at 50% blinking, faster with more power: from 1 Hz at PDX_LED_DB_MIN up to 5 Hz at PDX_LED_DB_MAX */
    double t = (level_db - PDX_LED_DB_MIN) / (PDX_LED_DB_MAX - PDX_LED_DB_MIN);
    t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
    const double hz = 1.0 + 4.0 * t;
    lock();
    set_base();
    last_half_ms = (uint32_t)(500.0 / hz + 0.5);
    last_rgb[0] = 128; last_rgb[1] = 0; last_rgb[2] = 0;
    last_kind = 1;
    show_blink();
    unlock();
}

/* callsign acquired by the Parrot (06/11): green at 50% blinking fast (~8 Hz) from the moment the callsign
 * is read from the SDT (halfway through decoding) until the reply TX (red). Yellow remains only for idle. */
void pdx_led_qso(void)
{
    lock();
    set_base();
    last_half_ms = 60;
    last_rgb[0] = 0; last_rgb[1] = 128; last_rgb[2] = 0;
    last_kind = 1;
    show_blink();
    unlock();
}

void pdx_led_set_mode(int mode)
{
    lock();
    led_mode = mode;
    set_base();
    show_base();
    unlock();
}

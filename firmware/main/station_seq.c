/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Station sequencer: see station_seq.h. */
#include "station_seq.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"

#define NVS_NS  "beacon"
#define NVS_KEY "seq"

#if CONFIG_PDX_BOARD_XIAO_S3
/* XIAO ESP32S3: D0 D1 D3 D4 D5 (GPIO3 = D2 is a strapping pin) [TO BE VERIFIED on the board] */
static const gpio_num_t PIN[PDX_SEQ_N] = {GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6};
#else
/* ESP32-S3-CAM (GOOUUU V1.5): right-hand connector, free, not strapping pins; GND at the end of the same connector */
static const gpio_num_t PIN[PDX_SEQ_N] = {GPIO_NUM_1, GPIO_NUM_42, GPIO_NUM_41, GPIO_NUM_47, GPIO_NUM_21};
#endif
static const char *const NAME[PDX_SEQ_N] = {"PTT IN", "PTT OUT", "PREAMP 1", "PREAMP 2", "EXTRA"};

enum { K1, K2, K3, K4, K5 };

pdx_seq_t pdx_seq;
static SemaphoreHandle_t mtx;
static esp_timer_handle_t hang_timer;
static TaskHandle_t task;
static volatile bool st_tx;                /* current state of the outputs: true = TX */
static volatile bool in_tx;                /* the RF is on (between pdx_seq_tx and pdx_seq_tx_end) */
static volatile uint32_t gen;              /* changes at every TX end: an old return to RX is no longer valid */
static uint8_t out;                        /* current levels */

static bool used(int k) { return pdx_seq.on && (pdx_seq.en >> k & 1u); }
static bool k5_tx(void) { return used(K5) && pdx_seq.k5_mode == PDX_SEQ_K5_TX; }
static bool k5_rx(void) { return used(K5) && pdx_seq.k5_mode == PDX_SEQ_K5_RX; }

static void put(int k, bool on)
{
    gpio_set_level(PIN[k], on ? 1 : 0);
    if (on) out |= (uint8_t)(1u << k); else out &= (uint8_t)~(1u << k);
}

static void wait_ms(unsigned ms, bool busy)
{
    if (!ms) return;
    if (busy) esp_rom_delay_us(ms * 1000u);
    else vTaskDelay(pdMS_TO_TICKS(ms));
}

/* static RX state: K1 K2 and K5 (TX mode) at rest, preamplifiers (and K5 in RX mode) on if used */
static void rx_static(void)
{
    put(K1, false); put(K2, false);
    if (!k5_rx()) put(K5, false);
    put(K3, used(K3)); put(K4, used(K4));
    if (k5_rx()) put(K5, true);
}

static void seq_to_tx(void)
{
    const bool pre = used(K3) || used(K4) || k5_rx();
    put(K3, false); put(K4, false);
    if (k5_rx()) put(K5, false);
    if (pre) wait_ms(pdx_seq.d_ms[0], false);
    if (used(K2)) { put(K2, true); wait_ms(pdx_seq.d_ms[1], false); }
    if (used(K1)) { put(K1, true); wait_ms(pdx_seq.d_ms[2], false); }
    if (k5_tx()) put(K5, true);
    if (out) wait_ms(pdx_seq.d_ms[3], false);
    st_tx = true;
}

static void seq_to_rx(bool busy)
{
    if (k5_tx()) { put(K5, false); wait_ms(pdx_seq.d_ms[2], busy); }
    if (out & (1u << K1)) { put(K1, false); wait_ms(pdx_seq.d_ms[1], busy); }
    if (out & (1u << K2)) { put(K2, false); wait_ms(pdx_seq.d_ms[0], busy); }
    rx_static();
    st_tx = false;
}

static void seq_task(void *arg)
{
    for (;;) {
        uint32_t g;
        xTaskNotifyWait(0, UINT32_MAX, &g, portMAX_DELAY);
        xSemaphoreTake(mtx, portMAX_DELAY);
        if (!in_tx && st_tx && g == gen) seq_to_rx(false);
        xSemaphoreGive(mtx);
    }
}

static void hang_cb(void *arg) { if (task) xTaskNotify(task, gen, eSetValueWithOverwrite); }

/* reboot (esp_restart): the RF is already off, return to RX in order before the pins are released */
static void seq_shutdown(void) { if (st_tx) seq_to_rx(true); }

void pdx_seq_defaults(pdx_seq_t *s)
{
    memset(s, 0, sizeof(*s));
    s->version = PDX_SEQ_VERSION;
    s->on = 0;                                  /* off at factory: no output moves */
    s->en = 0x1F;
    s->k5_mode = PDX_SEQ_K5_TX;
    s->d_ms[0] = 20; s->d_ms[1] = 30; s->d_ms[2] = 20; s->d_ms[3] = 50;
    s->hang_ms = 300;
}

void pdx_seq_early_init(void)
{
    pdx_seq_defaults(&pdx_seq);
    uint64_t mask = 0;
    for (int k = 0; k < PDX_SEQ_N; k++) { gpio_set_level(PIN[k], 0); mask |= 1ull << PIN[k]; }
    const gpio_config_t c = {.pin_bit_mask = mask, .mode = GPIO_MODE_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE};
    gpio_config(&c);
    for (int k = 0; k < PDX_SEQ_N; k++) gpio_set_level(PIN[k], 0);
    out = 0;
    mtx = xSemaphoreCreateMutex();
    const esp_timer_create_args_t ta = {.callback = hang_cb, .name = "seq_hang"};
    esp_timer_create(&ta, &hang_timer);
    xTaskCreatePinnedToCore(seq_task, "seq", 2560, NULL, 5, &task, 1);
    esp_register_shutdown_handler(seq_shutdown);
}

bool pdx_seq_load(void)
{
    bool ok = false;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        pdx_seq_t tmp;
        size_t len = sizeof(tmp);
        if (nvs_get_blob(h, NVS_KEY, &tmp, &len) == ESP_OK && len == sizeof(tmp) && tmp.version == PDX_SEQ_VERSION) {
            tmp.on = tmp.on ? 1 : 0;
            tmp.en &= 0x1F;
            if (tmp.k5_mode > PDX_SEQ_K5_RX) tmp.k5_mode = PDX_SEQ_K5_TX;
            for (int i = 0; i < 4; i++) if (tmp.d_ms[i] > PDX_SEQ_D_MAX) tmp.d_ms[i] = PDX_SEQ_D_MAX;
            if (tmp.hang_ms > PDX_SEQ_HANG_MAX) tmp.hang_ms = 300;
            pdx_seq = tmp;
            ok = true;
        }
        nvs_close(h);
    }
    xSemaphoreTake(mtx, portMAX_DELAY);
    rx_static();
    st_tx = false;
    xSemaphoreGive(mtx);
    return ok;
}

bool pdx_seq_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, NVS_KEY, &pdx_seq, sizeof(pdx_seq));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}

void pdx_seq_tx(void)
{
    if (!mtx) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    esp_timer_stop(hang_timer);
    in_tx = true;
    if (!st_tx && pdx_seq.on) seq_to_tx();
    xSemaphoreGive(mtx);
}

void pdx_seq_tx_end(void)
{
    in_tx = false;
    gen++;
    if (!st_tx || !hang_timer) return;
    esp_timer_stop(hang_timer);
    if (pdx_seq.hang_ms) esp_timer_start_once(hang_timer, (uint64_t)pdx_seq.hang_ms * 1000u);
    else hang_cb(NULL);
}

void pdx_seq_rx_now(void)
{
    if (!mtx) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    esp_timer_stop(hang_timer);
    in_tx = false;
    if (st_tx) seq_to_rx(false);
    xSemaphoreGive(mtx);
}

uint8_t pdx_seq_outputs(void) { return out; }
bool pdx_seq_is_tx(void) { return st_tx; }

void pdx_seq_print(void)
{
    printf("SEQ %s | ", pdx_seq.on ? "on" : "off");
    for (int k = 0; k < PDX_SEQ_N; k++)
        printf("K%d %s GPIO%d %s%s%s | ", k + 1, NAME[k], (int)PIN[k], pdx_seq.en >> k & 1u ? "used" : "not used",
               k == K5 ? (pdx_seq.k5_mode == PDX_SEQ_K5_TX ? " (TX)" : " (RX)") : "", out >> k & 1u ? " ON" : "");
    printf("d1..d4 %u %u %u %u ms | return to RX after %u ms | state %s\n", pdx_seq.d_ms[0], pdx_seq.d_ms[1],
           pdx_seq.d_ms[2], pdx_seq.d_ms[3], pdx_seq.hang_ms, st_tx ? "TX" : "RX");
}

bool pdx_seq_key(const char *key) { return !strncasecmp(key, "seq", 3); }

static int onoff(const char *v)
{
    if (!strcasecmp(v, "on") || !strcmp(v, "1")) return 1;
    if (!strcasecmp(v, "off") || !strcmp(v, "0")) return 0;
    return -1;
}

static bool parse_ms(const char *v, unsigned max, uint16_t *o)
{
    char *e;
    const long x = strtol(v, &e, 10);
    if (e == v || *e || x < 0 || x > (long)max) return false;
    *o = (uint16_t)x;
    return true;
}

const char *pdx_seq_set(const char *key, const char *value)
{
    if (!mtx) return "sequencer not initialized";
    if (st_tx) return "sequencer in TX: try again after the transmission";
    pdx_seq_t s = pdx_seq;
    if (!strcasecmp(key, "seq")) {
        const int b = onoff(value);
        if (b < 0) return "seq on|off";
        s.on = (uint8_t)b;
    } else if (!strncasecmp(key, "seqen", 5) && key[5] >= '1' && key[5] <= '5' && !key[6]) {
        const int b = onoff(value), k = key[5] - '1';
        if (b < 0) return "seqenN on|off";
        if (b) s.en |= (uint8_t)(1u << k); else s.en &= (uint8_t)~(1u << k);
    } else if (!strcasecmp(key, "seqk5")) {
        if (!strcasecmp(value, "tx")) s.k5_mode = PDX_SEQ_K5_TX;
        else if (!strcasecmp(value, "rx")) s.k5_mode = PDX_SEQ_K5_RX;
        else return "seqk5 tx|rx";
    } else if (!strncasecmp(key, "seqd", 4) && key[4] >= '1' && key[4] <= '4' && !key[5]) {
        if (!parse_ms(value, PDX_SEQ_D_MAX, &s.d_ms[key[4] - '1'])) return "seqdN 0..1000 ms";
    } else if (!strcasecmp(key, "seqhang")) {
        if (!parse_ms(value, PDX_SEQ_HANG_MAX, &s.hang_ms)) return "seqhang 0..3000 ms";
    } else return "unknown sequencer key";
    xSemaphoreTake(mtx, portMAX_DELAY);
    pdx_seq = s;
    if (!st_tx) rx_static();                    /* in RX the outputs follow immediately (preamplifiers used or not) */
    xSemaphoreGive(mtx);
    return NULL;
}

int pdx_seq_json(char *b, unsigned n)
{
    return snprintf(b, n,
                    "{\"on\":%d,\"en\":[%d,%d,%d,%d,%d],\"k5\":\"%s\",\"d\":[%u,%u,%u,%u],\"hang\":%u,"
                    "\"out\":[%d,%d,%d,%d,%d],\"tx\":%d,\"gpio\":[%d,%d,%d,%d,%d]}",
                    pdx_seq.on, pdx_seq.en & 1, pdx_seq.en >> 1 & 1, pdx_seq.en >> 2 & 1, pdx_seq.en >> 3 & 1,
                    pdx_seq.en >> 4 & 1, pdx_seq.k5_mode == PDX_SEQ_K5_TX ? "tx" : "rx", pdx_seq.d_ms[0],
                    pdx_seq.d_ms[1], pdx_seq.d_ms[2], pdx_seq.d_ms[3], pdx_seq.hang_ms, out & 1, out >> 1 & 1,
                    out >> 2 & 1, out >> 3 & 1, out >> 4 & 1, st_tx ? 1 : 0, (int)PIN[0], (int)PIN[1], (int)PIN[2],
                    (int)PIN[3], (int)PIN[4]);
}

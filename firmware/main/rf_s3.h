/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Wi-Fi transmitter of the ESP32-S3 used as an I/Q modulator (port of the method of SP8ESA, written from scratch). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_RF_FMIN_KHZ 2300000u
#define PDX_RF_FMAX_KHZ 2450000u
#define PDX_RF_AMP_MAX  480          /* DAC codes (10 bit signed); above ~430 the output compresses */

/* DAC word: I in bits 0..9, Q in bits 10..19, two's complement */
static inline uint32_t pdx_rf_dac_word(int i, int q) { return ((uint32_t)i & 0x3FFu) | (((uint32_t)q & 0x3FFu) << 10); }

void pdx_rf_init(void);                       /* Wi-Fi in NULL mode: switches on and calibrates the PHY */
void pdx_rf_wifi_null(void);                  /* puts the Wi-Fi back in the modulator state (after the access point) */
uint32_t pdx_rf_rx_frames(void);              /* diagnosis: Wi-Fi frames received in promiscuous mode since start-up */
bool pdx_rf_tune(uint32_t fkhz);              /* PLL to the frequency (2300..2450 MHz) */
double pdx_rf_lo_hz(void);

/* TX: the abort() function is called by polling (every 1/4 s) and stops the transmission if it returns true;
 * it must be in IRAM and read registers only: its execution time is not recovered by the clock */
typedef bool (*pdx_rf_abort_fn)(void);
uint32_t pdx_rf_tx_cw(int amp, uint32_t ms, pdx_rf_abort_fn abort_fn);                    /* fixed word: carrier on the LO */
/* tone mode (diagnosis): bit 0 = TX switched off and on every second (like RF0001), bit 1 = without delay measurement */
#define PDX_RF_MODE_CHUNK_1S 1u
#define PDX_RF_MODE_NO_STATS 2u
uint32_t pdx_rf_tx_tone(int amp, int32_t offset_hz, uint32_t fs_hz, uint32_t ms, uint32_t mode,
                        pdx_rf_abort_fn abort_fn);   /* tone at LO + offset */

/* QPSK con filtro RRC (roll-off 0.35, 8 simboli), simboli casuali; fs = SR * campioni per simbolo (4..16, ~2 MS/s) */
/* correzione del quarzo applicata all'ultima sintonia (Hz, frequenza programmata - vera) */
int32_t pdx_rf_xtal_corr_hz(void);
/* CW: richiamata ogni secondo durante la portante (fuori dalle sezioni critiche), NULL = nulla */
extern void (*pdx_rf_cw_tick)(uint32_t elapsed_ms);
#define PDX_RF_SR_MIN 33000u
#define PDX_RF_SR_MAX 1000000u
uint32_t pdx_rf_qpsk_sps(uint32_t sr);
/* inverted spectrum in the following QPSK TXs (compensates an external mixer with the local oscillator above the IF) */
void pdx_rf_set_invert(bool on);
uint32_t pdx_rf_tx_qpsk(int amp, uint32_t sr, int dci, int dcq, uint32_t ms, pdx_rf_abort_fn abort_fn);

/* circular buffer of symbols (4 per byte), filled by another core; size a power of 2, w and r free-running counters */
typedef struct {
    volatile uint8_t *buf;
    uint32_t size;
    volatile uint32_t w, r;
} pdx_rf_ring_t;
/* diagnosis: phase of the producer on core 1 (0..7) and late samples counted per phase */
extern volatile uint32_t pdx_diag_phase;
extern uint32_t pdx_diag_late[8];
uint32_t pdx_rf_tx_qpsk_ring(int amp, uint32_t sr, int dci, int dcq, uint32_t ms, pdx_rf_ring_t *rb, pdx_rf_abort_fn abort_fn);

/* statistics of the last sampled TX: maximum delay of the DAC writes, late samples (> 1/4 period),
 * bytes missing in the symbol buffer */
typedef struct {
    uint32_t fs_hz, period, samples, lag_max, late, underruns;
    uint32_t bytes, sum1, sum2;     /* bytes of symbols consumed by the modulator and their Fletcher checksum */
} pdx_rf_stats_t;
const pdx_rf_stats_t *pdx_rf_last_stats(void);

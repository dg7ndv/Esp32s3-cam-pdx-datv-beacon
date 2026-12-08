/* ESP32-S3_PDX Parrot - IZ7PDX - GPL-3.0
 * Reception with the capture engine of the ESP32-S3 (P1a: raw capture at 16 Msps into an SRAM bank). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_RX_PAIRS     16384u   /* one bank: 64 KB, 16384 I/Q pairs = 1.024 ms at 16 Msps */
#define PDX_RX_FS_HZ     16000000u
#define PDX_RX_GAIN_DEF  60u      /* gain selector (table index, about 1 dB per step between 35 and 76) */

/* tunes the PLL for reception (lo_hz) and configures the RX chain with the given gain; NULL on success, otherwise the
 * reason. After reception the radio must be brought back to the modulator state with a restart. */
const char *pdx_rx_start(uint32_t lo_hz, unsigned gain);
/* true after a pdx_rx_start (green LED): whoever commands the reception puts the LED back to idle at the end */
extern bool pdx_rx_led_used;
/* actual frequency of the LO (steps of ~458 Hz) */
uint32_t pdx_rx_lo_hz(void);
/* a capture of n pairs (<= PDX_RX_PAIRS) in the bank 0x3FCD0000: 32-bit words, I = bits 0..9, Q = bits 10..19 with
 * sign; returns the number of pairs written by the engine, 0 if it wrote nothing.
 * WARNING: the spectrum is inverted (test of 02/11): the real signal is I - jQ. */
uint32_t pdx_rx_capture(uint32_t n, const uint32_t **data);
/* P1b: cattura continua con decimazione in tempo reale sul core 0 (interruzioni sospese).
 * Filtro CIC di ordine `order` (2 o 3) e decimazione `decim` (8 o 16: 2 o 1 Msps; 32 = CIC3 /16 e mezza banda /2,
 * 500 ksps, per i segnali sotto 100 kS), uscita int8 I/Q interlacciata già
 * coniugata (spettro dritto), valore >> shift con saturazione. out: n_out campioni complessi (2 byte ciascuno). */
typedef struct {
    uint32_t pairs_in, samples_out, overruns, cycles, clipped, max_lag;
    int32_t dc_i, dc_q;           /* DC measured before the capture, 1/1024 of a count */
    float rms;                    /* RMS value of the output, int8 counts */
} pdx_rx_stream_stats_t;
const char *pdx_rx_stream(int8_t *out, uint32_t n_out, unsigned decim, unsigned order, unsigned shift,
                          pdx_rx_stream_stats_t *st);
/* RF and baseband gains chosen by the selector (diagnostics) */
void pdx_rx_gains(unsigned *rf, unsigned *bb);

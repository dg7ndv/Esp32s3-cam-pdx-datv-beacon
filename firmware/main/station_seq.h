/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * Station sequencer: 5 outputs for external relays (opto-isolated interface) that follow TX and RX.
 *   K1 PTT IN    GPIO1   ESP output towards the PA input (TX) / towards the receiver (RX)
 *   K2 PTT OUT   GPIO42  antenna towards the PA output (TX) / towards the preamplifiers (RX)
 *   K3 PREAMP 1  GPIO41  on only in RX
 *   K4 PREAMP 2  GPIO47  on only in RX
 *   K5 EXTRA     GPIO21  TX mode (e.g. PA power supply: last to switch on, first to switch off) or RX
 * Outputs active HIGH. At rest (pins low, board off or rebooting with the external pull-down) the station must be
 * in RX with the PA off: for this reason an active-low level is not provided.
 * RX -> TX: preamplifiers off, d1, K2, d2, K1, d3, K5 (TX mode), d4, then the RF.
 * TX -> RX: (RF already off) K5, d3, K1, d2, K2, d1, preamplifiers on. The return to RX happens "hang" ms after the
 * end of the TX (chopped TX do not make the relays chatter); immediately with pdx_seq_rx_now() (reception, reboot).
 * Configuration in NVS ("beacon" namespace, key "seq"), separate from the beacon one. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_SEQ_VERSION 1
#define PDX_SEQ_N       5
#define PDX_SEQ_D_MAX   1000u     /* ms for each delay */
#define PDX_SEQ_HANG_MAX 3000u

enum { PDX_SEQ_K5_TX, PDX_SEQ_K5_RX };

typedef struct {
    uint16_t version;
    uint8_t on;                   /* 0 = sequencer off: outputs always low */
    uint8_t en;                   /* bit 0..4 = K1..K5 used */
    uint8_t k5_mode;              /* PDX_SEQ_K5_TX / PDX_SEQ_K5_RX */
    uint8_t reserved[3];
    uint16_t d_ms[4];             /* d1..d4 */
    uint16_t hang_ms;             /* wait after the end of the TX before returning to RX */
    uint16_t reserved2;
} pdx_seq_t;

extern pdx_seq_t pdx_seq;

void pdx_seq_early_init(void);    /* right at boot: pins as outputs, all low (RX, preamplifiers off) */
bool pdx_seq_load(void);          /* then: configuration from NVS and RX state (preamplifiers on if used) */
bool pdx_seq_save(void);
void pdx_seq_defaults(pdx_seq_t *s);
void pdx_seq_print(void);

void pdx_seq_tx(void);            /* blocking: complete RX -> TX sequence (call before the RF) */
void pdx_seq_tx_end(void);        /* non-blocking: RX after the "hang" wait (call after the RF) */
void pdx_seq_rx_now(void);        /* blocking: RX immediately (reception, tests) */
uint8_t pdx_seq_outputs(void);    /* bit 0..4 = current level of K1..K5 */
bool pdx_seq_is_tx(void);

/* chiavi: seq, seqen1..seqen5 (on/off), seqk5 (tx/rx), seqd1..seqd4 (ms), seqhang (ms) */
bool pdx_seq_key(const char *key);
const char *pdx_seq_set(const char *key, const char *value);
int pdx_seq_json(char *b, unsigned n);  /* {"on":..,"en":[..],"k5":"tx","d":[..],"hang":..,"out":[..],"gpio":[..]} */

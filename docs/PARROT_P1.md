# PARROT mode — phase P1: reception with the ESP32-S3

*02/11/2026 — IZ7PDX. GOOUUU ESP32-S3-CAM V1.5 board (COM5), printed antenna (IPEX not connected). Test transmitter of the
operator: DVB-S2 QPSK 3/4, 333 kS, 2375.000 MHz, minimum power, a few metres away.*

## P1a — raw capture (1 ms at 16 Msps)

- Capture engine of the S3 radio (registers and sequence from esp32-sdr-trx / eSpDR, 0BSD licence) started inside the
  ESP-IDF firmware of the beacon: PLL tuned in software (25 ms), Wi-Fi AGC off, bank 0x3FCD0000.
- **Tuning verified without transmitting** with the crystal harmonic at 2400.000 MHz: exact position within the
  1 kHz resolution.
- **The spectrum of the engine is inverted**: the real signal is I − jQ.
- Internal disturbances: a line at 2368.000 MHz and a small group at 2375.8–2376.2 MHz (they move with the 30 MHz step of the PLL),
  outside the band of a 333 kS signal centred on 2375.
- DVB-S2 signal of the operator seen in the channel band: +7 dB above the noise in the 1 ms capture.

![spectrum](img/parrot_p1a_spettro.png)

## P1b — continuous decimated capture (2–3 s at 1 Msps)

- The engine writes into one SRAM bank at a time and **the CPU cannot read the bank that the engine is writing**
  (it reads a fixed value). The two reserved banks 0x3FCC0000 and 0x3FCD0000 are used in turn, ~12288 pairs (0.77 ms) per
  bank; the exact end of every block is found with placeholders written beforehand. The ring index continues from one bank
  to the other (verified with `RXSWITCH`).
- CIC3 /16 decimator (16 Msps → 1 Msps): on a single core it cost ~14 cycles/pair out of 15 available (too close to the
  limit); now **core 0 computes I and core 1 computes Q** on the same blocks, with interrupts suspended on
  both during the capture. DC measured in 300 µs before the capture and subtracted.
- 3 s of capture: 48 million pairs, **engine never beyond the reader**, maximum delay 6718 pairs out of 16384.
- Transfer to the PC (`RXDUMP`): blocks of 4 KB with CRC at 230400 baud, repetition of the damaged blocks; at 460800
  the CH340 loses bytes.

## First decoding of a real signal

2 s capture from the board, decoded on the PC with `tools/parrot/s2_rx.py` (SR given: 333 kS):

| Item | Value |
|---|---|
| CALL (SDT) | **IZ7PDX** (provider "FIRM2101RC") |
| MODCOD | QPSK 3/4, normal frames, **without pilots** |
| MER | **16.9 dB** (margin D 12.9) |
| Measured symbol rate | 332 999 S/s |
| Frequency offset | −4.5 kHz (about 2 ppm between the two crystals) |
| TS | 504 packets with good CRC out of 505, H.264 video |
| Key picture for the PiP | extracted: test card II7SML |

![constellation](img/parrot_p1_costellazione.png) ![PiP](img/parrot_p1_pip_ricevuto.png)

## Open problems for P2

1. **Symbol rate estimate** on the real signal: −3 dB measured at 289 kHz instead of ~333 (CIC droop at the edges, real
   signal): the estimate is not rounded to 333 kS. Correct the compensation and the tolerance (or try the standard
   SRs and keep the one that locks).
2. **LDPC that does not converge** (3 frames out of 20) even with MER 17 and almost all the packets good: probable phase or
   timing error towards the end of the frames without pilots (the parity bits are at the end of the frame).
3. **Low output level** (rms ~3.7 counts) and residual DC: shift 9 instead of 11, check of the
   DC subtraction; the forced gain of the receiver has no effect yet.
4. Detector: with real noise only (non-flat spectrum) it reports a non-existent signal; a threshold on the
   PLHEADER is needed, not only on the spectrum.
5. All this must then be ported to the S3 (P2): demodulator and LDPC in C, without PC.

## P2 — receiver in C on the ESP32-S3 (03/11/2026)

`firmware/main/s2rx.c` (commands `RXLOAD` to load a capture from the PC and `RXDEC` to decode it, or to decode
the one just made with `RXSTREAM`). On the real 2 s capture, decoded **on the board**:

| Item | Python (PC) | ESP32-S3 |
|---|---|---|
| CALL | IZ7PDX | **IZ7PDX** |
| MER | 16.9 dB | 16.5 dB |
| Good LDPC frames | 16/20 | 16/20 |
| Good BBHEADERs | 19 | 18 |
| TS packets (bad CRC) | 609 (0) | 576 (3) |
| Time | — | **20.8 s** (front-end 8.5 s, lock 0.9 s, 20 frames 11.4 s) |

Optimizations (from 42 s per 1 s of signal to 12 s): fixed-point FIR with 25 coefficients with table mixer,
timing estimate on one block out of two, PLHEADER metric with a single root, no SR trials if the
width is within 10% of a standard value, LDPC syndrome on bitset, LDPC stopped after 3 iterations without
improvement (maximum 10), phase with incremental phasors, no `double` in the loops (on the S3 they are emulated).

Lessons: (1) the static RAM of the firmware must not exceed 0x3FCC0000 (area reserved for the radio): the large tables
go in PSRAM; (2) the memory of the receiver must be freed at every decoding; (3) capture buffer 3920 KB (2.0 s).

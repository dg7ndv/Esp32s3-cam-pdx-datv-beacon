# Parrot mode — development history

*User guide: [PARROT_GUIDE_it.md](PARROT_GUIDE_it.md) · [English](PARROT_GUIDE.md). This document collects
the development phases (31/10–06/11/2026), included in the firmware since v1.2.0.*

DVB-S2 beacon on a single ESP32-S3 that **listens on its own frequency** when it is not transmitting, reads the
callsign of whoever it receives (SDT of the Transport Stream), measures the reception report (QRK: MER, margin D, frequency
offset, MODCOD, SR) and **replies** with a beacon that carries the CALL and QRK, with the received constellation (or the Baseline
H.264 image) in a box.

## Design requirements

- **Stand-alone**: mast installation, unattended, powered by a photovoltaic panel.
- **The PC is not part of the operation**: it is only needed for development and testing. Everything runs on the S3.
- **No PA**: same antenna for TX and RX, band-pass filter only.
- The radio of the chip is used both as a modulator (TX, as in the beacon) and as a receiver (RX: capture engine described
  by eSpDR / esp32-sdr-trx, 0BSD licence, same registers and SRAM banks as our modulator).

## Planned cycle

1. **Listening** (e.g. 120 s): a peek at the spectrum every second.
2. Signal present → adjustable **settling wait** (e.g. 5–10 s) → **several short captures** (e.g. 3 × 2 s,
   1 Msps int8 in PSRAM) → the best one is kept (highest MER, no CRC errors).
3. **Decoding on the chip**: DVB-S2 → TS → SDT (CALL), MER (QRK); for the PiP only an intact IDR picture (H.264),
   otherwise the constellation.
4. **Reply** (e.g. 60 s): DVB-S2 with "CALL + QRK" in the overlay and optional PiP.
5. No signal → normal beacon cycle.

## Phases

| Phase | Content | Status |
|---|---|---|
| P0 | Test DVB-S2 receiver on the PC (Python) on synthetic captures | **done**, 14/14 — [PARROT_P0.md](PARROT_P0.md) |
| P0b | Multiple captures, choice of the best one, intact IDR, captures starting in the middle of a GOP | **done**, 7/7 — [PARROT_P0b.md](PARROT_P0b.md) |
| P1 | RX capture firmware on the S3, capture sent to the PC and decoded with `s2_rx.py` | **done**: CALL IZ7PDX read, MER 16.9 dB, PiP extracted — [PARROT_P1.md](PARROT_P1.md) |
| P2 | Receiver in C in the firmware (`firmware/main/s2rx.c`: detection, FIR, synchronization, LDPC, TS, SDT) | **done**: 2 s of capture decoded on the board in ~21–27 s |
| P3 | Complete stand-alone Parrot cycle (listening in the pauses, restart, reply, resumption of the cycle) | **done**, on air 04/11 and 06/11 |
| P4 | Box in the reply: Baseline H.264 image or QPSK constellation | **done** (06/11) |

## Structure

```
firmware/main/   s2rx.c (DVB-S2 receiver), rx_s3.c (capture from the radio), parrot_pip.c (box), main.c (cycle)
tools/parrot/    s2_synth.py (synthetic captures), s2_rx.py (Python receiver), test_p0*.py, rx_*.py (capture and
                 loading of the captures onto the board)
tools/dvbs2/     DVB-S2 encoder (from the ETSI standard), shared with the beacon
```

## Tests on the PC

Python environment with numpy + Pillow, ffmpeg in the PATH:
```
cd tools/parrot
python test_p0.py
```

**Licensed radio amateurs only.** An automatic beacon that replies by itself must be checked against your own
licence / authorization for automatic stations.

## P3 on RF - 04/11/2026

First complete Parrot QSO with the TX of IZ7PDX (2375.000 MHz, SR 333, QPSK 3/4 without pilots):

- `PARROT 120 60 3`: signal at the 2nd peek, 2 s capture, decoding on the board: CALL **IZ7PDX** from the SDT, MER 11.2 dB, D 7.2, LDPC 8/19, 543 TS packets without errors;
- restart and reply on TX for 60 s at SR 333 3/4: buffer never empty, 1082 frames, 0 lost; from listening to the reply 45 s;
- received on the Portsdown 4 with the strip "QSO IZ7PDX / MER 11.2 dB D7.2 333kS 3/4 -3.7 kHz".

Corrections that emerged in the tests: detector (DC, decimator dome, disturbances at the edges), MODCOD read with the frequency rotation, fine frequency on the 90 known symbols of the header, radio retuned at every peek.

## Beacon cycle with the Parrot, on RF - 06/11/2026 (v1.2.0)

Correspondent: Portsdown 4 on 2390.000 MHz, H.264 High 1024x576, QPSK 3/4.

- 333 kS: three replies received; QSO with MER 18.6–20.1 dB, reply about 32 s after the start of the TX.
- 500 kS: QSO with MER 13.5 dB, D 9.5, 577/578 packets; reply 38 s after the signal.

Corrections that emerged: restart with a clean radio at the start of every pause; 1.5 s of RX warm-up and a second
confirmation peek (false signals in the first second); threshold 10 dB; at most 700k symbols per decoding (at 500 kS
the PSRAM was not enough for the LDPC); box kept in the RTC RAM (the PSRAM does not keep the data across the software
restart); H.264 decoder of esp_h264 (tinyh264) only for the Baseline profile, hence constellation with H.264 High and
H.265.

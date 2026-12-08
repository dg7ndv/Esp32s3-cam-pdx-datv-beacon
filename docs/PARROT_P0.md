# PARROT DVB-S2 mode — phase P0: test receiver on the PC

*31/10/2026 — IZ7PDX. PC only: no board, no transmission.*

## Goal of the PARROT mode

The beacon transmits, then **listens on the same frequency** (for example 120 s). If it receives a DVB-S2 signal it reads
its **callsign** (from the SDT of the Transport Stream) and measures the **reception report** (QRK: MER, margin D, frequency
offset, MODCOD, SR). In the next cycle it replies with a 60 s beacon that carries the callsign and QRK on the
test card or on the camera, possibly with a frame of the received signal in PiP.

Basic choice: **capture and decode afterwards**. The board records a few seconds of I/Q in PSRAM and decodes them
calmly in the time left before the reply: the receiver does not have to work in real time.

## What P0 does

`tools/parrot/s2_rx.py` is the Python prototype of the algorithm that will run on the ESP32-S3. It works on an I/Q capture at
1 Msps, int8: the format that the S3 produces after decimation.

1. Average spectrum: presence of the signal, centre and width at −3 dB → initial frequency offset and symbol rate (SR).
2. RRC 0.35 matched filter and resampling at 4 samples/symbol.
3. Fine frequency with the fourth power.
4. Oerder-Meyr symbol synchronization in blocks; second pass if the estimated SR is wrong (it measures the true SR).
5. PLHEADER lock by differential correlation (SOF + pairs of the PLS code) and decoding of the PLS code among the
   128 words: MODCOD, normal/short frame, pilots.
6. Phase from PLHEADER and pilots (without pilots: fourth power per slot, anchored to the PLHEADER), PL descrambling,
   MER with the M2/M4 estimator, soft values (LLR).
7. Normalized min-sum LDPC. The BCH is not decoded: the CRC-8 of the BBHEADER and of the packets tell whether the frame is good.
8. BBHEADER, TS reconstruction, PAT/PMT/SDT → callsign, video/audio codec, QRK report.

`tools/parrot/s2_synth.py` generates the test captures: real TS from ffmpeg (callsign in the overlay and in the SDT),
DVB-S2 encoding with our encoder already verified against the standard, RRC modulation, frequency offset, clock
error in ppm, fractional delay, noise at a given Es/N0, phase noise, int8 quantization as on the S3.
`tools/parrot/test_p0.py` runs all the cases and compares the received TS with the transmitted one, packet by packet.

## Results (14/14)

Captures of 2 s (4 s at 125 kS), fs 1 Msps, int8, 0.3 s of noise only before the signal.

| Case | Es/N0 gen. | CALL read | MER meas. | D | offset meas. (gen.) | SR meas. | LDPC ok | TS identical | PC time |
|---|---|---|---|---|---|---|---|---|---|
| 333k 3/4 Es/N0 10 | 10 dB | IZ7XYZ | 10.0 | 6.0 | 20000.0 Hz (20000) | 333004 | 20/20 | 642/642 | 2.3 s |
| 333k 3/4 Es/N0 6 | 6 dB | IZ7XYZ | 6.0 | 1.9 | -12000.1 Hz (-12000) | 332997 | 20/20 | 642/642 | 1.6 s |
| 333k 3/4 Es/N0 5 (D~1) | 5 dB | IZ7XYZ | 5.0 | 1.0 | 5000.1 Hz (5000) | 333006 | 20/20 | 642/642 | 2.1 s |
| 333k 3/4 Es/N0 4.3 (threshold) | 4.3 dB | IZ7XYZ | 4.3 | 0.3 | 5000.0 Hz (5000) | 333001 | 20/20 | 642/642 | 3.1 s |
| 333k 1/2 Es/N0 2 | 2 dB | IZ7XYZ | 1.9 | 0.9 | 30000.0 Hz (30000) | 333003 | 20/20 | 427/427 | 3.6 s |
| 250k 2/3 -35 kHz -15 ppm | 8 dB | IZ7XYZ | 8.0 | 4.9 | -35000.0 Hz (-35000) | 249998 | 15/15 | 428/428 | 1.8 s |
| 125k 3/4 +45 kHz | 9 dB | IZ7XYZ | 9.0 | 5.0 | 45000.0 Hz (45000) | 125001 | 15/15 | 481/481 | 1.4 s |
| 500k 3/4 | 9 dB | IZ7XYZ | 9.0 | 5.0 | 10000.0 Hz (10000) | 500004 | 30/30 | 963/963 | 3.7 s |
| 333k 3/4 short frames | 8 dB | IZ7XYZ | 8.0 | 4.0 | 15000.0 Hz (15000) | 333003 | 79/79 | 610/610 | 1.5 s |
| 333k 3/4 without pilots | 8 dB | IZ7XYZ | 8.0 | 4.0 | 15000.1 Hz (15000) | 333003 | 20/20 | 642/642 | 1.5 s |
| 333k 3/4 H.265 | 8 dB | IZ7XYZ | 8.0 | 4.0 | 15000.1 Hz (15000) | 333003 | 20/20 | 642/642 | 1.4 s |
| 333k 3/4 phase noise | 8 dB | IZ7XYZ | 8.0 | 4.0 | 14999.5 Hz (15000) | 333003 | 20/20 | 642/642 | 1.4 s |
| 333k 9/10 Es/N0 9 | 9 dB | IZ7XYZ | 9.0 | 2.6 | -19999.9 Hz (-20000) | 333004 | 20/20 | 772/772 | 1.9 s |
| noise only | -40 dB | — | — | — | — Hz (0) | — | 0/0 | 0/0 | 0.0 s |

- Complete decoding down to the **theoretical threshold** of the standard (D = 0.3 dB with FEC 3/4, D = 0.9 dB with FEC 1/2).
- Measured MER = generated Es/N0 within 0.1 dB; frequency offset within 0.5 Hz; SR within 6 S/s.
- SRs covered with fs = 1 Msps: from 125 to 500 kS; no false alarm on noise alone.
- From the received TS ffmpeg extracts the first frame (H.264 Constrained Baseline 640x360): it is the material for the PiP.

## What remains to be verified (P1, with the board)

- **Real reception with the S3**: the capture engine of the ESP32-S3 (described by eSpDR and esp32-sdr-trx, 0BSD licence)
  uses the same block of registers and the same SRAM banks as our modulator. To be tried: capture at 16 Msps,
  decimation to 1 Msps on the chip, copy to PSRAM, sending the capture to the PC and decoding with `s2_rx.py`.
- **Sensitivity** of the Wi-Fi receiver at 2375 MHz (not measured by anyone): with the receiver gain adjustable.
- **TX ↔ RX switching** on the same radio without restart.
- A test DVB-S2 transmitter is needed (Portsdown 4 or Pluto at 2375 MHz, minimum power, attenuators), only with
  the permission of the operator.

## Sizing for the ESP32-S3 (estimates, to be confirmed in P2)

| Item | Estimate |
|---|---|
| Capture | 1 Msps × 2 bytes = 2 MB/s: 2 s = 4 MB of PSRAM (the TX is stopped, its buffers are free). With 666 kS/s (2 samples/symbol at 333 kS) 1.3 MB/s |
| Matched filter | on the PC an FFT of the whole capture is used; on the S3 polyphase FIR in the time domain, in blocks |
| LDPC | ~227 000 edges per normal 3/4 frame; with a good signal 2–5 iterations, near the threshold ~20. Order of magnitude 0.1–1 s per frame in C: the frames that contain the SDT are enough (and an IDR picture for the PiP) |
| Available time | ~120 s of listening: the decoding of 20–30 frames fits comfortably |
| PiP of the received signal | possible with H.264 (software decoder esp_h264, to be tried on a 640x360 IDR reduced to 160x90); for H.265 there is no decoder for the S3: in its place the received **constellation** and spectrum |

## Files

- `tools/parrot/s2_synth.py` — generator of synthetic DVB-S2 captures (.cs8 + .json)
- `tools/parrot/s2_rx.py` — receiver (report, TS, constellation PNG)
- `tools/parrot/test_p0.py` — test bench (14 cases, results in `tools/parrot/out/`, outside git)

Example:
```
cd tools/parrot
python s2_synth.py --call IZ7XYZ --sr 333000 --fec 3/4 --esn0 8 --df 20000 --ppm 10 -o out/cap.cs8 --keep-ts out/src.ts
python s2_rx.py out/cap.cs8 --ts out/rx.ts --png out/const.png --json out/rx.json
```

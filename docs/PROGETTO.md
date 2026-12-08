# ESP32-S3-CAM_PDX DATV Beacon — the project

**Luigi D'Arcangelo, IZ7PDX** (iz7pdx@gmail.com) — October 2026 — GPL-3.0 licence

An amateur digital television **DVB-S2** beacon for the **13 cm band (2300–2450 MHz)** built with a single ESP32-S3
board with camera, which costs a few tens of euros. The board encodes the video, builds the MPEG-TS stream,
computes the DVB-S2 coding according to the ETSI standard and generates the QPSK signal in radio frequency with its own
Wi-Fi transmitter, used as an I/Q modulator. No SDR, PC or Raspberry is needed: just power it and connect an antenna (and, for
on-air use, a filter and, if needed, an amplifier). With an external mixer the same signal serves as the intermediate frequency for
any other band.

![Reception of the test card with the Portsdown 4 (−9.6 dB, MER 26 dB)](img/test_mer_20261030/05_m9.6dB_MER26.0.jpg)

## In brief

| | |
|---|---|
| Standard | DVB-S2 (ETSI EN 302 307-1 V1.4.1), QPSK, normal or short frames, pilots, FEC from 1/2 to 9/10 |
| Tested symbol rate | **333 kS/s** (occupied bandwidth about 450 kHz) |
| Frequency | 2300–2450 MHz, settable to the kHz (beacon standard: **2375.000 MHz**) |
| Other bands | output as **IF** towards an external mixer: local oscillator and final frequency settable, inverted spectrum compensated |
| Video | precoded H.265 640x360 25 fps test card; **live H.264 320x240 camera** (5–7 fps, 9 fps in PiP) |
| Audio | AAC mono 32 kbit/s (1 kHz identification tone) |
| Modes | standard test card, test card with real-time data, custom video or image, full-screen camera, camera in **PiP** on the test card |
| Control | web page from the phone (access point when TX is stopped) in 11 languages, serial port, automatic start at power-on |
| Reception quality | **MER 23–27 dB** with Portsdown 4 + Minitiouner (indoor tests at 4 m) |
| Hardware | ESP32-S3 N16R8 with OV3660 camera (diymore ESP32-S3-CAM, Freenove layout) |

## Why the ESP32-S3 with camera

The choice of the board is the heart of the project: every function of the beacon finds its place in a component that is already there.

- **The transmitter is already on board.** The 2.4 GHz Wi-Fi radio of the ESP32-S3 has a local oscillator that can be tuned
  also outside the Wi-Fi channels, inside the 13 cm amateur band, and an I/Q digital-to-analog converter that the
  firmware can drive directly. The hardest RF part of a DATV transmitter is therefore already on the board.
- **Two cores at 240 MHz.** One generates the samples of the signal with timing down to the clock cycle, the other computes everything else:
  video, multiplexer, DVB-S2 coding: a division of tasks that is rare at this price.
- **8 MB of PSRAM and 16 MB of flash** (N16R8 version): room for the camera images, the encoder buffers and,
  in flash, the test card, a custom video of up to 3 MB and the images.
- **The camera is on the same board.** The OV3660 module (3 MP) connected to the camera bus of the chip provides YUV images
  that the Espressif software H.264 encoder compresses directly on the ESP.
- **Wi-Fi for configuration too.** When it is not transmitting, the same radio becomes an access point with the
  configuration page: from the phone you change frequency, modes and images without cables.
- **Cost, consumption, size.** A board of a few tens of euros, powered by USB, small enough to fit in a
  waterproof box on the mast together with filter and amplifier.

The board used is the **diymore ESP32-S3-CAM N16R8** (ESP32-S3-WROOM-1 N16R8 module, OV3660 camera, microSD slot, native
USB-C and TTL serial port with CH340, IPEX connector for the external antenna), with the same pin layout as the
**Freenove ESP32-S3-WROOM CAM**: the firmware works with both and, by changing a few pins, with the most common
ESP32-S3 boards with camera.

## Who it is for: the amateur radio world

- **Propagation and reference beacon on 13 cm.** A continuous, identified DVB-S2 signal (callsign in the video and in the
  service name) makes it possible to check antennas, preamplifiers, receivers and radio paths: the MER read by the
  receiver is an immediate measure of the quality of the link.
- **Entry into DATV at minimum cost.** Whoever has a receiver such as the Minitiouner or the Portsdown can have a complete
  transmitter, with camera, at the price of a development board.
- **Teaching and experimentation.** The code shows step by step a complete DVB-S2 chain — from the TS packet to the
  QPSK symbol — written from scratch and verified bit by bit: a reference for courses, amateur radio club sections and DATV groups.
- **Repeaters and ATV networks.** An autonomous transmitter, configurable from the phone and with automatic start, is suitable as a
  test or identification source for DATV repeaters and remote stations.
- **Events and portable activities.** Live camera and custom image (logo of a contest, of a club, of
  an activation) can be changed from the phone on the spot.
- **Base for other projects.** The DVB-S2 encoder and the TS multiplexer are separate modules, reusable on other
  platforms and with other RF front-ends (amplifiers, transverters).

## How it works

```
 CORE 1 (computation)
   OV3660 camera ─► PiP + overlay ─► H.264 encoder ──────────┐
   H.265 test card / custom video (flash) ───────────────────┤
   AAC tone (flash) ─────────────────────────────────────────┤
                                                             ▼
   MPEG-TS multiplexer (PAT, PMT, SDT, PCR, PES with PTS, constant bitrate)
                                                             ▼
   DVB-S2: BBFRAME + CRC-8 ─► scrambling ─► BCH ─► LDPC ─► QPSK
           ─► PLHEADER, pilots, PL scrambling
                                                             ▼
   circular buffer of symbols (about 0.4 s)
                                                             ▼
 CORE 0 (real time, interrupts disabled)
   RRC filter 0.35, 6 samples/symbol ─► Wi-Fi I/Q DAC ─► mixer ─► PA ─► IPEX
```

- **Modulator.** Core 0 computes the samples of the RRC-filtered QPSK signal (roll-off 0.35, 6 samples per symbol, about
  2 MS/s) with a precomputed table, and writes them into the Wi-Fi DAC with deadlines counted to the clock cycle. During the
  transmission the interrupts of core 0 are disabled: no external delay disturbs the signal.
- **DVB-S2 encoder.** Written from scratch from the standard: BBHEADER with CRC-8, baseband scrambling,
  BCH code, LDPC code with the tables of the standard, QPSK mapping, PLHEADER in π/2-BPSK, pilots and physical-layer
  scrambling with Gold sequences. A PLFRAME (QPSK 3/4, normal frame with pilots) is computed in about 9 ms.
- **TS multiplexer.** One program with video, audio and PCR on separate PIDs, PAT/PMT/SDT tables, always
  increasing timestamps and constant bitrate equal to that of the MODCOD (null stuffing packets).
- **Video.** The test card is prepared on the PC (H.265 640x360, 25 fps, with bars, callsign, frequency and a control strip
  to see any lost frames) and repeated in a loop without discontinuity. The camera and the custom images
  are encoded live in H.264 320x240 with the overlay drawn by the ESP.
- **Autonomous beacon.** Configuration in non-volatile memory, automatic start with a cancellable wait, test card /
  camera / pause cycle. At the change of segment the stream stays continuous for the receiver, which switches from one
  program to the other by itself.

## The stages of development

### 1. From the ETSI standard to the reference encoder

The starting point is the standard **ETSI EN 302 307-1 V1.4.1** (DVB-S2),
<https://www.etsi.org/deliver/etsi_en/302300_302399/30230701/01.04.01_60/en_30230701v010401p.pdf>. From the PDF the tables of the LDPC codes
(addresses of the parity bits for all rates, normal and short frames) and the parameters of the BCH codes were
extracted automatically. On this basis a complete **reference DVB-S2 encoder** was written in Python
(`tools/dvbs2/`): mode and stream adaptation, BCH, LDPC, mapping, physical-layer framing, pilots and scrambling.
The encoder also prepares symbol files ready to be transmitted.

### 2. The transmitter inside the Wi-Fi

The guiding idea of the project is to use the Wi-Fi transmitter of the ESP32-S3 as an I/Q modulator: a technical challenge that
turned out to be a winner. From the analysis of the Espressif RF test functions the registers were identified that make it possible
to keep the transmitter on, tune it and write directly into its I/Q DAC. In sequence:

- **carrier and tone** with the crystal of the board (offset of about 1 ppm), verified with the SPECTRUM HD of the Pd4Pdx;
- **QPSK with RRC 0.35 filter** at 333 kS/s, occupied bandwidth of about 450 kHz (465 kHz measured, shoulders about 36 dB below
  the channel);
- **first DVB-S2 reception**: the Portsdown 4 locks onto the signal with **MER 24.6 dB** and shows the H.265 test card with its
  audio, transmitted from a symbol file computed on the PC.

The stability of the modulator timing required some tuning (critical loops executed from internal RAM and never
from the flash cache, continuous sample clock, stop check on registers only): since then the
modulator has written hundreds of millions of samples with at most a few late samples and no interruption.

### 3. The autonomous beacon and the web page

- **Phase A:** configuration saved in non-volatile memory, commands on the serial port, automatic start at power-on
  with a wait that is cancelled with a key or with the BOOT button, beacon cycle.
- **Phase B:** when the transmission is stopped the Wi-Fi radio becomes an access point (`<CALL>-BEACON`, http://192.168.4.1) with the
  configuration page, tested from the phone; before every transmission the board restarts with the radio in the state
  of the modulator. Standard beacon frequency: **2375.000 MHz**, in the DATV segment of 13 cm and away from the harmonics
  of the board clocks.

### 4. DVB-S2 and TS computed on the ESP

- **Phase C1:** the DVB-S2 encoder was ported to C on the ESP32-S3, with the tables generated by the Python encoder.
  An automatic test compares the output of the ESP with that of the PC: **42 cases out of 42 identical bit by bit** (all rates,
  normal and short frames, with and without pilots).
- **Phase C2:** the MPEG-TS multiplexer runs on the ESP and the test card is stored as H.265 and AAC elementary streams,
  repeated in a loop with always increasing timestamps. On-air test: **two tests of 120 s without any interruption,
  MER 25–26 dB, continuous tone, loop turnover invisible** (verified with the scanner strip and the frame counter
  of the test card).

### 5. The camera, the PiP and the custom test cards

- **Phase C3:** the OV3660 camera enters the stream: YUV 320x240 images, overlay with callsign, frequency, counter and
  control bar drawn by the ESP with a font generated on the PC, software H.264 encoding and multiplexer fed from the
  frame queue. On air: **MER 24–25 dB, smooth video, 0 lost frames** in tests of 60 and 120 s.
- **Selectable modes:** test card only, camera only, camera in **Picture-in-Picture** on the test card (at 9 fps), with
  standard or custom background. The test card ↔ PiP cycle switches the program on the receiver automatically.
- **Custom test cards:** an **image** is uploaded from the phone (the page crops it and converts it in the browser)
  or from the PC; a **video** is prepared on the PC with `tools/make_es.py` and uploaded from the page or from the serial port. The
  standard test card and the standard background are protected: the firmware does not allow overwriting them. On air the image
  uploaded from an iPhone was received with **MER 24+ dB**.
- **Output level in dB** (0 dB = maximum of the modulator), FEC selectable from the menu, web page in **11 languages**
  chosen with the flag: Italian, English, German, Spanish, French, Portuguese, Dutch, Polish, Greek,
  Japanese and Arabic (with right-to-left writing).

### 6. Transverter, real-time data and status LED

- **Other bands with an external mixer.** The signal at 2300–2450 MHz can serve as an intermediate frequency: the local
  oscillator and the type of conversion (LO + IF or difference) are set and the **final frequency** appears in the
  overlay, in the name of the DVB service (which the receiver shows, for example "BEACON 10375.000 MHz"), in the web
  page and on the serial port. When the oscillator is above the IF the mixer inverts the spectrum: the firmware compensates it by
  transmitting the complex conjugate. Tested on air with a dummy oscillator of 8000 MHz.
- **Test card with real-time data:** the standard bars with callsign, final frequency and time updated by the firmware.
- **RGB status LED:** dim blue in configuration; during transmission a "heat" colour proportional to the level,
  from the dark red of the low levels to orange, yellow and white at 0 dB.
- **Halloween test card:** an original video (sunset sky, moon, pumpkins with a flickering candle,
  bats and a little ghost) with an equally original "spooky" music, synthesized by the same script
  (organ drone in D minor, theremin, wind, bell strokes), generated by `tools/make_halloween.py` and ready
  to be uploaded as a custom video (`docs/media/halloween_es.bin`). Video and music restart together every 19.2 s.

![The Halloween test card (docs/media/halloween.mp4)](img/halloween.png)

### 7. The linearity test

With ten levels from −23.5 to 0 dB (details in `docs/TEST_MER_20261030.md`) the transmitter turns out to be **linear up to
about −6 dB**, with MER between 23 and 26 dB; above −3.5 dB the internal amplifier of the chip goes into compression (MER around
17 dB, shoulders in the spectrum). The default level of the beacon is −7.6 dB.

| Level | −23.5 | −17.5 | −13.6 | −11.7 | −9.6 | −7.6 | −5.7 | −3.5 | −1.6 | 0 |
|---|---|---|---|---|---|---|---|---|---|---|
| MER (dB) | 0 | 20.3 | 23.1 | 23.2 | **26.0** | 23.4 | 23.6 | 22.2 | 16.7 | 17.9 |

## Main results

| Test | Result |
|---|---|
| DVB-S2 encoder on the ESP against the reference | 42/42 cases identical bit by bit |
| H.265 + AAC test card from the ESP multiplexer | MER 25–27 dB, no interruption in 120 s |
| Live H.264 320x240 camera | MER 24–25 dB, 5.3–6.7 fps, 0 lost frames |
| Camera in PiP on the test card | 9 fps, 0 lost frames, automatic program switch |
| Custom image uploaded from iPhone | MER 24+ dB |
| Linearity | linear up to about −6 dB, compression above −3.5 dB |
| Spectrum at 333 kS (SPECTRUM HD of the Pd4Pdx) | estimated bandwidth 465 kHz, shoulders about 36 dB below the channel |
| Final frequency with transverter (dummy LO 8000 MHz) | "10375.000 MHz" in the overlay and in the service name |
| Encoding time of a PLFRAME (QPSK 3/4) | about 9 ms (the frame lasts about 100 ms) |

![Spectrum of the beacon at 2375.000 MHz, 333 kS (29/10/2026, SPECTRUM HD of the Pd4Pdx): estimated bandwidth 465 kHz](img/spettro_2375_333k.jpg)

## Images

| Live camera | Camera in PiP | Custom image |
|---|---|---|
| ![](img/ts_camera.png) | ![](img/ts_pip.png) | ![](img/ts_immagine.png) |

Frames extracted from the TS stream generated by the ESP, with the overlay drawn by the firmware.

![Configuration page from the phone](img/web_it.png)

## Structure of the repository

```
firmware/          ESP-IDF 6.1 firmware
  main/            modulator (rf_s3), DVB-S2 (dvbs2_enc), multiplexer (ts_mux),
                   live chain (live_tx), camera and encoder (cam_live), overlay,
                   beacon and configuration, web page, flash areas (media_store)
tools/             PC tools (Python + ffmpeg)
  dvbs2/           reference DVB-S2 encoder and tables from the standard
  make_es.py       test card and custom videos (H.265 + AAC elementary streams)
  make_bg.py       320x240 images for PiP and fixed test card
  make_halloween.py Halloween video test card
  md2pdf.py        PDF of the documentation and of the presentations
  upload_media.py  upload from the serial port
docs/              documentation, tests, images
```

## Acknowledgements and licences

- **ETSI EN 302 307-1 V1.4.1** — the DVB-S2 standard is only cited and is not included in the repository.
- **Espressif** — ESP-IDF, esp32-camera and esp_h264 (Apache 2.0 licence; esp_h264 contains OpenH264, BSD licence).
- **BATC** — Portsdown 4 and Minitiouner, used for all the reception tests (Pd4Pdx Edition by IZ7PDX).
- **FFmpeg / x265** — used on the PC to prepare test cards and videos.
- This project: **GPL-3.0**, © 2026 Luigi D'Arcangelo IZ7PDX — contact: **iz7pdx@gmail.com**.

## Warnings

The firmware transmits only between 2300 and 2450 MHz. It must be used **only by radio amateurs with a valid licence**, on the frequencies and
with the powers allowed by one's licence and by the band plan. The Wi-Fi DAC generates images and spurious signals: for on-air
use a **band-pass filter** on the output is indispensable, and with an external amplifier a drive
level must be chosen that keeps it in the linear zone.

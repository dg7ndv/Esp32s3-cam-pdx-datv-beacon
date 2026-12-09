# ESP32-S3-CAM_PDX DATV Beacon

> ## Extended version DG7NDV · Erweiterte Version DG7NDV
>
> **English.** This is a fork of the **ESP32-S3-CAM DVB-S2 DATV beacon v1.3.0** by **Luigi D'Arcangelo, IZ7PDX
> (Photoluis)**. Our heartfelt thanks to the author: building a complete DVB-S2 transmitter, with video, coding and
> modulation, on a single ESP32-S3 board, and releasing it as open source under GPL-3.0, is an outstanding piece of work.
> What was added here (the firmware logic is **not** changed):
> - **English throughout:** the source code and its comments, all status messages and prompts of the serial console,
>   the tools and the docs are translated into English (Italian originals such as `README_it.md` are left untouched).
> - **USB console with a GUI** ([`console/`](console/), PyQt5): auto-detects the USB serial port and connects, status
>   line (beacon active, TX/RX, parrot mode, callsign recognised, Wi-Fi address), all settings in one form, one click to
>   apply + save + reload, slot memory, buttons for Parrot, receive test, SD card, time, slots, QSO, remote control and
>   Wi-Fi setup, a coloured log and a local TCP API. The GUI labels are in German.
> - Tested on one ESP32-S3-CAM board only; the experimental v1.3.0 functions (remote control, QSO, SD) are not all
>   tested with the GUI. See [NOTICE.md](NOTICE.md) for credits and licence.
>
> **Deutsch.** Dies ist ein Fork der **ESP32-S3-CAM DVB-S2 DATV-Bake v1.3.0** von **Luigi D'Arcangelo, IZ7PDX
> (Photoluis)**. Ein herzliches Dankeschön an den Autor: Einen kompletten DVB-S2-Sender mit Video, Codierung und
> Modulation auf einer einzigen ESP32-S3-Platine zu bauen und als Open Source unter GPL-3.0 freizugeben, ist eine
> großartige Leistung. Was hier ergänzt wurde (die Logik der Firmware ist **nicht** verändert):
> - **Alles auf Englisch:** Quelltext samt Kommentaren, alle Statusmeldungen und Ausgaben der seriellen Konsole,
>   Werkzeuge und Doku sind ins Englische übersetzt (italienische Originale wie `README_it.md` bleiben unverändert).
> - **USB-Konsole mit Oberfläche** ([`console/`](console/), PyQt5): findet den USB-Port und verbindet sich selbst,
>   Statuszeile (Bake aktiv, TX/RX, Parrot-Modus, Rufzeichen erkannt, WLAN-Adresse), alle Einstellungen in einem
>   Formular, ein Klick übernimmt, speichert und lädt neu, Slot-Speicher, Knöpfe für Parrot, Empfangstest, SD-Karte,
>   Zeit, Slots, QSO, Fernsteuerung und WLAN-Setup, farbiges Log und eine lokale TCP-API. Die Beschriftung ist deutsch.
> - Getestet nur mit einer ESP32-S3-CAM-Platine; die experimentellen v1.3.0-Funktionen (Fernsteuerung, QSO, SD) sind
>   mit der Oberfläche nicht alle getestet. Dank und Lizenz stehen in [NOTICE.md](NOTICE.md).
>
> **Buttons and how to start Parrot mode / Knöpfe und Parrot-Modus starten: [console/README.md](console/README.md)**
>
> ![DG7NDV console / Konsole (Wi-Fi address and network name hidden)](docs/img/konsole_gui.png)
>
> *Screenshot: settings form on the left, status line on top, serial log on the right. / Bildschirmfoto: Einstellungen links, Statuszeile oben, serielles Log rechts.*

*English · [Italiano](README_it.md)*

A stand-alone **DVB-S2** amateur television beacon for the 13 cm band (2300–2450 MHz) — and, through an external mixer,
for any other band — built on a single **ESP32-S3 camera board**. The chip's Wi-Fi transmitter is driven as an I/Q
modulator, while video, MPEG-TS multiplexing, DVB-S2 coding (BCH, LDPC, PL framing) and RRC-shaped QPSK are all computed
on the ESP32-S3 itself. No SDR, PC or Raspberry Pi needed.

![Received with Portsdown 4 and Minitiouner, MER 26 dB](docs/img/test_mer_20261030/05_m9.6dB_MER26.0.jpg)

## New in v1.3.0 — Full Release

- **microSD playlist:** up to 8 test cards (`.bin`, up to 4 MB each) on the board's microSD, transmitted in rotation, one
  per cycle. Upload them **over Wi-Fi** from the dashboard or from [PDX Beacon Studio](https://github.com/Photoluis/PDX-Beacon-Studio),
  or copy them into the `beacon` folder with a card reader. A file that does not fit the transport stream is skipped
  (with the reason on the serial log) and the cycle goes on.
- **Smooth video on every receiver:** the on-board TS multiplexer was rebuilt (PAT/PMT every 0.25 s, PCR every 80 ms,
  up to 8 AAC frames per PES, check on the real packet budget). Before, a test card close to the TS capacity reached the
  receiver late and live decoders (DecSAT, Portsdown, MiniTiouner) froze for ~2 s; the stream time now also continues
  across the restarts between cycles (a receiver left locked no longer sees the clock jump back).
- **Wi-Fi client:** in configuration and in the cycle pauses the beacon joins your home network (address from the
  router, time from NTP); if the network does not answer the usual `<CALLSIGN>-BEACON` hotspot starts.
- **Dashboard in 12 languages** (IT EN DE ES FR PT NL PL EL JA AR RU, Russian is new), four tabs: BEACON · REMOTE CONTROL ·
  STATION / PA · NETWORK / SLOTS; the page is stored compressed (gzip) in the firmware.
- **New standard test card** sized for 250 kS FEC 1/2 and up. Test cards made with PDX Beacon Studio carry the minimum
  SR and FEC in their name, e.g. `IZ7PDX_SR_Min_500kS_FEC1-2.bin`.
- **Experimental (built in, not yet tested on the air):** remote control with sub-audio tone pairs (21 channels,
  authorised callsigns, QSY, [commands](docs/TELECONTROLLO_COMANDI.md)), 5-relay PTT sequencer for an external PA,
  crystal correction with temperature, **Silent Parrot** (listens only and answers stations on its frequency and SR),
  **GPS time** (NEO-6M on GPIO14), **synchronised 60 s slots** like FT8/WSPR and an **automatic QSO** between two
  beacons. Reports are welcome.

| Received with DecSAT v1.17 — 500 kS QPSK 3/4, Es/N0 31 dB | microSD playlist and Wi-Fi upload in the dashboard |
|---|---|
| ![Pd4Pdx test card from the microSD, DecSAT](docs/img/v130_decsat_pd4pdx_500k34.jpg) | ![microSD section of the dashboard](docs/img/v130_microsd_playlist.jpg) |
| ![Halloween test card relayed by IQ7GC/B](docs/img/v130_decsat_halloween.jpg) | ![IZ7PDX/B drone video, SR min 500 kS FEC 1/2](docs/img/v130_decsat_iz7pdx_drone.jpg) |

![IQ7GC/B test card, QPSK 4/5, received with DecSAT](docs/img/v130_decsat_iq7gc.jpg)

## Features

- **DVB-S2 QPSK**, symbol rate **125 / 250 / 333 / 500 / 1000 kS/s** (1000 kS with the test card only), FEC 1/2 to
  9/10, normal frames with pilots — received with **MER 23–27 dB** on Portsdown 4 and Minitiouner (MER 25 at 500 and
  1000 kS, v1.1.0). DVB-S2 encoder written from ETSI EN 302 307-1 and verified bit for bit (42/42 test cases).
- **2300–2450 MHz** directly; **IF output for an external mixer** (transverter): set the local oscillator and the final
  frequency is shown in the overlay and in the DVB service name; inverted spectrum is compensated.
- **Parrot mode** (new in v1.2.0): during the cycle pauses the beacon **listens on its own frequency**, decodes a
  DVB-S2 station (QPSK up to 500 kS) on the chip, reads its callsign and **answers on the air** with QSO, MER, margin,
  RF level, SR, FEC, offset and the received constellation (or picture) — see the
  [Parrot guide](docs/PARROT_GUIDE.md).
- **Live camera** (H.264 320x180, 16:9; flip horizontal / vertical), camera **picture-in-picture** on the test card,
  standard H.265 test card, test card with **live data**, **custom test cards** (a photo from your phone or a video
  prepared on the PC) — Halloween one included.
- **Stand-alone beacon**: test card / camera / pause cycle with a **cycle diagram** on the web page, automatic start at
  power-on, output level in dB, **traffic-light status LED** (green = receiving, yellow = standby, red blinking = TX,
  faster at higher level; normal, minimum or off for battery/solar operation), **STOP button on GPIO0** (BOOT or an
  external push button to GND).
- **Telemetry overlay** (optional): chip temperature, uptime and cycle number; temperature also on the web page and in
  the serial log at the end of every segment. **QTH locator** in the overlay and in the DVB service provider name.
- **Web set-up from your phone** in 12 languages (IT, EN, DE, ES, FR, PT, NL, PL, EL, JA, AR, RU) while not
  transmitting, on the beacon hotspot or on your home network; full serial command set.
- **Custom test cards** made with [PDX Beacon Studio](https://github.com/Photoluis/PDX-Beacon-Studio) (Windows and
  Linux, 12 languages): drop a video or a picture, choose the minimum SR and FEC, upload to the microSD over Wi-Fi.
- Also builds for the **Seeed XIAO ESP32S3 Plus** (no camera, down to 40 kS) — thanks to OK1CDJ.

## Install

- **From the browser, nothing to install:** https://photoluis.github.io/Esp32s3-cam-pdx-datv-beacon/ (Chrome / Edge)
- **Windows package** with `esptool.exe` and double-click scripts: `…_Windows.zip` on the
  [release page](https://github.com/Photoluis/Esp32s3-cam-pdx-datv-beacon/releases)
- Step-by-step guide (browser, Windows, Python, build from source): [docs/INSTALL.md](docs/INSTALL.md) ·
  [italiano](docs/INSTALL_it.md)

The firmware is built with ESP-IDF, not Arduino: no Arduino IDE is needed to install it.

## Documentation

- [Installation guide](docs/INSTALL.md)
- [Parrot mode guide](docs/PARROT_GUIDE.md): cycle diagram, LED, the reply, STOP button on GPIO0
  ([italiano](docs/PARROT_GUIDE_it.md))
- [The project](docs/PROGETTO.md) (Italian; [complete PDF](docs/ESP32-S3-CAM_PDX_DATV_Beacon.pdf), also offline)
- [Presentation in 11 languages](docs/presentazione/) with an invitation to collaborate (Markdown + PDF)
- [Custom test cards](docs/MONOSCOPIO.md) (Italian) — easier with [PDX Beacon Studio](https://github.com/Photoluis/PDX-Beacon-Studio)
- [Remote control](docs/TELECONTROLLO.md) and [its serial commands](docs/TELECONTROLLO_COMANDI.md) (Italian, experimental)
- [What's new in v1.3.0](docs/RELEASE_v1.3.0.md) · [one-page PDF](docs/ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_news.pdf)
- [MER / linearity test](docs/TEST_MER_20261030.md), 30 Oct 2026 (Italian)

## Hardware

- ESP32-S3 N16R8 board (16 MB flash, 8 MB PSRAM) with OV3660 camera, USB-C and TTL serial, RGB LED on GPIO48
  (tested: diymore ESP32-S3-CAM, Freenove layout).
- 13 cm antenna. **A band-pass filter on the output is required for on-air use**: the DAC produces images.
- **RF output on the PCB antenna by default:** to use the IPEX connector (needed for the filter and for power
  measurements) a tiny 0402 part on the module must be moved — see [docs/ANTENNA_IPEX.md](docs/ANTENNA_IPEX.md).
- A DVB-S2 receiver (e.g. Minitiouner / Portsdown 4, or a PlutoSDR with DecSAT).
- Optional: microSD card (FAT32) in the board's slot; NEO-6M GPS module (TX → GPIO14) for the experimental slots.
- **Not recommended:** a DevKitC-1 type board tested on 15/11/2026 had a ≈ 28 ppm frequency error, high chip
  temperature and low output — see [docs/BOARD_NOT_RECOMMENDED.md](docs/BOARD_NOT_RECOMMENDED.md).

![ESP32-S3-CAM N16R8 board with OV3660 camera, COM (CH340) and OTG USB-C ports](docs/img/board_esp32s3_cam_n16r8.jpg)

**Why the S3 and not the C3?** The ESP32-C3 has one RISC-V core, no PSRAM and no camera interface: it cannot run the
camera, the H.264 encoder and the DVB-S2 coder at the same time. The beacon needs the S3 (two cores, 8 MB PSRAM,
parallel camera port); firmware and peripherals are different, so the C3 is not a drop-in replacement.

![ESP32-C3 vs ESP32-S3 comparison](docs/img/esp32_c3_vs_s3.png)

## Build and flash

Firmware (ESP-IDF 6.1):
```
cd firmware
idf.py set-target esp32s3
idf.py -p COM3 flash
```
Standard test card and PiP background (PC: Python 3 with numpy and Pillow, ffmpeg with libx265):
```
cd tools
python make_es.py -o out/mono_es.bin
python make_bg.py -o out/bg_std.bin
python -m esptool --port COM3 write-flash 0x810000 out/mono_es.bin 0xC10000 out/bg_std.bin
```
Main serial commands (115200 baud): `INFO`, `CONFIG`, `SET <key> <value>`, `SAVE`, `BEACON`, `ESPLAY`, `MEDIA`,
`LEDTEST`, `PARROT`; the full list is at the top of `firmware/main/main.c`. Web page: Wi-Fi network `<CALLSIGN>-BEACON`,
http://192.168.4.1.

## Contributing

On-air reports, bug reports, improvement requests and translation reviews are very welcome: open an *Issue* or a
*Discussion*, or write to **iz7pdx@gmail.com**.

## Legal notice

The board only transmits between 2300 and 2450 MHz. **Use it only with a valid amateur radio licence, on the
frequencies and at the power levels allowed by your licence and band plan**, always with a suitable filter on the
output (and after the mixer when using a transverter).

## Credits

- DVB-S2: ETSI EN 302 307-1 V1.4.1. LDPC tables extracted from the standard and verified (`tools/dvbs2/etsi_tables.py`).
- Espressif components: ESP-IDF, esp32-camera, esp_h264 (Apache 2.0; esp_h264 contains OpenH264, BSD, and tinyh264).
- Parrot receive path: the ESP32-S3 radio "dump" capture engine as documented by eSpDR / esp32-sdr-trx (0BSD); the
  DVB-S2 receiver (detection, timing, PL header, LDPC, TS, SDT) is our own code.

## Licence

GPL-3.0 — see [LICENSE](LICENSE). © 2026 Luigi D'Arcangelo IZ7PDX — iz7pdx@gmail.com

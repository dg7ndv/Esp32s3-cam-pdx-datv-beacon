# Changelog

## v1.3.0 — 01/12/2026 (Full Release)

- **microSD playlist** (SDMMC 1 bit, FAT32, `/beacon` folder): up to 8 `.bin` test cards of 4 MB transmitted in
  rotation; upload via Wi-Fi (`/api/sdupload`, temporary file verified and renamed), deletion and playlist
  from the dashboard; `SDINFO`, `SDLOAD`, `SDFORMAT CONFERMO`. A file that cannot be transmitted is skipped: the others are tried,
  then the custom video in flash, then the standard test card (before, the cycle stopped).
- **TS multiplexer without video delays:** PAT/PMT every 0.25 s, PCR every 80 ms, up to 8 AAC frames (1024 bytes) per
  PES; check at start-up on the real packet count (`pdx_mux_need_bps`: rejection above 100%, warning above
  95%). Before, a test card close to the TS capacity arrived late on the PTS and live decoders stalled
  until the next I picture (blocks of ~2 s). `make_es.py` and PDX Beacon Studio size the video on the same
  count (aims at 90%, automatic re-encoding above 94%).
- **Stream time and PMT version preserved across the restarts** between TX, listening and pause with Wi-Fi (RTC):
  receivers that stayed locked no longer see the PCR go backwards.
- **Wi-Fi client** (`SET wsta/wssid/wspass`): home network in configuration and in the pauses of the cycle, time now from NTP,
  fallback to the hotspot after 15 s; an open dashboard no longer keeps the beacon paused forever (at most 10 min more).
- **Dashboard in 12 languages** (new Russian, new sections translated), four tabs, page compressed with gzip in the firmware.
- **New standard test card** for 250 kS FEC 1/2 and above (the one of v1.2.0 at 250 kS 1/2 exceeded the TS).
- **Experimental, tested without RF:** remote control with sub-audio tones (21 channels, authorized callsigns, PIN, QSY,
  safe configuration), 5-relay PTT sequencer (GPIO 1/42/41/47/21), crystal correction with temperature
  (`xtal_cal`), Mute Parrot, time from GPS NEO-6M / NTP / browser, synchronized slots of 30/60/120 s, automatic QSO between
  beacons with log.
- Camera that restarts (internal RAM) and, if missing, the standard test card in its place; decimal numbers with comma or
  point.
- Details of the development phases below.

### part 2, PR #5 by OK1CDJ merged on 15/11/2026 (development v1.3.0)


### part 2, A1 (1st part) — 07/11/2026 (development)

- **PDX Beacon Studio** (`tools/studio/`), PySide6 Windows app: *Test card .bin* tab (video or image dragged in,
  start, loop, 16:9 framing, audio, SR/FEC, text, conservative 3 MB estimate, preview of the .bin rebuilt as MP4)
  and *Upload to the beacon* tab (Wi-Fi with the dashboard APIs or USB with the MEDIAW protocol; status, upload,
  deletion). Core test `test_studio_core.py`.

### part 2, T0 — 07/11/2026 (development)

- Remote control with pairs of sub-audio tones: 7 CTCSS tones (91.5 110.9 127.3 141.3 162.2 192.8 210.7 Hz), 21 channels
  CH00–CH20; `tools/subtone/` with generator (10 s looping WAV, mix onto audio and video with program cleaning below
  280 Hz), recognizer (FIR → 1 kHz, Goertzel, S/N, check in the two halves, −60 dBFS threshold) and test bench through
  AAC 32k / AAC 128k / MP2 192k: 1050/1050. Plan and results in `docs/TELECONTROLLO.md`. Firmware unchanged.

### In development (PR #5 by OK1CDJ)

- **Seeed XIAO ESP32S3 Plus (16 MB flash) without camera:** build variant `sdkconfig.defaults.xiao`
  (`CONFIG_PDX_BOARD_XIAO_S3`): console on the native USB (USB-Serial-JTAG), yellow LED on GPIO21 with rhythms instead of
  colors, no camera (entries hidden in the web page, `SET cam` only 0). Guide: `docs/INSTALL.md`.
- **Parrot from 40 kS:** also receives 40, 50, 66 and 100 kS (speeds of ESP32-ATV). Alternating glances with the LO 80 kHz
  above the signal and the radio hump around the LO ignored; 4 s capture at 500 ksps (new decimation 32:
  CIC3 /16 and half-band /2 on the two cores); transmitter carriers discarded. Receiver: residual frequency estimated
  in every frame (at 40 kS the pilots are 37 ms apart: with the transmitter drift the LDPC passed in 2 frames out of 18).
  Tested on air with ESP32-ATV: 40 kS 19/19 frames MER 19.9 dB, 66 kS 31/31 frames MER 20.9 dB.
- **Parrot, strong signals:** automatic digital level (shift from 8 to 14) when a glance saturates; before, a
  station a few meters away saturated the int8 output and the detector discarded it (9 dB instead of 21).
- **Reply and beacon from 40 kS:** `SET sr 40|50|66|100`; reply with the SR and the length of the received frames. Below
  100 kS short frames; still image (live bars / Parrot reply) at 2 fps without audio; below 150 kbit/s of
  TS PAT/PMT every 0.5 s and PCR every 100 ms (before they would have taken almost the whole TS). The pre-encoded test card does not
  fit in such a slow TS: use `monosrc LIVE` or `IMAGE`. Tested on air: 40 kS 3/4, 66 kS 3/4 and 1/2 received
  on the ESP32-ATV app.


## v1.2.0 — 06/11/2026

- **Parrot mode:** in the pauses of the cycle the beacon listens on its own frequency (±200 kHz), receives a DVB-S2 QPSK
  up to 500 kS, decodes it on the chip (DVB-S2 receiver in C: detection, synchronization, PL header, LDPC, TS, SDT),
  reads the callsign and replies on the air with the report (QSO, MER, margin D, RF in dBFS, SR, FEC, offset) and a
  box with the received constellation (or the picture, if H.264 Baseline). The reply uses the SR of the station
  received. Controlled from the web page (Parrot section) and from the serial port (`SET parrot/preply/pstab`, `PARROT...`). Tested
  on air with a Portsdown 4: 333 kS MER 18.6–20.1 dB, 500 kS MER 13.5 dB. Guide: `docs/PARROT_GUIDE.md` / `_it.md`.
- **Cycle diagram** in the web page (11 languages): TX / listening / pause to scale, steps of a QSO, percentages and
  instructions for the correspondent; it updates while the fields are being edited.
- **Traffic-light LED:** green = reception, yellow = standby, blinking red = TX (faster at a higher level);
  fast green = callsign acquired by the Parrot; slow yellow = settings applied/saved; short fast green =
  command from the serial port or the web.
- **Live modes in 16:9** (camera, PiP, image, Parrot reply: H.264 320x180, central strip of the 320x240
  sources); the image uploaded from the web is adapted to 16:9. Overlay text backgrounds 50% transparent.
- **Camera flippable** horizontally and vertically (web page, `SET camh/camv`).
- **After every TX or stop the board restarts into configuration** (clean radio): before, the access point after a stop
  might not accept the password. STOP button: BOOT = GPIO0 (also an external button to GND).
- Page title "ESP32-S3_CAM_PDX_DATV_BEACON" with the callsign of the beacon below; a phone connected
  to the access point cancels the automatic start.
- Configuration v6: the settings of v1.1.0 are converted by themselves (Parrot off).
- **Corrected update:** the update file now contains only the firmware and is written at `0x10000`
  (`..._app_0x10000.bin`); the browser installer writes the separate parts. Correction: in v1.0.0 / v1.1.0
  `..._app_only.bin` written at `0x0` (and the browser installer) erased the settings, contrary to what was
  written in the notes. Release notes: `docs/RELEASE_v1.2.0.md`.

## v1.1.0 — 01/11/2026

- **Selectable symbol rate:** 125, 250, 333, 500, 1000 kS (`SET sr`, menu in the web page, `ESPLAY ... 500k`).
  500 kS with all the modes; 1000 kS only with the standard test card: camera, PiP and image switch by themselves to the
  test card (the symbol buffer is shorter than the encoding of an H.264 frame). SR in the overlay.
  On-air tests: `docs/TEST_SR_20261101.md` (MER 25 at 500 and 1000 kS, smooth PiP at 500 kS).
- **QTH locator** (Maidenhead, 4 or 6 characters): field in the web page and `SET loc`; in the overlay next to the
  frequency and in the provider of the SDT ("BEACON 2375.000 MHz JN80PS"), hence visible also with the standard test card.
- **Level slider** from −40 to −5 dB (the firmware also rejects values above −5 dB, where compression starts);
  DC correction fields with the full keyboard (the minus sign can now be typed from the iPhone too).
- **Chip temperature in the log** at the end of every beacon segment ("BEACON TX OFF ... TEMP 55.3 C").
- **Test cards without SR in the picture** (valid at every SR): standard and Halloween regenerated.
- **Installation:** page from the browser (GitHub Pages, ESP Web Tools), Windows package with `esptool.exe` and double-click
  scripts, guide `docs/INSTALL.md` / `INSTALL_it.md`; photo of the board and ESP32-C3 / S3 comparison.
- Compatible saved configuration: the settings of v1.0.0 are converted by themselves (SR 333 kS, no
  locator).

Thermal test: about 20 minutes of continuous cycle at 1000 kS, −7 dB, without heatsink: chip at 55 °C (42 °C at rest).

## v1.0.0 — 31/10/2026 (first publication)

First public version of **ESP32-S3-CAM_PDX DATV Beacon**.

- **Modulator:** Wi-Fi transmitter of the ESP32-S3 used as an I/Q modulator, QPSK with RRC 0.35 filter at 333 kS/s,
  2300–2450 MHz, output level in dB (0 dB = maximum, linear up to about −6 dB).
- **DVB-S2** on the ESP (ETSI EN 302 307-1): BBFRAME, BCH, LDPC, PL framing, pilots, scrambling; all the QPSK FECs from 1/2
  to 9/10, normal and short frames; bit-for-bit identical to the Python reference encoder (42/42 cases).
- **MPEG-TS multiplexer** on the ESP: PAT/PMT/SDT, dedicated PCR, always increasing PTS, constant bitrate; continuous stream between
  the beacon segments (the receiver changes program by itself).
- **Video:** standard H.265 640x360 test card with AAC tone; live H.264 320x240 camera; camera in PiP on the test card;
  test card with real-time data; custom test cards (image from the phone or the PC, video prepared with
  `tools/make_es.py`, also with your own music); Halloween test card with original music.
- **Transverter:** output as IF towards an external mixer; final frequency in the overlay, in the SDT and in the web
  page; inverted spectrum compensated.
- **Autonomous beacon:** test card / camera / pause cycle, automatic start at power-on, configuration in NVS.
- **Configuration:** web page from the phone (access point when TX is stopped) in 11 languages; serial commands.
- **RGB status LED:** blue in configuration, "heat" colour proportional to the level during transmission; normal,
  minimum or off (battery / panel power).
- **Telemetry:** chip temperature, uptime and cycle in the overlay (live modes, from the menu);
  temperature also in the web page and on the serial port.
- **PC tools:** test cards, backgrounds, Halloween, upload via COM, TS capture and analysis, PDF of the documentation.

On-air tests with Portsdown 4 and Minitiouner: MER 23–27 dB; linearity test on 10 levels
(`docs/TEST_MER_20261030.md`); continuous test of 20 minutes (9 Halloween / PiP / pause cycles): symbol buffer never
empty, 5513 camera frames, none lost, no late PES.

Known limitations: about 1 H.264 frame in 100 cannot be decoded in the PiP and still-image modes (software encoder
esp_h264; the TS stream is intact); symbol rate tested only at 333 kS; power in dBm not yet calibrated.

## Development (29–30/10/2026)

Internal versions RF0001…RF0008: from the first carrier on the Wi-Fi DAC to the complete DVB-S2 chain on the ESP, camera,
PiP, custom test cards, multilingual web page and transverter. Details in the git history.

# Changelog

## v1.3.0 — 01/12/2026 (Full Release)

- **Scaletta microSD** (SDMMC 1 bit, FAT32, cartella `/beacon`): fino a 8 monoscopi `.bin` da 4 MB trasmessi a
  rotazione; caricamento via Wi-Fi (`/api/sdupload`, file temporaneo verificato e rinominato), cancellazione e scaletta
  dalla dashboard; `SDINFO`, `SDLOAD`, `SDFORMAT CONFERMO`. Un file non trasmissibile viene saltato: si provano gli altri,
  poi il video personalizzato della flash, poi il monoscopio standard (prima il ciclo si fermava).
- **Multiplexer TS senza ritardi del video:** PAT/PMT ogni 0,25 s, PCR ogni 80 ms, fino a 8 frame AAC (1024 byte) per
  PES; controllo all'avvio sul conto vero dei pacchetti (`pdx_mux_need_bps`: rifiuto oltre il 100%, avviso oltre il
  95%). Prima un monoscopio vicino alla capacità del TS arrivava in ritardo sul PTS e i decoder dal vivo si fermavano
  fino all'immagine I seguente (blocchi di ~2 s). `make_es.py` e PDX Beacon Studio dimensionano il video sullo stesso
  conto (mira al 90%, ricodifica automatica oltre il 94%).
- **Tempo del flusso e versione del PMT conservati attraverso i riavvii** tra TX, ascolto e pausa con il Wi-Fi (RTC):
  i ricevitori rimasti agganciati non vedono più il PCR tornare indietro.
- **Wi-Fi cliente** (`SET wsta/wssid/wspass`): rete di casa in configurazione e nelle pause del ciclo, ora da NTP,
  ripiego sull'hotspot dopo 15 s; la dashboard aperta non tiene più il beacon in pausa per sempre (massimo 10 min in più).
- **Dashboard in 12 lingue** (russo nuovo, sezioni nuove tradotte), quattro schede, pagina compressa con gzip nel firmware.
- **Nuovo monoscopio standard** per 250 kS FEC 1/2 e oltre (quello della v1.2.0 a 250 kS 1/2 superava il TS).
- **Sperimentali, provati senza RF:** telecontrollo a toni sub-audio (21 canali, nominativi autorizzati, PIN, QSY,
  configurazione sicura), sequencer PTT a 5 relè (GPIO 1/42/41/47/21), correzione del quarzo con la temperatura
  (`xtal_cal`), Parrot Muto, ora da GPS NEO-6M / NTP / browser, slot sincronizzati da 30/60/120 s, QSO automatico tra
  beacon con registro.
- Camera che riparte (RAM interna) e, se manca, monoscopio standard al suo posto; numeri decimali con la virgola o il
  punto.
- Dettaglio delle fasi di sviluppo qui sotto.

### parte 2, PR #5 di OK1CDJ unita il 15/11/2026 (sviluppo v1.3.0)


### parte 2, A1 (1ª parte) — 07/11/2026 (sviluppo)

- **PDX Beacon Studio** (`tools/studio/`), app Windows PySide6: scheda *Monoscopio .bin* (video o immagine trascinati,
  inizio, loop, inquadratura 16:9, audio, SR/FEC, scritte, stima prudente dei 3 MB, anteprima del .bin ricostruito in MP4)
  e scheda *Carica sul beacon* (Wi-Fi con le API della dashboard o USB con il protocollo MEDIAW; stato, caricamento,
  cancellazione). Prova del nucleo `test_studio_core.py`.

### parte 2, T0 — 07/11/2026 (sviluppo)

- Telecontrollo con coppie di toni sub-audio: 7 toni CTCSS (91,5 110,9 127,3 141,3 162,2 192,8 210,7 Hz), 21 canali
  CH00–CH20; `tools/subtone/` con generatore (WAV in loop da 10 s, mix su audio e video con pulizia del programma sotto
  280 Hz), riconoscitore (FIR → 1 kHz, Goertzel, S/N, verifica nelle due metà, soglia −60 dBFS) e banco di prova attraverso
  AAC 32k / AAC 128k / MP2 192k: 1050/1050. Piano e risultati in `docs/TELECONTROLLO.md`. Firmware invariato.

### In sviluppo (PR #5 di OK1CDJ)

- **Seeed XIAO ESP32S3 Plus (16 MB di flash) senza camera:** variante di compilazione `sdkconfig.defaults.xiao`
  (`CONFIG_PDX_BOARD_XIAO_S3`): console sulla USB nativa (USB-Serial-JTAG), LED giallo su GPIO21 con ritmi al posto
  dei colori, nessuna camera (voci nascoste nella pagina web, `SET cam` solo 0). Guida: `docs/INSTALL.md`.
- **Parrot da 40 kS:** riceve anche 40, 50, 66 e 100 kS (velocità di ESP32-ATV). Occhiate alterne con il LO 80 kHz
  sopra il segnale e la gobba della radio attorno al LO ignorata; cattura di 4 s a 500 ksps (nuova decimazione 32:
  CIC3 /16 e mezza banda /2 sui due core); portanti dei trasmettitori scartate. Ricevitore: frequenza residua stimata
  in ogni frame (a 40 kS i pilot distano 37 ms: con la deriva del trasmettitore l'LDPC passava in 2 frame su 18).
  Provato in aria con ESP32-ATV: 40 kS 19/19 frame MER 19,9 dB, 66 kS 31/31 frame MER 20,9 dB.
- **Parrot, segnali forti:** livello digitale automatico (shift da 8 a 14) quando un'occhiata satura; prima una
  stazione a pochi metri saturava l'uscita int8 e il rilevatore la scartava (9 dB invece di 21).
- **Risposta e beacon da 40 kS:** `SET sr 40|50|66|100`; risposta con l'SR e la lunghezza dei frame ricevuti. Sotto
  100 kS frame corti; immagine fissa (barre dal vivo / risposta del Parrot) a 2 fps senza audio; sotto 150 kbit/s di
  TS PAT/PMT ogni 0,5 s e PCR ogni 100 ms (prima avrebbero occupato quasi tutto il TS). Il monoscopio precodificato non
  sta in un TS così lento: usare `monosrc LIVE` o `IMAGE`. Provato in aria: 40 kS 3/4, 66 kS 3/4 e 1/2 ricevuti
  sull'app ESP32-ATV.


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

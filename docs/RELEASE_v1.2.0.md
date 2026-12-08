# ESP32-S3-CAM_PDX DATV Beacon v1.2.0

**What's new**
- **Parrot mode:** during the cycle pauses the beacon listens on its own frequency (±200 kHz), receives a DVB-S2 QPSK
  station up to 500 kS, decodes it on the ESP32-S3 itself (our own DVB-S2 receiver: detection, timing, PL header, LDPC,
  TS, SDT), reads its callsign and **answers on the air** with QSO, MER, margin D, RF level, SR, FEC and offset, plus a
  corner box with the received constellation (or the received picture for H.264 Baseline stations). Tested on the air
  with a Portsdown 4: 333 kS MER 18.6–20.1 dB, 500 kS MER 13.5 dB. Guide: `docs/PARROT_GUIDE.md`.
- **Cycle diagram** on the web page (11 languages): TX / listening / pause to scale, the steps of a QSO, time shares and
  instructions for the other station, updated while you type.
- **Traffic-light status LED:** green = receiving, yellow = standby, red blinking = TX (faster at higher level), fast
  green = callsign received, slow yellow = settings saved, short green = command received.
- **16:9 live modes** (camera, PiP, still image, Parrot reply: H.264 320x180); overlay backgrounds 50% transparent.
- **Camera flip** horizontal / vertical.
- **STOP button on GPIO0** (BOOT, or an external push button to GND); after every TX or stop the board restarts in
  configuration mode, so the access point always accepts the password.
- Settings saved by v1.1.0 are converted automatically (Parrot off).

**Assets**

| File | What it is | Flash at |
|---|---|---|
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_full.bin` | complete image: bootloader, partitions, firmware, standard test card and PiP background (erases settings and custom files) | `0x0` |
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_app_0x10000.bin` | firmware update only (keeps settings and custom test cards) | **`0x10000`** |
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_Windows.zip` | Windows package: `esptool.exe`, both images, double-click scripts | — |

**Update keeping your settings:** browser installer without *Erase device*, or `2_UPDATE_firmware_only.bat`, or
`python -m esptool --chip esp32s3 --port COM3 -b 460800 write-flash 0x10000 ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_app_0x10000.bin`.

**Correction for v1.0.0 / v1.1.0:** their `…_app_only.bin`, written at `0x0`, also covers the settings area and
**erases the settings** (custom test cards are kept), contrary to what their notes said; the v1.1.0 browser installer
did the same. From v1.2.0 the update writes only the firmware at `0x10000` and the browser installer writes the parts
separately. Verified on a board: update, back to v1.1.0 and again v1.2.0, settings kept.

**Going back to v1.1.0:** write the v1.1.0 firmware; v1.1.0 does not read the v1.2.0 settings (it starts with the
defaults) but does not delete them: back on v1.2.0 they are there again.

**Known limitations:** Parrot detection threshold about 10 dB above noise; the corner picture only for H.264 Baseline
stations (constellation for H.264 Main/High and H.265); MER read at 500 kS a few dB lower than at 333 kS; camera / PiP /
still image only up to 500 kS; output power in dBm not yet calibrated.

**Licensed radio amateurs only**, on the frequencies and at the power allowed by your licence, always with a suitable
output filter. A station that answers by itself is an automatic station: check your licence. 73 de IZ7PDX

## SHA-256

```
6b8b61ae93799e41a7a26247c6809d5a16505c9c385198653220a00dc7831215  ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_full.bin
7a32120f335b62155fcf5b34aabe9a317082ccf89e38aed9b406ef220842510c  ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_app_0x10000.bin
231c7bddba346d6db181f577bc623efc835ea173e6671276ce0daf56f5c6629a  ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_Windows.zip
```

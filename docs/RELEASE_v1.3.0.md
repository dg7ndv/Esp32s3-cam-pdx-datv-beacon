# ESP32-S3-CAM_PDX DATV Beacon v1.3.0 — Full Release

*Release notes.*

**What's new**
- **microSD playlist:** up to 8 `.bin` test cards (up to 4 MB each) in the `beacon` folder of the board's microSD
  (FAT32), transmitted in rotation, one per cycle. Upload over Wi-Fi from the dashboard or from
  [PDX Beacon Studio 0.2.0](https://github.com/Photoluis/PDX-Beacon-Studio), or copy them with a card reader. A file that
  does not fit the transport stream at the configured SR/FEC is skipped (reason on the serial log): the beacon tries
  the other files, then the custom video in flash, then the standard test card — the cycle never stops.
- **Smooth video on every receiver.** The on-board TS multiplexer was rebuilt: PAT/PMT every 0.25 s, PCR every 80 ms,
  up to 8 AAC frames per PES, and at start-up a check on the real packet budget (refused above 100 %, warning above
  95 %). Before, a test card close to the TS capacity reached the receiver late and live decoders (DecSAT, Portsdown,
  MiniTiouner) froze for about 2 s while a recording played fine. The stream time and the PMT version now also continue
  across the restarts between TX, listening and Wi-Fi pauses (a receiver left locked no longer sees the clock jump back).
- **Wi-Fi client:** while not transmitting the beacon joins your home network (address from the router, time from
  NTP); if the network does not answer within 15 s the usual `<CALLSIGN>-BEACON` hotspot starts.
- **Dashboard in 12 languages** (IT EN DE ES FR PT NL PL EL JA AR and, new, RU), tabs BEACON · REMOTE CONTROL ·
  STATION / PA · NETWORK / SLOTS; the page is stored gzip-compressed in the firmware (85 KB instead of 245 KB).
- **New standard test card**, sized for 250 kS FEC 1/2 and up (the v1.2.0 one did not fit at 250 kS 1/2 with the new
  check).
- **Experimental — built in, tested without RF only:** remote control with sub-audio tone pairs (21 channels,
  authorised callsigns, PIN, QSY, safe configuration — [commands](TELECONTROLLO_COMANDI.md)), 5-relay PTT
  sequencer for an external PA (GPIO 1/42/41/47/21), crystal correction with temperature, Silent Parrot, time from a
  NEO-6M GPS / NTP / the browser, synchronised 30/60/120 s slots like FT8/WSPR, automatic QSO between two beacons with
  a log. Please report how they behave on the air.
- Seeed XIAO ESP32S3 Plus build (no camera, down to 40 kS, by OK1CDJ) now released as well.

**Tested on the air (01/12/2026):** microSD playlist of 6 files at 500 kS QPSK 3/4 and 4/5, received with DecSAT v1.17
on a PlutoSDR (Es/N0 up to 31 dB, 0 CRC errors), Wi-Fi client
on a home network, upload of 4 files to the microSD over Wi-Fi at ~570 KB/s.

**Assets**

| File | What it is | Flash at |
|---|---|---|
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_full.bin` | complete image: bootloader, partitions, firmware, standard test card, PiP background (erases settings and custom files) | `0x0` |
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_app_0x10000.bin` | firmware update only (keeps settings and custom test cards) | **`0x10000`** |
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_Windows.zip` | Windows package: `esptool.exe`, both images, double-click scripts | — |
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_XIAO_full.bin` | as `full`, for the Seeed XIAO ESP32S3 Plus | `0x0` |
| `ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_XIAO_app_0x10000.bin` | as `app`, for the XIAO | **`0x10000`** |
| `testcard_std_v1.3.0_0x810000.bin` | new standard test card only (for those who update with the `app` file) | `0x810000` |

SHA-256:
```
eb13987a4b5d85cbaf912fa99a241f0f5378e33e7f4a515ee7226dccdbcf7c97  ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_full.bin
6f7db99e39c14c029a3ed322805f4e92ddd435956b153f76e9f18a830776bb6d  ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_app_0x10000.bin
f78e31f41c2b9f9aa587a4bc9abb8957251ce21503ce36208e57ab2869a38eab  ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_Windows.zip
7c4a472ecc087eb907839f41125841eba545bc49c27b503a32ab27b04d3bcc89  ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_XIAO_full.bin
7cc2db80921cc7f51520af15a210bf55e38c73f201fd7b9a3628d74bf6779a22  ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_XIAO_app_0x10000.bin
c63408e55d2987be4b90d4acd13ae77edd8363286a4d1d2f0d752ecca7229d09  testcard_std_v1.3.0_0x810000.bin
```

**Update keeping your settings** (v1.2.0 settings are read as they are): browser installer without *Erase device*, or
`2_UPDATE_firmware_only.bat`, or `python -m esptool --chip esp32s3 --port COM3 -b 460800 write-flash 0x10000
ESP32-S3-CAM_PDX_DATV_Beacon_v1.3.0_app_0x10000.bin`. If you transmit the standard test card at 250 kS FEC 1/2, also
write `testcard_std_v1.3.0_0x810000.bin` at `0x810000`.

**Custom test cards made before v1.3.0:** made for a given SR they now take about 90 % of the TS at that SR and are
accepted. A test card made for a higher SR than the one you transmit is refused with the reason on the serial log:
make it again with PDX Beacon Studio 0.2.0 for your minimum SR and FEC.

**Known limitations:** at 125 kS FEC 1/2 a 25 fps video with 32 kbit/s audio does not fit (use FEC 2/3 or higher, or
the live modes); output power in dBm not yet calibrated; the experimental functions above have not been tested on the
air.

**Licensed radio amateurs only**, on the frequencies and at the power allowed by your licence, always with a suitable
output filter. Unattended automatic QSOs and remote control may be restricted by your licence. 73 de IZ7PDX

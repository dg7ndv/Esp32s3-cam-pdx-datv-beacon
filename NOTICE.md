# NOTICE

This repository is a **translated and extended derivative** of the
**ESP32-S3-CAM_PDX DATV Beacon** firmware by **IZ7PDX (Luigi D'Arcangelo, "Photoluis")**:

- Original: https://github.com/Photoluis/Esp32s3-cam-pdx-datv-beacon (tag v1.3.0, 2026-12-01)
- License: **GNU GPL-3.0** (see `LICENSE`). This derivative stays under GPL-3.0, the original copyright notices
  (IZ7PDX) in the source files are kept.

## Changes by DG7NDV

- Italian comments, serial console texts, tools and documents translated to **English**
  (README and dashboard were already multilingual upstream; the translation covers the firmware sources, `tools/`,
  `CHANGELOG.md` and the v1.3.0 documents). No program logic was changed; serial command keywords are unchanged
  (including `SDFORMAT CONFERMO`).
- `console/`: a Qt console (`beacon_konsole.py`) with a local TCP API (`beacon_api.py`, 127.0.0.1:7788) and a German
  documentation page (`Doku_DATV-Bake.html`), by DG7NDV, adapted to the v1.3.0 commands.

This is an unofficial derivative: it is not endorsed by the original author. Transmitting requires an amateur radio
licence; use a band-pass filter or dummy load.

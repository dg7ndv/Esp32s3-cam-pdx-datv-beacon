# PDX Beacon Studio

Windows app (under development, phase A1) to prepare the beacon test cards and upload them to the board, without the
command line. It uses the same tools as the repository: `make_es.py`, `make_bg.py`, the protocol of `upload_media.py` and the
dashboard APIs.

## Tabs

**Test card .bin**
- drag in a video (MP4, MOV, MKV, AVI…) or an image (JPG, PNG…) and see the frame as it will go on air;
- choose the start point, the loop length (19.2 s × 1–5) and the 16:9 framing (fill by cropping, or whole
  with black bars);
- audio: 1 kHz tone, the video's audio or an audio file, 32–64 kbit/s;
- minimum SR and most robust FEC it will be transmitted with: the video bitrate depends on them;
- QRZ / frequency text and band with the frame counter, optional;
- conservative estimate of the size against the 3 MB and of the video bitrate, updated while the settings are changed;
- at the end: preview of the `.bin` (rebuilt as MP4: it is exactly what the beacon will transmit) and direct hand-over
  to the upload.

- optional remote control: the tones of a channel CH00–CH20 added to the audio (program cleaned below 280 Hz),
  verified at the end with the beacon's recognizer.

**Remote control** (part 2, not yet published)
- table of the 21 channels (CTCSS tone pairs 91.5–210.7 Hz), level per tone (−24 dBFS default);
- outputs: tones-only WAV in a loop without clicks (audio input of the transmitter), MP4 test slide with QRZ (MEDIA
  file of the Pd4), MP4 from a user video with the tones added, test card .bin (goes to the Test card tab);
- every file created is verified with the same recognizer as the beacon (1.9 s windows, S/N per tone);
- "Verify a file": any WAV/MP4/TS/.bin, even a TS recorded by the receiver.
- Logic in `tele_core.py`, test `test_tele_core.py` (WAV, slide, video, 4 test cards, loop wrap, false alarms).

**Upload to the beacon**
- via **Wi-Fi** (PC connected to `<QRZ>-BEACON`, dashboard at 192.168.4.1) or via **USB** (COM port of the board);
- board status (files present), upload of the custom video or custom image (JPG/PNG images
  are converted automatically to 320x180), deletion of the custom files;
- the TX must be stopped.

## Start (development)

```
cd tools
python -m venv .venv
.venv\Scripts\python -m pip install PySide6 numpy pyserial
.venv\Scripts\python studio\pdx_studio.py
```

ffmpeg with libx265 is required (e.g. `winget install Gyan.FFmpeg`). Test of the core without a board:
`.venv\Scripts\python studio\test_studio_core.py`.

The single `.exe` package (PyInstaller, with ffmpeg inside) will come at the end of phase A1.

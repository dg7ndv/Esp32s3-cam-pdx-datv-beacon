# Beacon remote control with sub-audio tone pairs (part 2)

Goal: control a beacon in Parrot mode remotely with the audio of an ordinary DATV transmission (Portsdown 4 or
any other transmitter), without data links. The beacon receives the station as the Parrot already does. If it finds in the
audio the tone pair of a channel and the station's callsign (SDT) is among the authorized ones:

1. it transmits the reply with the QRK and, highlighted, the recognized command (e.g. **OK CH05 BEACON OFF IN 10 SECONDS**);
2. right after the reply it executes the function assigned to the channel.

The channel → function assignment and the list of authorized callsigns are set from the dashboard.

## Status

| Phase | Content | Status |
|---|---|---|
| **T0** | tone plan, generator, recognizer and test bench on the PC | [OK TESTED on the PC] 1050/1050 |
| **T1** | decoding of the received audio (AAC/MP2) and recognition in C on the ESP32-S3, on the Parrot capture | [OK TESTED on board B, without RF] |
| T2 | channel → function table, list of authorized QRZ, dashboard menu | to do |
| T3 | reply with the highlighted command and execution after the reply | to do |
| T4 | RF test with CH00 (user's TX with the audio active) | to do |

## The tones

Seven tones of the CTCSS series: **91.5 · 110.9 · 127.3 · 141.3 · 162.2 · 192.8 · 210.7 Hz**. They were chosen because:
- they are at least 7 Hz from the mains harmonics (50 and 60 Hz);
- doubles, triples, sums and differences of two tones fall at least 8 Hz from a third tone (the hum and distortion of one
  channel do not imitate another);
- between two neighbouring tones there are at least 14 Hz.

Each channel is a **pair** of tones present together. With 7 tones you get exactly 21 pairs, i.e. 21 channels:
**CH00** (test channel) and **CH01–CH20**.

| Channel | Tones (Hz) | Channel | Tones (Hz) | Channel | Tones (Hz) |
|---|---|---|---|---|---|
| CH00 | 91.5 + 110.9 | CH07 | 110.9 + 141.3 | CH14 | 127.3 + 210.7 |
| CH01 | 91.5 + 127.3 | CH08 | 110.9 + 162.2 | CH15 | 141.3 + 162.2 |
| CH02 | 91.5 + 141.3 | CH09 | 110.9 + 192.8 | CH16 | 141.3 + 192.8 |
| CH03 | 91.5 + 162.2 | CH10 | 110.9 + 210.7 | CH17 | 141.3 + 210.7 |
| CH04 | 91.5 + 192.8 | CH11 | 127.3 + 141.3 | CH18 | 162.2 + 192.8 |
| CH05 | 91.5 + 210.7 | CH12 | 127.3 + 162.2 | CH19 | 162.2 + 210.7 |
| CH06 | 110.9 + 127.3 | CH13 | 127.3 + 192.8 | CH20 | 192.8 + 210.7 |

Why low tones and not ultrasound: the AAC at 32–48 kbit/s of DATV transmitters cuts above about 8–10 kHz, while the
tones between 90 and 210 Hz pass intact in AAC and in MP2. At −24 dBFS, under a normal program, on a small loudspeaker
they are barely audible.

## How they are produced and transmitted

Tools in `tools/subtone/` (Python 3 with numpy; ffmpeg for video and formats other than WAV):

```
cd tools/subtone
python make_subtone.py --table                                   channel table
python make_subtone.py --all -o ../out/subtones                  CH00.wav ... CH20.wav
python make_subtone.py --ch 0 --video mio.mp4 -o ../out/mix      video with the tones in the audio
python make_subtone.py --ch 0 --mix musica.wav -o ../out/mix     your own audio + tones (WAV)
python subtone_detect.py ../out/mix/mio_CH00.mp4                 verification: which channel is in the file
```

- **Tones-only WAV**: 48 kHz, 16 bit, mono, 10 s, −24 dBFS per tone. In 10 s every tone makes a whole number of cycles,
  so the file **repeats in a loop without clicks**. They weigh about 1 MB each and will be attached to the release (not in the
  repository).
- **Video with the tones** (`--video`): the video is copied without re-encoding; the tones are added to the original audio.
- **Program cleaning**: when mixing (`--mix`, `--video`), the band below 280 Hz is removed from the program audio,
  so voice and music do not mask the tones. On small loudspeakers it is hardly noticeable. It can be disabled with
  `--no-clean`, but this is not recommended (see the results).

To transmit the command, the tone pair must be present **for the whole transmission** towards the beacon: the Parrot
looks for it in its 2 s capture, which starts after the settling wait. Possible ways:
- **Portsdown 4 or another DATV transmitter**: the channel WAV in a loop on the audio input (from the PC or the phone), or
  a video prepared with `--video` as the source. The transmitter must have **the audio active**: the Portsdown 4
  capture used so far for the Parrot had no audio track at all. [TO BE VERIFIED on the Portsdown 4: audio source and
  codec]
- **From another beacon**: test card prepared with `make_es.py --audio CH05.wav` (or with a mixed audio).

## How the beacon recognizes the channel

The same algorithm is in Python (`tools/subtone/subtone.py`, for the PC and the Studio) and in C on the ESP32-S3
(`firmware/main/subtone_det.c`, from phase T1), with identical results:

0. on the board (`firmware/main/tele_audio.c`): from the TS rebuilt by the Parrot, PAT and PMT are read, the first
   audio stream is taken (AAC ADTS or MPEG audio/MP2; LATM AAC is not handled), the intact PES are reassembled (a PES with a
   lost or wrong packet is discarded and the audio starts again from scratch as a new segment), it is decoded with `esp_audio_codec` and the
   **longest continuous segment** is analyzed;
1. decoded audio (48 kHz or another rate) → FIR low-pass filter at 300 Hz, computed only on the output samples
   → about 1 kHz;
2. Hann window over the whole segment (minimum 0.9 s, at most the ~2 s of the capture) and, separately, over the two halves;
3. Goertzel on the 7 tones; the noise is the median of the power at ±4–9 Hz from each tone;
4. valid channel if:
   - exactly two tones have S/N ≥ 12 dB and the third is at least 8 dB below the weaker of the two;
   - the **levels** of the two tones differ by no more than 15 dB (up to T0 the S/N were compared: with a different
     noise under the two tones it discarded pairs of equal tones) and exceed −60 dBFS;
   - the same two tones have S/N ≥ 8 dB in both halves of the capture (a note or a voice that by chance falls on
     two tones does not last the whole capture).

## Security

- The command is valid only if the **callsign read from the SDT** (service name, as for the Parrot QSO) is in the list
  of authorized QRZ set from the dashboard.
- Remote control can be disabled altogether from the dashboard; every channel can be left without a function.
- The beacon keeps a log of the last commands received (channel, QRZ, MER, time), visible in the dashboard.
- The reply always declares on the air the recognized command, before executing it.

## Results of phase T0 (07/11/2026, PC only)

`python tools/subtone/test_t0.py`: every test goes through a real audio encoder inside a TS (ffmpeg): **AAC 32 kbit/s mono**
like the beacon, **AAC 128 kbit/s stereo**, **MP2 192 kbit/s stereo** like many DATV transmitters. Then it is decoded and a
1.9 s window is taken at an arbitrary point, like the Parrot capture. Programs under the tones: silence, 1 kHz tone of the
beacon, pink noise, synthetic voice (fundamental gliding between 100 and 180 Hz, i.e. harmonics that cross all
the tones), music of the Halloween test card.

| Test | Result |
|---|---|
| 21 channels at −24 dBFS on pink noise and voice, AAC 32k | all recognized |
| Minimum recognized level, CH00 and CH20, 5 programs × 3 codecs | down to −48 dBFS (−36 dBFS in the worst case: pink noise in AAC 128k) |
| False alarms: 930 windows without tones with **raw** programs | none |
| A single tone / three tones | no channel |
| Total | **1050 checks, 0 errors** |

Informational (live microphone, **without** program cleaning, AAC 32k): with a loud voice tones at −18/−24 dBFS are needed,
with music −24/−30 dBFS. This is why the files to be transmitted are prepared with `make_subtone`, which cleans the program.

Full test on the real path: Halloween video → `make_subtone --video` (CH00, −24 dBFS) → H.264 + AAC 32k TS →
`subtone_detect.py`: CH00 in every window, levels read −23.8 / −24.4 dBFS. The same video without tones: no channel
(the music has a strong note exactly at 110.9 Hz, discarded because it is a single tone).

Corrections made during the phase: the check in the two halves required the same complete channel and discarded good captures
(now it asks only for the two tones in each half); with only the 1 kHz tone in AAC 128k the floor below 300 Hz is at −104 dBFS
and any crumb of rounding looked like a tone (now there is the absolute threshold of −60 dBFS).

## Results of phase T1 (08/11/2026, board B, without RF)

Test firmware `v1.3.0-dev-T1` (v1.2.0 + `subtone_det.c` + `tele_audio.c` + `esp_audio_codec`) on board B. After
every Parrot decode (QSO, `PARROTDEC`) the serial port prints a `TONI …` line; for now **recognition only,
no action** (the actions are T2/T3). Test commands: `TONETEST <ch> <dBFS> [s] [noise dBFS]` (synthetic tones in the
C recognizer), `TONEDEC` (again on the last decoded TS). Acceptance test: `python tools/subtone/t1_board_test.py COM5`.

**How much audio is needed** (`tools/subtone/test_t1_window.py`, PC): the Parrot capture lasts 2 s and the useful audio is less.
With tones at −24/−36 dBFS under strong programs, 3 codecs: window 1.0 s → 99.3 % recognized, 1.2 s → 99.6 %,
1.5 s → 99.9 %, 1.9 s → 99.8 %; false alarms **0** over 2000 windows per duration. Minimum on the board: 0.9 s.

| Test on the board | Result |
|---|---|
| TONETEST: 10 cases (channels, −24…−40 dBFS, 0.6–1.9 s, noise down to −10 dBFS, tones at −70 dBFS) | 10/10 as expected; S/N and levels **identical to the Python** (e.g. 77.1/77.1 dB, −24.07/−24.14 dBFS) |
| DVB-S2 capture 333 kS 3/4 Es/N0 10 dB, CH00 −24 dBFS, AAC 32k | QSO IZ7PDX + **CH00**, 1.80 s of audio, S/N 58/55 dB |
| Same, CH13 under cleaned pink noise −20 dBFS rms, AAC 64k | **CH13**, 1.36 s, S/N 44/40 dB |
| Same, no tone, raw pink noise, AAC 32k | **no channel** |
| Same, CH20 −30 dBFS, **MP2** 128k | **CH20**, 1.50 s, S/N 70/70 dB |

Times on the board: extraction + decoding + recognition 180–230 ms (against 20–60 s for the DVB-S2 decoding).
Captures: `tools/subtone/make_t1_captures.py` (uses `tools/parrot/s2_synth.py --audio`).

To do before T4: captures with lost packets (several audio segments), 44.1 kHz audio, check of the audio codec of the
user's Portsdown 4 (it must transmit with the audio active).

## Proposed functions for the channels (to be decided in phase T2)

BEACON OFF in N seconds · resume the cycle · test card STD / VIDEO / IMAGE / LIVE DATA · SR 333 / 500 kS ·
level −3 dB / +3 dB · Parrot OFF · restart · QRK only (no action, for testing). CH00 remains the test channel:
it replies "OK CH00 TEST" without executing anything.

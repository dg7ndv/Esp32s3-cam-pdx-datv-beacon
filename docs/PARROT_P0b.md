# PARROT mode — phase P0b: material for the PiP and choice of the capture

*02/11/2026 — IZ7PDX. PC only: no board, no transmission.*

## What it adds to P0

- **CRC status of every TS packet** received (the CRC-8 of every packet protects the previous one; the first after a
  gap cannot be verified).
- **Intact key picture** (`video_keyframe`): the first key picture (H.264 IDR, H.265 IRAP) whose PES has
  **all** the packets with good CRC and continuity counters in order. If the capture has none, no
  picture: the PiP uses the constellation.
- **PiP of the received signal** (`pip_png`, 160x90): H.264 frame if intact (on the S3 esp_h264 will decode it);
  for H.265 the S3 has no decoder, hence the constellation.
- **Choice of the best capture** (`best_capture`): first those with the CALL read, then without CRC errors, then with a
  key picture, then the highest MER.
- Generator: `--skip` (capture that starts in the middle of a frame and of a GOP), `--keyint` (distance between key pictures),
  `--burst t:duration:dB` (disturbance bursts that destroy some frames).

## Results (7/7)

| Case | CALL | Key picture | PiP | Result |
|---|---|---|---|---|
| H.264, capture in the middle of a frame and of a GOP | IZ7XYZ | H.264, identical to the original | frame | OK |
| H.264, GOP of 3 s, capture of 1.2 s | IZ7XYZ | none (correct) | constellation | OK |
| Worst case: +6 dB bursts every 0.25 s (40% of the frames lost; all the SDTs hit) | none (no false data) | none | constellation | OK |
| H.264, 5 random +6 dB bursts (32 packets with bad CRC) | IZ7XYZ | H.264, identical to the original (the damaged ones discarded) | frame | OK |
| H.265, capture in the middle of a GOP | IZ7XYZ | H.265, identical | constellation (no decoder on the S3) | OK |
| Best of 3 captures (Es/N0 5, 10, 7 dB) | — | — | — | the second (10 dB) chosen: OK |
| Two captures: the first without CALL (SDTs lost), the second clean | —, IZ7XYZ | — | — | the second chosen: OK |

"Identical" = the elementary stream of the extracted picture coincides byte for byte with a key picture of the transmitted
TS. P0 regression: 14/14, identical TS.

## Consequences for the firmware (P2/P3)

- Every capture is 2–2.5 s; **more than one** is needed for each listening: the SDTs arrive every 0.5–2 s depending on the
  transmitter and a disturbance can hit them all in a single capture.
- The key picture must be searched with the rule "PES entirely intact"; the packet CRCs are enough, the BCH is not needed.
- If the transmitter has a GOP longer than the capture, the PiP will be the constellation: this is the correct behaviour.

Files: `tools/parrot/test_p0b.py` (test bench), `s2_rx.py` (`video_keyframe`, `best_capture`, `pip_png`),
`s2_synth.py` (`--skip`, `--keyint`, `--burst`).

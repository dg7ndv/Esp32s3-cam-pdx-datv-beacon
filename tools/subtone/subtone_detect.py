"""ESP32-S3-CAM_PDX DATV Beacon part 2 (IZ7PDX, GPL-3.0) - recognizes the remote-control channel in an audio or a TS.

  python subtone_detect.py file.ts                  scans the file in 1.9 s windows (like the Parrot capture)
  python subtone_detect.py file.wav --start 10      a single window from 10 s
  python subtone_detect.py file.mp4 --win 1.0       shorter windows (margin test)

Accepts anything ffmpeg reads (received TS, MP4, WAV, MP3): uses the first audio track, at 48 kHz mono.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import subtone as st  # noqa: E402
from make_subtone import load_any  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file")
    ap.add_argument("--start", type=float, help="start of the window (s); without: the whole file")
    ap.add_argument("--win", type=float, default=1.9, help="window duration (s), default 1.9")
    a = ap.parse_args()
    x = load_any(Path(a.file))
    n = int(a.win * st.FS)
    starts = [int(a.start * st.FS)] if a.start is not None else range(0, max(1, len(x) - n + 1), n)
    for s in starts:
        r = st.detect(x[s:s + n])
        print(f"{s / st.FS:7.1f} s  {r}")


if __name__ == "__main__":
    main()

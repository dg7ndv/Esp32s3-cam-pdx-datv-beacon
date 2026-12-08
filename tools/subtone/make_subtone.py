"""ESP32-S3-CAM_PDX DATV Beacon part 2 (IZ7PDX, GPL-3.0) - generates the remote-control tones CH00..CH20.

  python make_subtone.py --table                                channel table
  python make_subtone.py --all -o out/subtones                  CH00.wav ... CH20.wav (10 s loop, 48 kHz, -24 dBFS per tone)
  python make_subtone.py --ch 0 --seconds 120 -o out/subtones   a single channel
  python make_subtone.py --ch 0 --mix music.wav -o out/mix     your own audio + tones (48 kHz WAV)
  python make_subtone.py --ch 0 --video my.mp4 -o out/mix      video with the tones added to its audio (ffmpeg needed)

Use in transmission: the tone pair must be present for the whole TX towards the beacon (the Parrot looks for it in the 2 s
of its capture). With the Portsdown 4 or another DATV transmitter: WAV played on the audio input, or the video
prepared with --video. Towards another beacon: make_es.py --audio CHnn.wav (or an audio mixed with --mix).
"""
import argparse
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import subtone as st  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--table", action="store_true", help="print the channel table")
    ap.add_argument("--all", action="store_true", help="all channels CH00..CH20")
    ap.add_argument("--ch", type=int, help="channel 0..20")
    ap.add_argument("--seconds", type=float, default=10.0,
                    help="duration of the tones-only WAVs (default 10 s; with multiples of 10 s they repeat in a loop without clicks)")
    ap.add_argument("--level", type=float, default=-24.0, help="level of each tone in dBFS (default -24)")
    ap.add_argument("--mix", help="WAV to add the tones to (converted to 48 kHz mono if needed, with ffmpeg)")
    ap.add_argument("--video", help="video whose audio gets the tones added (ffmpeg)")
    ap.add_argument("--no-clean", action="store_true",
                    help=f"do not remove the band below {st.CLEAN_HZ:.0f} Hz from the program (not recommended: voice and music mask the tones)")
    ap.add_argument("-o", "--outdir", default="out/subtones")
    a = ap.parse_args()

    if a.table or not (a.all or a.ch is not None):
        print(st.channel_table())
        return
    out = Path(a.outdir)
    chans = range(len(st.CHANNELS)) if a.all else [a.ch]
    for ch in chans:
        if not 0 <= ch < len(st.CHANNELS):
            raise SystemExit("channel 0..20")
        f1, f2 = st.channel_tones(ch)
        if a.mix:
            prog = load_any(Path(a.mix))
            if not a.no_clean:
                prog = st.clean_program(prog)
            x = prog + st.make_pair(ch, len(prog) / st.FS, a.level)
            peak = np.max(np.abs(x))
            if peak > 0.99:
                x *= 0.99 / peak
                print(f"  warning: peak above 0 dBFS, lowered by {20 * np.log10(peak / 0.99):.1f} dB")
            p = out / f"{Path(a.mix).stem}_CH{ch:02d}.wav"
            st.write_wav(p, x)
        elif a.video:
            p = out / f"{Path(a.video).stem}_CH{ch:02d}.mp4"
            add_to_video(Path(a.video), ch, a.level, p, clean=not a.no_clean)
        else:
            p = out / f"CH{ch:02d}.wav"
            st.write_wav(p, st.make_pair(ch, a.seconds, a.level))
        print(f"CH{ch:02d}  {f1:.1f} + {f2:.1f} Hz  ->  {p}")


def ffmpeg() -> str:
    exe = shutil.which("ffmpeg")
    if not exe:
        raise SystemExit("ffmpeg not found")
    return exe


def load_any(path: Path) -> np.ndarray:
    """any audio -> float 48 kHz mono"""
    if path.suffix.lower() == ".wav":
        try:
            x, fs = st.read_wav(path)
            if fs == st.FS:
                return x
        except Exception:
            pass
    r = subprocess.run([ffmpeg(), "-v", "error", "-i", str(path), "-ac", "1", "-ar", str(st.FS), "-f", "s16le", "-"],
                       capture_output=True, check=True)
    return np.frombuffer(r.stdout, "<i2").astype(np.float64) / 32768


def add_to_video(src: Path, ch: int, level: float, dst: Path, clean: bool = True) -> None:
    """adds the tone pair to the video's audio (or uses it alone if the video is silent); video copied without re-encoding.
    With clean the video's audio loses the band below CLEAN_HZ (ffmpeg high-pass at 280 Hz, 8 poles)"""
    dst.parent.mkdir(parents=True, exist_ok=True)
    f1, f2 = st.channel_tones(ch)
    amp = 10 ** (level / 20)
    tones = (f"aevalsrc={amp:.6f}*sin(2*PI*{f1}*t)+{amp:.6f}*sin(2*PI*{f2}*t+1):s={st.FS}:c=mono")
    probe = subprocess.run([ffmpeg(), "-v", "error", "-i", str(src), "-map", "0:a:0", "-t", "0.1", "-f", "null", "-"],
                           capture_output=True)
    has_audio = probe.returncode == 0
    if has_audio:
        hp = ",".join([f"highpass=f={st.CLEAN_HZ:.0f}"] * 4) + "," if clean else ""
        fc = (f"[0:a:0]aresample={st.FS},aformat=sample_rates={st.FS}:channel_layouts=mono,{hp}anull[p];{tones}[t];"
              "[p][t]amix=inputs=2:duration=first:normalize=0[a]")
    else:
        fc = f"{tones}[a]"
    cmd = [ffmpeg(), "-y", "-v", "error", "-i", str(src), "-filter_complex", fc, "-map", "0:v:0", "-map", "[a]",
           "-c:v", "copy", "-c:a", "aac", "-b:a", "128k", "-ar", str(st.FS), "-shortest", str(dst)]
    subprocess.run(cmd, check=True)


if __name__ == "__main__":
    main()

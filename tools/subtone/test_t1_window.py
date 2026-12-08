"""T1 - how much the recognizer window can be shortened (python test_t1_window.py).

On the board the useful audio is that of the 2 s Parrot capture, minus the lost frames: we need to know whether the
recognizer holds with 1.0-1.5 s. For each duration: recognitions on tones at -24 and -36 dBFS over a cleaned
program (synthetic voice, strong pink noise) and false alarms on raw programs (not cleaned, without tones), after
AAC 32k mono, AAC 128k stereo, MP2 192k. Report in tools/out/subtone_t1/report_window.txt.
"""
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import subtone as st  # noqa: E402
from make_subtone import ffmpeg  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "out" / "subtone_t1"
OUT.mkdir(parents=True, exist_ok=True)
FS = st.FS
SECS = 24.0
rng = np.random.default_rng(7)
N = int(SECS * FS)
t = np.arange(N) / FS

def pink(n):
    w = np.fft.rfft(rng.standard_normal(n))
    f = np.fft.rfftfreq(n, 1 / FS)
    w[1:] /= np.sqrt(f[1:])
    w[0] = 0
    x = np.fft.irfft(w, n)
    return x / np.std(x)

def voice(n):
    """glottal pulses varying at 100-180 Hz + formants: a lot of energy below 300 Hz"""
    f0 = 140 + 40 * np.sin(2 * np.pi * 0.7 * t[:n])
    ph = np.cumsum(f0 / FS)
    src = (np.mod(ph, 1.0) < 0.08).astype(float)
    env = (np.sin(2 * np.pi * 2.5 * t[:n]) > -0.3).astype(float)
    y = np.convolve(src * env, np.hanning(60), "same")
    for fc in (500, 1500, 2500):
        y += 0.3 * np.sin(2 * np.pi * fc * t[:n]) * env * src.mean()
    return y / (np.std(y) + 1e-12)

def music(n):
    y = np.zeros(n)
    for k, f in enumerate((82.4, 110.0, 146.8, 196.0, 246.9, 329.6)):     # guitar strings: in the tone band
        y += np.sin(2 * np.pi * f * t[:n] + k) * (0.6 + 0.4 * np.sin(2 * np.pi * (0.3 + 0.1 * k) * t[:n]))
    return y / np.std(y)

PROGRAMS = {"voce": voice(N), "rumore_rosa": pink(N), "musica_bassi": music(N)}
CODECS = {"aac32": ["-c:a", "aac", "-b:a", "32k", "-ac", "1"],
          "aac128st": ["-c:a", "aac", "-b:a", "128k", "-ac", "2"],
          "mp2_192": ["-c:a", "mp2", "-b:a", "192k", "-ac", "2"]}
WINDOWS = (1.0, 1.2, 1.5, 1.9)


def codec_roundtrip(x, name):
    wav, enc = OUT / "in.wav", OUT / ("enc.mka")
    st.write_wav(wav, np.clip(x, -1, 1))
    subprocess.run([ffmpeg(), "-y", "-v", "error", "-i", str(wav), *CODECS[name], str(enc)], check=True)
    r = subprocess.run([ffmpeg(), "-v", "error", "-i", str(enc), "-ac", "1", "-ar", str(FS), "-f", "s16le", "-"],
                       capture_output=True, check=True)
    return np.frombuffer(r.stdout, "<i2").astype(float) / 32768


def scan(x, win, step=0.7):
    n, s = int(win * FS), int(step * FS)
    return [st.detect(x[i:i + n]) for i in range(int(0.5 * FS), len(x) - n, s)]


lines = []
summary = {}
for codec in CODECS:
    for pname, p in PROGRAMS.items():
        prog = 10 ** (-12 / 20) * p                                          # strong program: -12 dBFS rms
        raw = codec_roundtrip(prog, codec)
        for win in WINDOWS:                                                  # false alarms: raw program, no tone
            fa = sum(r.channel is not None for r in scan(raw, win))
            summary.setdefault(win, {"hit": 0, "tot": 0, "fa": 0, "fa_tot": 0})
            summary[win]["fa"] += fa
            summary[win]["fa_tot"] += len(scan(raw, win))
        for level in (-24, -36):
            for ch in (0, 9, 20):
                y = st.clean_program(prog) + st.make_pair(ch, SECS, level)[:N]
                dec = codec_roundtrip(y, codec)
                for win in WINDOWS:
                    rs = scan(dec, win)
                    hit = sum(r.channel == ch for r in rs)
                    wrong = sum(r.channel not in (None, ch) for r in rs)
                    summary[win]["hit"] += hit
                    summary[win]["tot"] += len(rs)
                    summary[win]["fa"] += wrong
                    if hit < len(rs) or wrong:
                        lines.append(f"{codec:9s} {pname:12s} {level} dBFS CH{ch:02d} win {win} s: {hit}/{len(rs)}"
                                     f"{f', WRONG {wrong}' if wrong else ''}  e.g. {[r for r in rs if r.channel != ch][:1]}")
        print(f"{codec} {pname} done", flush=True)

rep = ["T1 - recognitions per window duration (tones -24/-36 dBFS, cleaned program -12 dBFS rms)", ""]
for win, s in summary.items():
    rep.append(f"window {win:.1f} s: recognized {s['hit']}/{s['tot']} ({100 * s['hit'] / s['tot']:.1f}%), "
               f"false or wrong {s['fa']} out of {s['fa_tot'] + s['tot']} windows")
rep += ["", "imperfect cases:"] + (lines or ["none"])
(OUT / "report_window.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
print("\n".join(rep[:2 + len(WINDOWS)]))
print(f"imperfect cases: {len(lines)}")

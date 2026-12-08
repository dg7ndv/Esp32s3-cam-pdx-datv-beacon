"""T1 - test DVB-S2 captures with the remote-control tones in the audio (python make_t1_captures.py).

For each case: audio WAV (tones +/- program) -> H.264 TS + audio (s2_synth.py --audio) -> .cs8 capture at 1 Msps
to load onto the board with tools/parrot/rx_load.py; then PARROTDEC on the board prints the TONI line.
Output in tools/out/subtone_t1/cap_*.cs8 and the list with the expected result in cases.txt.
"""
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "studio"))
import subtone as st  # noqa: E402

OUT = HERE.parent / "out" / "subtone_t1"
OUT.mkdir(parents=True, exist_ok=True)
SYNTH = HERE.parent / "parrot" / "s2_synth.py"
SECS = 10.0
N = int(SECS * st.FS)
rng = np.random.default_rng(3)


def pink(level_dbfs):
    w = np.fft.rfft(rng.standard_normal(N))
    f = np.fft.rfftfreq(N, 1 / st.FS)
    w[1:] /= np.sqrt(f[1:])
    w[0] = 0
    x = np.fft.irfft(w, N)
    return x / np.std(x) * 10 ** (level_dbfs / 20)


def tones(ch, level):
    return st.make_pair(ch, SECS, level)[:N]


# name, audio, codec, kbit/s, expected channel (None = none), note
CASES = [
    ("ch00_aac32", tones(0, -24), "aac", 32, 0, "tones only CH00 -24 dBFS, AAC 32k mono"),
    ("ch13_prog_aac64", st.clean_program(pink(-20)) + tones(13, -24), "aac", 64, 13,
     "CH13 -24 dBFS + cleaned pink noise -20 dBFS rms, AAC 64k"),
    ("none_prog_aac32", pink(-20), "aac", 32, None, "no tone, raw pink noise -20 dBFS rms (false alarm?)"),
    ("ch20_mp2", tones(20, -30), "mp2", 128, 20, "CH20 -30 dBFS, MP2 128k"),
]

lines = []
for name, x, codec, kb, expect, note in CASES:
    wav = OUT / f"audio_{name}.wav"
    st.write_wav(wav, np.clip(x, -1, 1))
    cap = OUT / f"cap_{name}.cs8"
    subprocess.run([sys.executable, str(SYNTH), "--call", "IZ7PDX", "--sr", "333000", "--fec", "3/4", "--esn0", "10",
                    "--seconds", "1.85", "--lead", "0.05", "--tail", "0.05", "--skip", "0.3",
                    "--audio", str(wav), "--acodec", codec, "--abitrate", str(kb),
                    "--keep-ts", str(OUT / f"ts_{name}.ts"), "-o", str(cap)], check=True)
    lines.append(f"{cap.name}\texpected {('CH%02d' % expect) if expect is not None else 'no channel'}\t{note}")
    print(lines[-1], flush=True)
(OUT / "cases.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")

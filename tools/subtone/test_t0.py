"""ESP32-S3-CAM_PDX DATV Beacon part 2 (IZ7PDX, GPL-3.0) - phase T0: tones and recognizer on the PC, without hardware.

Programs with energy in the tone band (pink noise, voice, music) are cleaned below 280 Hz as make_subtone does
when it mixes; false alarms, instead, are tested on the raw programs. Test 5 measures, for information only, the case
of the live microphone without cleaning.

Each test goes through a real audio encoder inside a TS (ffmpeg: AAC 32 kbit/s mono like the beacon, AAC 128 kbit/s
stereo, MP2 192 kbit/s like many DATV transmitters), then it is decoded and a 1.9 s window is taken at an arbitrary
point, as the Parrot will do with its 2 s capture.

  python test_t0.py            all tests (a few minutes)
  python test_t0.py --quick    AAC 32k only and fewer windows
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import subtone as st  # noqa: E402
from make_subtone import ffmpeg, load_any  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "out" / "subtone_t0"
FS = st.FS
RNG = np.random.default_rng(20261107)
CODECS = {"aac32": ["-c:a", "aac", "-b:a", "32k", "-ac", "1"],
          "aac128": ["-c:a", "aac", "-b:a", "128k", "-ac", "2"],
          "mp2_192": ["-c:a", "mp2", "-b:a", "192k", "-ac", "2"]}


# ------------------------------------------------------------------------------------------------- programs

def silence(sec):
    return np.zeros(int(sec * FS))


def beacon_tone(sec):
    t = np.arange(int(sec * FS)) / FS
    return 10 ** (-12 / 20) * np.sin(2 * np.pi * 1000 * t)


def pink(sec, rms_db=-20.0):
    n = int(sec * FS)
    spec = np.fft.rfft(RNG.standard_normal(n))
    f = np.fft.rfftfreq(n, 1 / FS)
    spec[1:] /= np.sqrt(f[1:])
    spec[0] = 0
    x = np.fft.irfft(spec, n)
    return x / np.sqrt(np.mean(x ** 2)) * 10 ** (rms_db / 20)


def speech(sec, rms_db=-20.0):
    """synthetic voice: glottal pulses with a fundamental gliding between 100 and 180 Hz (the harmonics cross all
    the tones) + hiss, modulated at syllables of ~4 Hz"""
    n = int(sec * FS)
    t = np.arange(n) / FS
    f0 = 140 + 40 * np.sin(2 * np.pi * 0.31 * t) + 10 * np.sin(2 * np.pi * 1.7 * t)
    ph = 2 * np.pi * np.cumsum(f0) / FS
    voiced = sum(np.sin(k * ph) / k for k in range(1, 25))
    env = np.clip(np.sin(2 * np.pi * 4.1 * t + 2 * np.sin(2 * np.pi * 0.7 * t)), 0, None) ** 1.5
    x = env * (voiced + 0.3 * pink(sec, 0))
    return x / np.sqrt(np.mean(x ** 2)) * 10 ** (rms_db / 20)


def halloween(sec):
    """real music of the project (organ, theremin, bells): make_halloween.py, repeated up to the duration"""
    wav = OUT / "halloween.wav"
    if not wav.exists():
        mk = Path(__file__).resolve().parent.parent / "make_halloween.py"
        subprocess.run([sys.executable, str(mk), "-o", str(OUT / "halloween.mp4")], check=True, capture_output=True)
    x = load_any(wav)
    x = np.tile(x, int(np.ceil(sec * FS / len(x))))[:int(sec * FS)]
    return x / np.max(np.abs(x)) * 10 ** (-3 / 20)


PROGRAMS = {"silenzio": silence, "tono1k": beacon_tone, "rosa": pink, "voce": speech, "halloween": halloween}


# ------------------------------------------------------------------------------------------------- chain

def through_codec(x, codec):
    with tempfile.TemporaryDirectory() as td:
        wav, ts = Path(td) / "a.wav", Path(td) / "a.ts"
        st.write_wav(wav, np.clip(x, -1, 1))
        subprocess.run([ffmpeg(), "-y", "-v", "error", "-i", str(wav), *CODECS[codec], "-ar", str(FS), "-f", "mpegts",
                        str(ts)], check=True)
        return load_any(ts)


def windows(y, k, win=1.9):
    n = int(win * FS)
    lo, hi = int(1.0 * FS), len(y) - n - int(0.5 * FS)
    return [y[s:s + n] for s in RNG.integers(lo, hi, k)]


def run(quick):
    OUT.mkdir(parents=True, exist_ok=True)
    codecs = ["aac32"] if quick else list(CODECS)
    sec = 20.0
    fails, lines = 0, []

    def check(name, got, want):
        nonlocal fails
        ok = got == want
        fails += not ok
        lines.append(f"{'ok  ' if ok else 'ERR '} {name}: expected {want}, found {got}")
        return ok

    raw = {k: f(sec) for k, f in PROGRAMS.items()}
    # like make_subtone --mix / --video: the tone band is removed from the program (silence and 1 kHz tone unchanged)
    progs = {k: (st.clean_program(v) if k in ("rosa", "voce", "halloween") else v) for k, v in raw.items()}

    # 1) all channels, -24 dBFS per tone, on pink noise and on voice, AAC 32k
    print("1) 21 channels at -24 dBFS on pink noise and voice (AAC 32k)")
    for pname in ("rosa", "voce"):
        for ch in range(len(st.CHANNELS)):
            y = through_codec(progs[pname] + st.make_pair(ch, sec, -24), "aac32")
            for i, w in enumerate(windows(y, 1 if quick else 2)):
                check(f"CH{ch:02d} {pname} #{i}", st.detect(w).channel, ch)

    # 2) minimum recognized level, CH00 and CH20, per program and codec
    print("2) minimum level per program and codec")
    levels = [-24, -30, -36, -42, -48]
    table = {}
    for codec in codecs:
        for pname, prog in progs.items():
            for ch in (0, 20):
                best = None
                for lv in levels:
                    y = through_codec(prog + st.make_pair(ch, sec, lv), codec)
                    if all(st.detect(w).channel == ch for w in windows(y, 3 if quick else 5)):
                        best = lv
                    else:
                        break
                table[(codec, pname, ch)] = best
                if pname != "silenzio":
                    check(f"level CH{ch:02d} {pname} {codec} (minimum {best} dBFS) holds -30 dBFS",
                          best is not None and best <= -30, True)

    # 3) false alarms: programs without tones, all 1.9 s windows
    print("3) false alarms without tones")
    fa_total = 0
    for codec in codecs:
        for pname in PROGRAMS:
            y = through_codec(PROGRAMS[pname](60.0), codec)
            n = int(1.9 * FS)
            for s in range(0, len(y) - n, n // 2):
                r = st.detect(y[s:s + n])
                fa_total += 1
                check(f"false alarm {pname} {codec} {s / FS:.1f}s", r.channel, None) or lines.append(f"     {r}")
    # 4) a single tone and three tones: no channel
    print("4) single tone / three tones")
    for pname in ("rosa", "voce"):
        t = np.arange(int(sec * FS)) / FS
        one = 10 ** (-24 / 20) * np.sin(2 * np.pi * st.TONES_HZ[3] * t)
        three = one + st.make_pair(0, sec, -24)
        for name, extra in (("one tone", one), ("three tones", three)):
            y = through_codec(progs[pname] + extra, "aac32")
            for i, w in enumerate(windows(y, 3)):
                check(f"{name} {pname} #{i}", st.detect(w).channel, None)

    # 5) informational: live microphone WITHOUT program cleaning (raw voice and music), minimum level
    print("5) informational: raw program (live microphone), AAC 32k")
    live = {}
    for pname in ("voce", "halloween"):
        for ch in (0, 20):
            best = None
            for lv in (-12, -18, -24, -30):
                y = through_codec(raw[pname] + st.make_pair(ch, sec, lv), "aac32")
                if all(st.detect(w).channel == ch for w in windows(y, 5)):
                    best = lv
                else:
                    break
            live[(pname, ch)] = best

    rep = OUT / "report_t0.txt"
    head = ["Minimum recognized level (dBFS per tone, in all windows):",
            f"{'codec':8} {'program':10} {'CH00':>6} {'CH20':>6}"]
    for codec in codecs:
        for pname in PROGRAMS:
            head.append(f"{codec:8} {pname:10} {str(table[(codec, pname, 0)]):>6} {str(table[(codec, pname, 20)]):>6}")
    head.append(f"Windows without tones tried: {fa_total} (raw programs, not cleaned)")
    head.append("Informational, raw program (live microphone), AAC 32k, minimum level:")
    for (pname, ch), lv in live.items():
        head.append(f"  {pname:10} CH{ch:02d} {lv}")
    rep.write_text("\n".join(head + [""] + lines) + "\n", encoding="utf-8")
    print("\n".join(head))
    print(f"\n{sum(l.startswith('ok') for l in lines)} ok, {fails} errors  ->  {rep}")
    for l in lines:
        if l.startswith("ERR"):
            print(l)
    return fails


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    sys.exit(1 if run(ap.parse_args().quick) else 0)

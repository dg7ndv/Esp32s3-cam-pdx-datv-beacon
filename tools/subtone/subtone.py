"""ESP32-S3-CAM_PDX DATV Beacon part 2 (IZ7PDX, GPL-3.0) - remote control with pairs of sub-audio tones.

Tone plan (phase T0):
- 7 tones of the CTCSS series, chosen so that: they are at least 7 Hz from the mains harmonics (50/60 Hz); doubles, triples,
  sums and differences of two tones fall at least 8 Hz from a third tone; two neighbouring tones are at least 14 Hz apart.
- 7 tones -> 21 pairs = 21 channels, CH00 (test) ... CH20. Each channel = two tones together, continuous for the whole TX.

Recognition (the same algorithm will go into C on the ESP32-S3, after decoding the received AAC):
1. PCM 48 kHz -> FIR low-pass filter (300 Hz) computed only on the output samples -> 1 kHz;
2. Hann window on the capture (~1.9 s of audio in the 2 s of the Parrot) and, separately, on its two halves;
3. Goertzel on the 7 tones; noise = median of the power at +-4..9 Hz from each tone (away from the other tones);
4. valid channel if: exactly two tones with S/N >= SNR_MIN, the third at least GAP_DB below the weaker of the two,
   the two tones within TWIST_DB of each other and above ABS_MIN_DBFS, and the same two tones with S/N >= HALF_SNR_DB in each of the two halves.
"""
from __future__ import annotations

import itertools
import wave
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

TONES_HZ = (91.5, 110.9, 127.3, 141.3, 162.2, 192.8, 210.7)
CHANNELS = tuple(itertools.combinations(range(len(TONES_HZ)), 2))   # CH00 = (0, 1) ... CH20 = (5, 6)
FS = 48000
FS_LOW = 1000
DECIM = FS // FS_LOW

SNR_MIN_DB = 12.0       # minimum S/N of each of the two tones
GAP_DB = 8.0            # the third tone must be at least this far below the weaker of the two
TWIST_DB = 15.0         # maximum level difference between the two tones (AAC at 32k can attenuate one under the voice)
ABS_MIN_DBFS = -60.0    # absolute minimum level of each tone (below it there is only the codec's rounding noise)
HALF_SNR_DB = 8.0       # minimum S/N of each of the two tones in each of the two halves of the capture
NOISE_OFFSETS_HZ = (4, 5, 6, 7, 8, 9)


def channel_tones(ch: int) -> tuple[float, float]:
    a, b = CHANNELS[ch]
    return TONES_HZ[a], TONES_HZ[b]


def channel_table() -> str:
    rows = [f"CH{ch:02d}  {f1:6.1f} + {f2:6.1f} Hz" for ch, (f1, f2) in ((c, channel_tones(c)) for c in range(len(CHANNELS)))]
    return "\n".join(rows)


# ------------------------------------------------------------------------------------------------- generation

def loopable(seconds: float) -> bool:
    """True if in 'seconds' all the tones make a whole number of cycles (e.g. 10 s): the repeated WAV does not click"""
    return all(abs(f * seconds - round(f * seconds)) < 1e-6 for f in TONES_HZ) and abs(seconds * FS - round(seconds * FS)) < 1e-6


def make_pair(ch: int, seconds: float, level_dbfs: float = -24.0, fs: int = FS, fade_s: float | None = None) -> np.ndarray:
    """tone pair of the channel, each at level_dbfs (peak amplitude). Soft ramps at the start and the end, except
    when the duration is "loopable" (multiple of 10 s): then the file repeats without clicks and the ramps are not needed"""
    if fade_s is None:
        fade_s = 0.0 if loopable(seconds) else 0.05
    n = int(round(seconds * fs))
    t = np.arange(n) / fs
    amp = 10 ** (level_dbfs / 20)
    f1, f2 = channel_tones(ch)
    x = amp * (np.sin(2 * np.pi * f1 * t) + np.sin(2 * np.pi * f2 * t + 1.0))
    k = int(fade_s * fs)
    if k and n > 2 * k:
        r = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, k))
        x[:k] *= r
        x[-k:] *= r[::-1]
    return x


CLEAN_HZ = 280.0        # below this frequency the program is removed when the tones are mixed in


def clean_program(x: np.ndarray, fs: int = FS, edge_hz: float = CLEAN_HZ) -> np.ndarray:
    """removes the tone band from the program (steep high-pass: 0 below 240 Hz, ramp up to edge_hz), so voice and
    music do not mask the tones; on small loudspeakers the difference is hardly audible"""
    n = len(x)
    if n == 0:
        return x
    spec = np.fft.rfft(x)
    f = np.fft.rfftfreq(n, 1 / fs)
    g = np.clip((f - 240.0) / (edge_hz - 240.0), 0, 1)
    spec *= 0.5 - 0.5 * np.cos(np.pi * g)
    return np.fft.irfft(spec, n)


def write_wav(path: Path, x: np.ndarray, fs: int = FS) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    pcm = np.clip(np.round(x * 32767), -32768, 32767).astype("<i2")
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(pcm.tobytes())


def read_wav(path: Path) -> tuple[np.ndarray, int]:
    with wave.open(str(path), "rb") as w:
        fs, ch, sw, n = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()
        raw = w.readframes(n)
    if sw != 2:
        raise ValueError("16-bit WAV only")
    x = np.frombuffer(raw, "<i2").astype(np.float64) / 32768
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    return x, fs


# ------------------------------------------------------------------------------------------------- recognition

def _lowpass_taps(fs: int = FS, cutoff: float = 300.0, ntaps: int = 481) -> np.ndarray:
    m = np.arange(ntaps) - (ntaps - 1) / 2
    h = np.sinc(2 * cutoff / fs * m) * np.blackman(ntaps)
    return h / h.sum()


_TAPS = _lowpass_taps()


def to_1khz(x: np.ndarray, fs: int = FS) -> np.ndarray:
    """low-pass + decimation to 1 kHz, computing the FIR only at the output points (as the ESP will do)"""
    if fs != FS:
        raise ValueError("48 kHz audio is required (that of the DATV AAC)")
    n = len(_TAPS)
    starts = np.arange(0, len(x) - n + 1, DECIM)
    if len(starts) == 0:
        return np.zeros(0)
    idx = starts[:, None] + np.arange(n)[None, :]
    return x[idx] @ _TAPS[::-1]


def goertzel_power(y: np.ndarray, f: float, fs: int = FS_LOW) -> float:
    w = 2 * np.pi * f / fs
    c = 2 * np.cos(w)
    s1 = s2 = 0.0
    for v in y:
        s0 = v + c * s1 - s2
        s2, s1 = s1, s0
    return (s1 * s1 + s2 * s2 - c * s1 * s2) / (len(y) ** 2)


def _power(y: np.ndarray, f: float) -> float:
    """like goertzel_power (same value), but vectorized for the PC"""
    t = np.arange(len(y)) / FS_LOW
    z = np.dot(y, np.exp(-2j * np.pi * f * t))
    return float(abs(z) ** 2) / (len(y) ** 2)


@dataclass
class Result:
    channel: int | None
    snr_db: list[float] = field(default_factory=list)
    level_dbfs: list[float] = field(default_factory=list)
    halves: tuple = (None, None)
    reason: str = ""

    def __str__(self) -> str:
        s = " ".join(f"{f:.1f}:{v:5.1f}" for f, v in zip(TONES_HZ, self.snr_db))
        ch = f"CH{self.channel:02d}" if self.channel is not None else "no channel"
        lv = ""
        if self.channel is not None:
            a, b = CHANNELS[self.channel]
            lv = f"  levels {self.level_dbfs[a]:.1f}/{self.level_dbfs[b]:.1f} dBFS"
        return f"{ch}  ({self.reason}){lv}  S/N dB  {s}"


def _snr_db(y: np.ndarray, levels: list | None = None) -> list[float]:
    """S/N of each tone; if levels is a list, the peak level of each tone in dBFS is appended to it
    (Hann window: gain 0.5, so amplitude A -> |Z|/N = A/4)"""
    yw = (y - y.mean()) * np.hanning(len(y))
    out = []
    for f in TONES_HZ:
        refs = [f + s * d for d in NOISE_OFFSETS_HZ for s in (-1, 1)]
        refs = [r for r in refs if min(abs(r - g) for g in TONES_HZ) >= 3.5]
        noise = float(np.median([_power(yw, r) for r in refs])) + 1e-20
        p = _power(yw, f)
        out.append(10 * np.log10(p / noise + 1e-20))
        if levels is not None:
            levels.append(10 * np.log10(p + 1e-30) + 20 * np.log10(4))
    return out


def _decide(snr: list[float], lev: list[float]) -> tuple[int | None, str]:
    order = np.argsort(snr)[::-1]
    a, b, c = (int(i) for i in order[:3])
    if snr[b] < SNR_MIN_DB:
        return None, "fewer than two tones"
    if snr[c] > snr[b] - GAP_DB:
        return None, "more than two tones"
    if abs(lev[a] - lev[b]) > TWIST_DB:       # T1: on the levels, not on the S/N (the noise under the two tones may differ)
        return None, "tones too different"
    return CHANNELS.index(tuple(sorted((a, b)))), "ok"


def detect(x: np.ndarray, fs: int = FS) -> Result:
    y = to_1khz(x, fs)
    if len(y) < 800:
        return Result(None, [0.0] * len(TONES_HZ), [-200.0] * len(TONES_HZ), reason="audio too short")
    lev: list[float] = []
    snr = _snr_db(y, lev)
    ch, why = _decide(snr, lev)
    if ch is None:
        return Result(None, snr, lev, reason=why)
    a, b = CHANNELS[ch]
    if min(lev[a], lev[b]) < ABS_MIN_DBFS:
        return Result(None, snr, lev, reason="tones below the minimum level")
    # the two tones must be present in both halves (S/N >= HALF_SNR_DB): a passing sound (note, voice) that by
    # chance falls on two tones does not last the whole capture. In the halves the third tone is not checked (lower resolution).
    h = len(y) // 2
    s1, s2 = _snr_db(y[:h]), _snr_db(y[h:])
    halves = (round(min(s1[a], s1[b]), 1), round(min(s2[a], s2[b]), 1))
    if min(halves) < HALF_SNR_DB:
        return Result(None, snr, lev, halves, "tones not present for the whole capture")
    return Result(ch, snr, lev, halves, why)

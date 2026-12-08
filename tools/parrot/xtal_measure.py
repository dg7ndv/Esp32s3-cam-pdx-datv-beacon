"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - crystal drift measurement of a board (15/11/2026).

The board under test (--tx) transmits a CW carrier and writes the chip temperature every second (CWT lines); the
reference board (--rx) records every --interval s a capture of --ms ms with the LO 100 kHz below the carrier (away from the
DC) and here the tone frequency is measured with the FFT. Result: CSV time / temperature / offset and the estimate
p0, c1, c2 of the correction (xtal_cal). The measurements are RELATIVE to the crystal of the reference board.

WARNING: the --tx board TRANSMITS. --tx-ok is required (only with the operator's authorization).
Usage: python xtal_measure.py --tx COM8 --rx COM5 --mhz 2375 --level -30dB --minutes 15 --tx-ok
"""
import argparse
import csv
import threading
import time
from pathlib import Path

import numpy as np
import serial

import rx_stream as rs

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
LO_BELOW_HZ = 100_000


class TxReader(threading.Thread):
    """reads the lines of the board under test: last temperature and correction, start/end of the CW"""

    def __init__(self, p):
        super().__init__(daemon=True)
        self.p, self.temp, self.ppm, self.corr, self.on, self.lines = p, None, None, None, False, []
        self.stop_req = False

    def run(self):
        buf = b""
        while not self.stop_req:
            buf += self.p.read(4096)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.decode("utf-8", "replace").strip()
                if not s:
                    continue
                self.lines.append(s)
                if "CWT " in s:
                    w = s[s.find("CWT "):].split()
                    try:
                        self.temp, self.ppm, self.corr = float(w[3]), float(w[6]), int(w[9])
                    except (IndexError, ValueError):
                        pass
                elif "TX ON CW" in s:
                    self.on = True
                    print("TX:", s, flush=True)
                elif "TX OFF" in s or "ERR" in s:
                    self.on = False
                    print("TX:", s, flush=True)


def tone_hz(data, fs):
    x = np.frombuffer(data, np.int8).astype(np.float32)
    z = (x[0::2] - x[0::2].mean()) + 1j * (x[1::2] - x[1::2].mean())
    n = len(z)
    w = np.hanning(n)
    s = np.abs(np.fft.fftshift(np.fft.fft(z * w))) ** 2
    f = (np.arange(n) - n // 2) * fs / n
    s[np.abs(f) < 20_000] = 0                       # DC and radio hump around the LO
    k = int(np.argmax(s))
    if 0 < k < n - 1:                               # parabolic interpolation in dB
        a, b, c = np.log10(s[k - 1] + 1e-12), np.log10(s[k] + 1e-12), np.log10(s[k + 1] + 1e-12)
        d = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
    else:
        d = 0.0
    snr = 10 * np.log10(s[k] / (np.median(s[s > 0]) + 1e-12))
    return (k - n // 2 + d) * fs / n, snr


def capture(p, mhz, gain, ms):
    p.reset_input_buffer()
    p.write(f"RXSTREAM {mhz:.3f} {gain} {ms} 16 3\n".encode())
    stat, _ = rs.lines_until(p, lambda s: "RXSTREAM fine" in s or "ERR" in s, 30)
    if any("ERR" in s for s in stat):
        return None
    blocks, n, crc = rs.fetch(p, None, None)
    nblk = (n + 4095) // 4096
    miss = [b for b in range(nblk) if b not in blocks]
    for b in miss:
        more, _, _ = rs.fetch(p, b, 1)
        blocks.update(more)
    data = b"".join(blocks.get(b, b"") for b in range(nblk))
    return data if len(data) == n else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tx", required=True)
    ap.add_argument("--rx", required=True)
    ap.add_argument("--mhz", type=float, default=2375.0)
    ap.add_argument("--level", default="-30dB")
    ap.add_argument("--minutes", type=float, default=15)
    ap.add_argument("--interval", type=float, default=12)
    ap.add_argument("--gain", type=int, default=40)
    ap.add_argument("--ms", type=int, default=100)
    ap.add_argument("--tref", type=float, default=50.0)
    ap.add_argument("--tx-ok", action="store_true", help="authorization to transmit with the --tx board")
    a = ap.parse_args()
    if not a.tx_ok:
        raise SystemExit("the --tx board transmits: --tx-ok is required")
    OUT.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_csv = OUT / f"xtal_{stamp}.csv"

    ptx = serial.Serial()
    ptx.port, ptx.baudrate, ptx.timeout, ptx.dtr, ptx.rts = a.tx, 115200, 0.2, False, False
    ptx.open()
    prx = serial.Serial()
    prx.port, prx.baudrate, prx.timeout, prx.dtr, prx.rts = a.rx, 115200, 0.2, False, False
    prx.open()
    time.sleep(0.3)
    rd = TxReader(ptx)
    rd.start()

    t_end = time.time() + a.minutes * 60
    rows = []
    with out_csv.open("w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["t_s", "temp_c", "offset_hz", "ppm", "snr_db", "xtal_ppm_tx", "corr_tx_hz"])
        t0 = time.time()
        while time.time() < t_end:
            if not rd.on:                                       # (re)start of the CW, at most 300 s per command
                secs = int(min(300, max(10, t_end - time.time() + 5)))
                ptx.write(f"CW {a.mhz:.3f} {a.level} {secs}\n".encode())
                t_w = time.time() + 25                          # also covers a board restart if the AP was on
                while not rd.on and time.time() < t_w:
                    time.sleep(0.2)
                if not rd.on:
                    print("the CW does not start: end", flush=True)
                    break
                time.sleep(2)
            t_cap = time.time()
            data = capture(prx, a.mhz - LO_BELOW_HZ / 1e6, a.gain, a.ms)
            if data is None:
                print("capture failed", flush=True)
                continue
            f_tone, snr = tone_hz(data, rs.META["fs"])
            off = rs.META["lo"] + f_tone - a.mhz * 1e6           # Hz, on the scale of the reference board
            ppm = off / (a.mhz * 1e6) * 1e6
            row = [round(t_cap - t0, 1), rd.temp, round(off, 1), round(ppm, 3), round(snr, 1), rd.ppm, rd.corr]
            rows.append(row)
            wr.writerow(row)
            fh.flush()
            print(f"MEASURE t={row[0]:7.1f}s  T={rd.temp} C  offset {off:+9.1f} Hz ({ppm:+.3f} ppm)  S/N {snr:.0f} dB",
                  flush=True)
            time.sleep(max(0.0, a.interval - (time.time() - t_cap)))
    ptx.write(b"\n")                                            # one character stops the TX
    time.sleep(1)
    rd.stop_req = True
    ptx.close()
    prx.close()
    print("CSV:", out_csv)

    ok = [r for r in rows if r[1] is not None and r[4] >= 15]
    if len(ok) >= 4:
        t = np.array([r[1] for r in ok]) - a.tref
        y = np.array([r[3] for r in ok])
        deg = 2 if np.ptp(t) >= 10 and len(ok) >= 6 else 1
        c = np.polyfit(t, y, deg)
        p0, c1, c2 = (c[2], c[1], c[0]) if deg == 2 else (c[1], c[0], 0.0)
        res = y - np.polyval(c, t)
        print(f"ESTIMATE (Tref {a.tref:.1f} C, {len(ok)} points, T {t.min() + a.tref:.1f}..{t.max() + a.tref:.1f} C): "
              f"p0 {p0:+.3f} ppm  c1 {c1:+.4f} ppm/C  c2 {c2:+.5f} ppm/C^2  residual rms {res.std() * a.mhz:.0f} Hz")
        print(f"commands: SET xtalp0 {p0:.3f} | SET xtalc1 {c1:.4f} | SET xtalc2 {c2:.5f} | SET xtaltref {a.tref:.1f} | "
              f"SET xtal on | SAVE")
    else:
        print("too few valid points for the estimate")


if __name__ == "__main__":
    main()

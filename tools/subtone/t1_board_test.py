"""T1 - acceptance test of the tone recognizer on the board (python t1_board_test.py COM5 [--no-captures]).

1) TONETEST: C recognizer on synthetic tones (channels, levels, durations, noise) -> comparison with the expected result;
2) for each capture of make_t1_captures.py: RXLOAD (tools/parrot/rx_load.py --nodec), PARROTDEC, TONI line.
Only test commands in RAM: no flash writes, no TX. Report in tools/out/subtone_t1/report_board.txt.
"""
import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

import serial

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "out" / "subtone_t1"
RXLOAD = HERE.parent / "parrot" / "rx_load.py"

TONETESTS = [  # ch, dBFS, s, noise dBFS rms, expected
    (0, -24, 1.9, -200, 0), (20, -24, 1.9, -200, 20), (9, -24, 1.0, -200, 9), (13, -40, 1.5, -200, 13),
    (5, -24, 1.9, -30, 5), (14, -36, 1.2, -40, 14), (0, -70, 1.9, -200, None), (3, -24, 0.6, -200, None),
    (7, -24, 1.9, -10, 7),      # strong white noise over 24 kHz: little of it remains in the 300 Hz
    (11, -45, 1.9, -10, None),  # weak tones in the same noise: insufficient S/N
]


def open_port(port):
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = port, 115200, 0.3
    p.dtr = p.rts = False
    p.open()
    time.sleep(0.3)
    p.reset_input_buffer()
    return p


def command(p, cmd, key, timeout):
    p.write((cmd + "\n").encode())
    buf, end, lines = b"", time.time() + timeout, []
    while time.time() < end:
        buf += p.read(512)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            s = line.decode("utf-8", "replace").strip()
            if s:
                lines.append(s)
                if key in s:
                    return s, lines
    return None, lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--no-captures", action="store_true")
    a = ap.parse_args()
    rep, fails = [], 0

    p = open_port(a.port)
    s, _ = command(p, "INFO", "OK ", 5)
    rep.append(f"board: {s}")
    print(rep[-1])
    for ch, lev, secs, noise, exp in TONETESTS:
        s, lines = command(p, f"TONETEST {ch} {lev} {secs} {noise}", "TONETEST CH", 30)
        m = re.search(r"-> (CH(\d+)|none)", s or "")
        got = int(m.group(2)) if m and m.group(2) else None
        ok = s is not None and got == exp
        fails += not ok
        rep.append(f"{'ok ' if ok else 'ERR'} {s}")
        print(rep[-1], flush=True)
    p.close()

    if not a.no_captures:
        for line in (OUT / "cases.txt").read_text(encoding="utf-8").splitlines():
            name, expect, note = line.split("\t")
            print(f"\n== {name}: {note} ({expect})", flush=True)
            r = subprocess.run([sys.executable, str(RXLOAD), a.port, str(OUT / name), "--nodec"], capture_output=True,
                               text=True, encoding="utf-8", errors="replace")
            loaded = "RXLOAD end" in r.stdout and "incomplete" not in r.stdout
            if not loaded:
                fails += 1
                rep.append(f"ERR {name}: load failed\n{r.stdout[-400:]}{r.stderr[-400:]}")
                print(rep[-1])
                continue
            p = open_port(a.port)
            s, lines = command(p, "PARROTDEC", "TONI ", 240)
            p.close()
            call = next((x for x in lines if x.startswith("PARROT QSO") or "no callsign" in x), "?")
            want = None if "no channel" in expect else int(expect.split("CH")[1])
            m = re.search(r"TONI (CH(\d+)|no channel)", s or "")
            got = int(m.group(2)) if m and m.group(2) else None
            ok = s is not None and got == want
            fails += not ok
            rep.append(f"{'ok ' if ok else 'ERR'} {name} ({expect})\n    {call}\n    {s}")
            print(rep[-1], flush=True)

    rep.append(f"\n{'ALL OK' if not fails else f'{fails} ERRORS'}")
    (OUT / "report_board.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    print(rep[-1])
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()

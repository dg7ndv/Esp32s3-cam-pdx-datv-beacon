"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - flow chart of the beacon cycle with the Parrot (v1.2.0), SVG.

Usage: python make_flow_v120.py [-o ../docs/img/flusso_ciclo_v120.svg]
"""
import argparse
from pathlib import Path
from xml.sax.saxutils import escape

W, H = 780, 1150
RED, GREEN, YEL, BLUE, GREY = "#f2b8b5", "#b9ecc9", "#f8e3a0", "#cfe6f7", "#e4e8ec"
out = []


def box(cx, cy, w, h, lines, fill, r=8, bold_first=True, dash=False):
    x, y = cx - w / 2, cy - h / 2
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="#30475a" stroke-width="1.4"'
               + (' stroke-dasharray="6 4"' if dash else '') + '/>')
    n = len(lines)
    for i, t in enumerate(lines):
        ty = cy + (i - (n - 1) / 2) * 15 + 5
        fw = "700" if (i == 0 and bold_first) else "400"
        out.append(f'<text x="{cx}" y="{ty}" text-anchor="middle" font-size="12.5" font-weight="{fw}">{escape(t)}</text>')


def diamond(cx, cy, w, h, lines, fill="#ffffff"):
    pts = f"{cx},{cy - h / 2} {cx + w / 2},{cy} {cx},{cy + h / 2} {cx - w / 2},{cy}"
    out.append(f'<polygon points="{pts}" fill="{fill}" stroke="#30475a" stroke-width="1.4"/>')
    n = len(lines)
    for i, t in enumerate(lines):
        ty = cy + (i - (n - 1) / 2) * 14 + 4
        out.append(f'<text x="{cx}" y="{ty}" text-anchor="middle" font-size="12" font-weight="600">{escape(t)}</text>')


def line(pts, arrow=True, label=None, lpos=None, color="#30475a"):
    d = " ".join(f"{x},{y}" for x, y in pts)
    out.append(f'<polyline points="{d}" fill="none" stroke="{color}" stroke-width="1.6"'
               + (' marker-end="url(#a)"' if arrow else '') + '/>')
    if label:
        lx, ly = lpos
        out.append(f'<text x="{lx}" y="{ly}" font-size="11.5" font-style="italic" fill="#1f5f86">{escape(label)}</text>')


C, R = 250, 585          # columns: main and Parrot
# --- power-on
box(C, 40, 220, 40, ["POWER-ON"], BLUE, r=20)
line([(C, 60), (C, 92)])
diamond(C, 125, 190, 66, ["AUTO TX", "on?"])
line([(C + 95, 125), (R - 130, 125)], label="no", lpos=(C + 105, 117))
box(R, 125, 260, 56, ["CONFIGURATION (yellow LED)", "access point <QRZ>-BEACON", "web page http://192.168.4.1"], BLUE)
line([(R, 153), (R, 185)])
box(R, 205, 200, 36, ["START BEACON (web page)"], BLUE)
line([(R, 223), (R, 245), (C + 130, 245), (C + 130, 268)])
line([(C, 158), (C, 182)], label="yes", lpos=(C + 8, 175))
box(C, 205, 250, 44, ["Wait at power-on (s)", "phone connected to the AP = cancel"], BLUE)
line([(C, 227), (C, 268)])
# --- cycle
box(C, 300, 260, 60, ["TEST CARD  —  TX", "H.265 640x360 (standard / video / Halloween)", "red LED blinking"], RED)
line([(C, 330), (C, 358)])
box(C, 390, 260, 60, ["CAMERA / PiP / IMAGE  —  TX", "H.264 320x180 16:9, overlay", "(0 s = skipped)"], RED)
line([(C, 420), (C, 448)])
diamond(C, 485, 200, 70, ["PAUSE:", "Parrot on?"])
line([(C, 520), (C, 556)], label="no", lpos=(C + 8, 545))
box(C, 585, 240, 52, ["PAUSE  —  wait", "yellow LED (standby)"], YEL)
line([(C, 611), (C, 1003)])
# --- Parrot
line([(C + 100, 485), (R - 130, 485)], label="yes", lpos=(C + 112, 477))
box(R, 485, 260, 44, ["Restart with a clean radio", "(then listen for the whole pause)"], GREY)
line([(R, 507), (R, 538)])
box(R, 570, 260, 60, ["PARROT LISTENING  —  RX", "60 ms glances, frequency ±200 kHz", "steady green LED: transmit now"], GREEN)
line([(R, 600), (R, 628)])
diamond(R, 668, 230, 76, ["DVB-S2 detected and", "confirmed? (≥10 dB,", "2 glances)"])
line([(R - 115, 668), (C + 170, 668), (C + 170, 1025), (C + 77, 1025)], label="no, end of the pause",
     lpos=(C + 178, 700))
line([(R, 706), (R, 732)], label="yes", lpos=(R + 8, 724))
box(R, 760, 260, 52, ["Settling wait (0–30 s)", "2 s capture at 1 Msps"], GREEN)
line([(R, 786), (R, 812)])
box(R, 840, 260, 52, ["DVB-S2 DECODING ON THE CHIP", "sync, LDPC, TS, SDT  —  yellow LED"], YEL)
line([(R, 866), (R, 888)])
diamond(R, 922, 230, 66, ["Callsign read?", "fast green LED"])
line([(R + 115, 922), (W - 20, 922), (W - 20, 570), (R + 132, 570)], label="no: retry", lpos=(W - 95, 905))
line([(R, 955), (R, 975)], label="yes", lpos=(R + 8, 970))
box(R, 1000, 280, 50, ["QRK + box (constellation/image)", "saved in RTC RAM  →  restart"], GREY)
line([(R, 1025), (R, 1043)])
box(R, 1070, 280, 52, ["REPLY  —  TX (10–250 s)", "QSO, MER, D, RF, SR, FEC  —  red LED"], RED)
# --- next cycle
box(C, 1025, 150, 36, ["next cycle"], "#ffffff", r=18)
line([(R - 140, 1070), (C + 20, 1070), (C + 20, 1045)])
line([(C - 75, 1025), (30, 1025), (30, 300), (C - 132, 300)])
# --- stop
box(C - 20, 1110, 400, 44, ["STOP at any time: BOOT button (GPIO0 → GND)",
                            "or a character on the serial port  →  restart in CONFIGURATION"], "#ffffff", dash=True,
    bold_first=False)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       'font-family="Segoe UI, Arial, sans-serif" fill="#1b2733">'
       '<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto">'
       '<path d="M0,0 L10,5 L0,10 z" fill="#30475a"/></marker></defs>'
       f'<rect width="{W}" height="{H}" fill="#ffffff"/>' + "".join(out) + "</svg>")

ap = argparse.ArgumentParser()
ap.add_argument("-o", "--output", default=str(Path(__file__).resolve().parent.parent / "docs" / "img" / "flusso_ciclo_v120.svg"))
a = ap.parse_args()
Path(a.output).write_text(svg, encoding="utf-8")
print(a.output)

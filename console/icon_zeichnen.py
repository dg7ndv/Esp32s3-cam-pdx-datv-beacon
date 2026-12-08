#!/usr/bin/env python3
"""Zeichnet das Icon der Bake-Konsole: Sendemast mit Funkwellen auf buntem Verlauf, Konsolenzeile."""
import math
import os

from PIL import Image, ImageDraw

HIER = os.path.dirname(os.path.abspath(__file__))
S = 1024
img = Image.new("RGB", (S, S))
px = img.load()
for y in range(S):
    for x in range(S):
        t = (x + y) / (2 * S)
        px[x, y] = (int(20 + 90 * t), int(30 + 40 * t), int(110 + 120 * (1 - t)))
img = img.convert("RGBA")
d = ImageDraw.Draw(img)
cx, cy = S // 2, 430
for i, col in enumerate(((255, 200, 40), (255, 140, 40), (255, 80, 80))):
    r = 170 + i * 110
    d.arc((cx - r, cy - r, cx + r, cy + r), 215, 325, fill=col, width=44)
d.polygon([(cx, 330), (cx - 150, 760), (cx + 150, 760)], fill=(240, 240, 240))
d.polygon([(cx, 420), (cx - 105, 760), (cx + 105, 760)], fill=(40, 60, 130))
d.ellipse((cx - 55, 275, cx + 55, 385), fill=(255, 220, 60))
d.rounded_rectangle((90, 790, S - 90, 940), 40, fill=(15, 15, 25))
d.text((140, 820), "> BEACON_", fill=(80, 255, 120))
d.rectangle((140, 880, 520, 905), fill=(80, 255, 120))
for n in (256, 128, 64, 48):
    img.resize((n, n), Image.LANCZOS).save(os.path.join(HIER, f"beacon_konsole_icon_{n}.png"))
img.resize((256, 256), Image.LANCZOS).save(os.path.join(HIER, "beacon_konsole.ico"),
                                           sizes=[(256, 256), (128, 128), (64, 64), (48, 48)])

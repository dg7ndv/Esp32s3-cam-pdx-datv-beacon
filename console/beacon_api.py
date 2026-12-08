#!/usr/bin/env python3
"""Client fuer die API der DATV-Bake Konsole (beacon_konsole.py, TCP 127.0.0.1:7788).
Nutzt den Port der laufenden Konsole mit, ohne ihn selbst zu oeffnen (kein Reset).
Beispiele:
  beacon_api.py '!status'
  beacon_api.py INFO -w 4          # Befehl senden, 4 s lang Antwort mitlesen
  beacon_api.py '!log' 30          # letzte 30 Zeilen
  beacon_api.py --watch            # laufend mitlesen (Strg+C beendet)"""
import argparse
import socket
import sys
import time

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("befehl", nargs="*", help="Befehl an die Bake oder !Steuerbefehl der Konsole")
p.add_argument("-w", "--warte", type=float, default=2.0, help="Sekunden mitlesen (Standard 2)")
p.add_argument("--watch", action="store_true", help="laufend mitlesen")
p.add_argument("--port", type=int, default=7788)
a = p.parse_args()

try:
    s = socket.create_connection(("127.0.0.1", a.port), timeout=3)
except OSError as e:
    sys.exit(f"Konsole nicht erreichbar ({e}): beacon_konsole.py gestartet?")
s.settimeout(0.3)
if a.watch:
    s.sendall(b"!watch\n")
if a.befehl:
    cmd = " ".join(a.befehl)
    s.sendall((("!watch\n" if not cmd.startswith("!") else "") + cmd + "\n").encode())
ende = None if a.watch else time.time() + a.warte
buf = b""
try:
    while ende is None or time.time() < ende:
        try:
            d = s.recv(4096)
        except socket.timeout:
            continue
        if not d:
            break
        buf += d
        while b"\n" in buf:
            z, buf = buf.split(b"\n", 1)
            z = z.decode(errors="replace")
            if not z.startswith("# DATV-Bake Konsole API"):
                print(z, flush=True)
except KeyboardInterrupt:
    pass

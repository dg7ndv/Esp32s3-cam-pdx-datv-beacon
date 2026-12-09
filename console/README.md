# DATV beacon console (DG7NDV) · DATV-Bake-Konsole

PyQt5 USB console for the ESP32-S3-CAM DVB-S2 beacon (firmware v1.3.0, IZ7PDX / Photoluis). Start: `python3 beacon_konsole.py`.
The GUI labels are German; the serial commands and the log are English. / Die Beschriftung ist deutsch, Befehle und Log englisch.

![Console / Konsole](../docs/img/konsole_gui.png)

## How to start Parrot mode · Parrot-Modus starten

**English**
1. Connect (port drop-down, **Verbinden**; or tick *Beim Start verbinden*). The beacon resets when the port opens and stays
   in configuration mode (*Autostart der Bake abbrechen* is ticked) — it does not transmit yet.
2. In the group *Parrot*: set **Pause** (listening time, at least 30 s; the console raises it if lower), **Antwortdauer**
   (length of the reply, e.g. 60 s) and **Wartezeit vor Aufnahme** (settling time, e.g. 3 s).
3. Click the big button **PARROT-MODUS** (grey = off, red = on). The console then sends `SET parrot/pause/preply/pstab`,
   `SAVE`, `CONFIG` and `BEACON`: **the beacon starts transmitting** (test card, camera, then the pause).
4. During each pause the beacon listens on its own frequency. When it hears a DVB-S2 signal it reads the callsign and
   answers with its own transmission for the reply time. The status line shows *Parrot: AN*, *Funk: RX* in the pause and
   *Erkannt: <callsign>* when a station was recognised.
5. Click the button again (or **BEACON stoppen**) to switch it off. Any key/serial input stops a running transmission.

*Listen only, no transmission:* **EMPFANGSTEST** listens for *Empfangstest Dauer* seconds (`PARROT … dry`), decodes and shows
the QSO values, and never transmits.

**Deutsch**
1. Verbinden (Port wählen, **Verbinden**, oder *Beim Start verbinden*). Die Bake startet beim Öffnen des Ports neu und
   bleibt im Konfigurationsmodus (*Autostart der Bake abbrechen*), sie sendet noch nicht.
2. In der Gruppe *Parrot*: **Pause** (Zuhörzeit, mindestens 30 s; die Konsole hebt sie sonst an), **Antwortdauer**
   (z. B. 60 s) und **Wartezeit vor Aufnahme** (z. B. 3 s) einstellen.
3. Großen Knopf **PARROT-MODUS** klicken (grau = aus, rot = an). Die Konsole sendet `SET parrot/pause/preply/pstab`,
   `SAVE`, `CONFIG` und `BEACON`: **die Bake beginnt zu senden** (Testbild, Kamera, dann Pause).
4. In jeder Pause hört die Bake auf der eigenen Frequenz. Erkennt sie ein DVB-S2-Signal, liest sie das Rufzeichen und
   antwortet für die Antwortdauer. Die Statuszeile zeigt *Parrot: AN*, in der Pause *Funk: RX* und *Erkannt: <Rufzeichen>*.
5. Zum Beenden den Knopf nochmal klicken oder **BEACON stoppen**. Jede Eingabe stoppt eine laufende Aussendung.

*Nur zuhören, ohne Senden:* **EMPFANGSTEST** hört *Empfangstest Dauer* Sekunden (`PARROT … dry`), dekodiert und zeigt die
QSO-Werte, sendet aber nie.

## Buttons · Knöpfe

| Button | What it does · Was er macht | Transmits · Sendet |
|---|---|---|
| Port list, **Verbinden / Trennen** | opens/closes the serial port (115200); the list starts with `ttyUSB*` · öffnet/schließt den Port | no |
| *Beim Start verbinden* / *Autostart der Bake abbrechen* | connect at program start; send a key after connecting so the beacon stays in config mode · beim Start verbinden; Bake bleibt im Konfigurationsmodus | no |
| Status line · Statuszeile | Bake (cycle/pause/config), Funk (TX/RX/off), Parrot (on/off), Erkannt (callsign), WLAN (address) | – |
| **Aus Gerät lesen** | `CONFIG`: reads the settings from the beacon into the form · liest die Werte aus der Bake | no |
| **Übernehmen** | sends all form values as `SET …` (RAM only, not saved) · schickt alle Werte, noch nicht gespeichert | no |
| **Speichern (SAVE)** | stores the applied values permanently in the beacon · speichert dauerhaft | no |
| **Standardwerte** | `DEFAULTS` after a confirmation, then `CONFIG` · Werkseinstellung nach Rückfrage | no |
| **WIFI ON / WIFI OFF** | switches the configuration access point `<CALL>-BEACON` (page `http://192.168.4.1`) or, with *Heimnetz nutzen*, joins the home network; the address appears in the WLAN field · Access Point bzw. Heimnetz ein/aus | no |
| **Sichere Konfig speichern (TELESAFE)** | stores the applied configuration as the "safe" one for the remote control (channel CH17) · legt die Rückfall-Konfiguration ab | no |
| **INFO** | version, chip temperature, time, RAM · Version, Temperatur, Zeit, RAM | no |
| **BEACON starten / stoppen** | starts the transmit cycle (test card, camera, pause) or stops it · startet/stoppt den Sendezyklus | **yes** |
| **TELEOFF** | remote-control state *BEACON OFF*: listening only · Bake aus, nur Empfang (Fernsteuerung) | no |
| **PARROT-MODUS** | see above · siehe oben | **yes** |
| **EMPFANGSTEST** | listens only (`PARROT … dry`) · nur zuhören | no |
| *Erweitert* → **Erweiterte Werte übernehmen (SET)** | sends the v1.3.0 settings: Wi-Fi client, GPS/slots, Parrot mute, QSO automatic, remote control (then **Speichern (SAVE)**) · schickt die v1.3.0-Einstellungen | no |
| **SDINFO, TIME, SLOTINFO, QSOLOG, EXT, TELE, XTAL, SEQ** | query buttons, display only: SD card, time source, slot plan, QSO log, extended settings, remote control, crystal correction, sequencer · reine Abfragen | no |
| **SDLOAD** + file name | reads a file of the microSD into PSRAM and checks it · liest eine Datei der microSD und prüft sie | no |
| **TIMESET (PC-Zeit)** | sets the beacon clock to the PC time, e.g. without GPS · setzt die Uhr der Bake auf die PC-Zeit | no |
| **SDFORMAT** | formats the microSD as FAT32, **erases everything**, asks first · formatiert die microSD, löscht alles, fragt vorher | no |
| **MUTE (sendet)** | Parrot mute mode: listens continuously and answers stations; warning dialog · Parrot stumm, hört dauernd und antwortet | **yes** |
| **SLOTRUN (sendet)** | starts synchronous time slots (needs GPS or NTP time); warning dialog · startet synchrone Slots | **yes** |
| Memory slots · Konfigurationsplätze | click an empty slot = store the form; click a used slot = load it, apply, `SAVE`, `CONFIG` and restart the cycle if it was running; **S** = overwrite with the current values · Klick auf leeren Platz speichert, auf belegten lädt und übernimmt alles | only if running |
| Command line · Befehlszeile | any serial command, Enter sends (e.g. `SET sr 500`) · beliebiger Befehl | depends |
| **Log speichern** | saves the log to a file · speichert das Log | no |

**Not tested yet with the GUI · Mit der Oberfläche noch nicht getestet:** the remote control (`TELE`), QSO automatic, microSD
buttons, `SLOTRUN` and `MUTE` on air. / Fernsteuerung, QSO-Automatik, microSD-Knöpfe sowie `SLOTRUN` und `MUTE` im Betrieb.

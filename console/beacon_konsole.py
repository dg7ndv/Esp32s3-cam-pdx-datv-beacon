#!/usr/bin/env python3
"""Konsole und Einstellungen fuer die ESP32-S3-CAM DATV-Bake (IZ7PDX Firmware).
Bildet die Web-Seite (192.168.4.1) nach: alle Einstellungen gehen per USB als `SET <Schluessel> <Wert>`,
`SAVE`, `BEACON` usw. an die Konsole. Port wird ohne DTR/RTS geoeffnet (kein Reset des Boards)."""
import glob
import html
import json
import os
import re
import subprocess
import sys
import time

import serial
from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QCursor, QIcon, QTextCursor
from PyQt5.QtNetwork import QHostAddress, QTcpServer
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
                             QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPlainTextEdit, QPushButton, QScrollArea,
                             QSpinBox, QVBoxLayout, QWidget)

HIER = os.path.dirname(os.path.abspath(__file__))
STANDARD_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
APP_NAME = "beacon_konsole"
SLOT_DATEI = os.path.join(HIER, "slots.json")
EINSTELL_DATEI = os.path.join(HIER, "beacon_konsole.json")
ANZAHL_SLOTS = 5
BEVORZUGT = ("1C:29:04:31:07:4C", "usb-1a86_USB_Serial-if00")
PARROT_PAUSE_MIN = 30   # Standardpause, wenn Parrot eingeschaltet wird (s)
API_PORT = 7788
PUFFER_ZEILEN = 2000
STIL = """
QWidget { font-size: 10pt; }
QGroupBox { font-weight: bold; border: 2px solid #4a90d9; border-radius: 6px; margin-top: 10px; background: #f3f8ff; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; color: #1b5fa8; }
QPushButton { background: #dbe9f9; border: 1px solid #4a90d9; border-radius: 4px; padding: 4px 8px; }
QPushButton:hover { background: #bcd6f3; }
QPlainTextEdit { background: #101820; color: #d8e2ec; border: 2px solid #4a90d9; border-radius: 4px; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox { background: #ffffff; border: 1px solid #8fb4e0; border-radius: 3px; padding: 2px; }
"""
# Farben der Ausgabezeilen: (Muster am Zeilenanfang oder enthalten, Farbe)
FARBEN = ((">> BEACON", "#ff4d4d"), (">> TX", "#ff4d4d"), (">> TEST", "#ff4d4d"), ("BEACON start", "#ff6b6b"),
          ("BEACON cycle", "#ff6b6b"), ("--- ", "#9aa7b4"), (">> ", "#5fb4ff"), ("<< ", "#e08aff"), ("ERR", "#ff5f5f"), ("WARN", "#ffb347"),
          ("BEACON TX OFF", "#ffd24a"), ("BEACON", "#4ae08a"), ("AUTO TX", "#ffd24a"), ("CFG ", "#7fe0ff"),
          ("OK", "#4ae08a"), ("LIVE ", "#b6e36b"), ("PARROT", "#ff9ad5"), ("TEMP", "#ffb347"), ("I (", "#6c7a89"),
          ("rst:", "#6c7a89"), ("===", "#ffffff"),
          ("EXT ", "#7fe0ff"), ("TELE", "#ff9ad5"), ("QSO", "#ff9ad5"), ("SD", "#b6e36b"), ("TIME", "#7fe0ff"),
          ("SLOT", "#ffd24a"), ("MUTE", "#ff9ad5"), ("XTAL", "#ffb347"), ("SEQ", "#ffb347"))
# Neue Einstellungen ab Firmware v1.3.0 (SET <Schluessel> <Wert>): (Schluessel, Beschriftung, Art, Parameter)
# Art: "bool" = on/off, "int" = Zahl (min, max), "text" = Zeichenkette, "wahl" = Auswahlliste
ERW_GRUPPEN = (
    ("Wi-Fi-Client (Heimnetz)", (("wsta", "Heimnetz nutzen", "bool", None),
                                  ("wssid", "Netzname (SSID)", "text", "max. 32 Zeichen"),
                                  ("wspass", "Netz-Passwort", "text", "8-63 Zeichen, - = offenes Netz, leer = unveraendert"))),
    ("GPS / Zeit / Slots", (("gps", "GPS (NEO-6M)", "bool", None), ("gpspin", "GPS-Pin (GPIO)", "wahl", ("14", "2", "3", "19", "20", "45", "46")),
                              ("gpsloc", "Locator aus GPS", "bool", None), ("slot", "Synchrone Slots", "bool", None),
                              ("slots", "Slot-Laenge", "wahl", ("30", "60", "120")), ("slotpar", "Sende-Slots", "wahl", ("even", "odd")))),
    ("Parrot stumm (Mute) / QSO-Automatik", (("mute", "Parrot stumm", "bool", None), ("muten", "Antworten (1-10)", "int", (1, 10)),
                                              ("muteh", "Gleiches Rufzeichen ignorieren (min)", "int", (0, 240)),
                                              ("mutetol", "SR-Toleranz (%)", "int", (1, 30)), ("qso", "QSO-Automatik", "bool", None),
                                              ("qsomode", "QSO-Modus", "wahl", ("answer", "cq")),
                                              ("qsoevery", "CQ alle n Slots", "int", (1, 10)), ("qsotries", "Wiederholungen", "int", (1, 10)))),
    ("Fernsteuerung (Subaudio-Toene, experimentell)", (("tele", "Fernsteuerung an", "bool", None), ("toff", "BEACON OFF erlaubt", "bool", None),
                                                          ("tret", "Rueckkehr nach (h, 0 = nie)", "int", (0, 168)),
                                                          ("tpin", "PIN", "text", "4-8 Zeichen, - = keine, leer = unveraendert"))),
)
# Abfragebefehle ohne Senden; SENDEBEFEHLE senden auf Funk und fragen vorher nach
ABFRAGEN = ("SDINFO", "TIME", "SLOTINFO", "QSOLOG", "EXT", "TELE", "XTAL", "SEQ")
SENDEBEFEHLE = ("MUTE", "SLOTRUN", "TELEOFF", "NETPAUSE")
# Farben der Statuszeile: Name -> (Hintergrund, Schrift)
STATUS_FARBEN = {"grau": ("#b8bec4", "#303840"), "gruen": ("#2e9e4f", "#ffffff"), "rot": ("#d62828", "#ffffff"),
                 "gelb": ("#f2c230", "#3a2f00"), "blau": ("#3a7bd5", "#ffffff")}
FECS = ["1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"]


class Leser(QThread):
    zeile = pyqtSignal(str)
    fehler = pyqtSignal(str)

    def __init__(self, ser):
        super().__init__()
        self.ser = ser
        self.laeuft = True

    def run(self):
        puffer = b""
        while self.laeuft:
            try:
                d = self.ser.read(256)
            except Exception as e:
                self.fehler.emit(str(e))
                return
            if not d:
                continue
            puffer += d
            while b"\n" in puffer:
                z, puffer = puffer.split(b"\n", 1)
                self.zeile.emit(z.decode(errors="replace").rstrip("\r"))


class Konsole(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("DATV-Bake Konsole (ESP32-S3-CAM) - (C) DG7NDV")
        self.setWindowIcon(QIcon(os.path.join(HIER, "beacon_konsole_icon_256.png")))
        self.resize(1250, 780)
        self.ser = None
        self.leser = None
        self.verlauf = []
        self.sendet = False
        self.clients = []
        self.setStyleSheet(STIL)

        self.port = QComboBox()
        self.port.setEditable(True)
        self.btn_verbinden = QPushButton("Verbinden")
        self.btn_verbinden.clicked.connect(self.umschalten)
        self.kopf = QLabel("(C) DG7NDV | Modded & extended by DG7NDV - English translation added | "
                           "based on the IZ7PDX DATV beacon firmware (GPL-3.0)")
        self.kopf.setStyleSheet("background:#1b5fa8; color:#ffffff; font-weight:bold; padding:5px; border-radius:4px;")
        oben = QHBoxLayout()
        oben.addWidget(self.port, 1)
        oben.addWidget(self.btn_verbinden)
        self.chk_auto = QCheckBox("Beim Start verbinden")
        self.chk_auto.setToolTip("Verbindet beim Programmstart mit dem vorgeschlagenen Port. Die Bake startet dabei neu.")
        self.chk_stopp = QCheckBox("Autostart der Bake abbrechen")
        self.chk_stopp.setToolTip("Sendet nach dem Verbinden eine Eingabe, damit die Bake nicht von selbst zu senden beginnt.")
        self.chk_stopp.setChecked(True)
        oben.addWidget(self.chk_auto)
        oben.addWidget(self.chk_stopp)

        links = QVBoxLayout()
        links.addWidget(self.baue_slots())
        links.addWidget(self.baue_einstellungen())
        links.addWidget(self.baue_parrot())
        links.addWidget(self.baue_erweitert())
        links.addWidget(self.baue_v130_tasten())
        links.addLayout(self.baue_tasten())
        linkes = QWidget()
        linkes.setLayout(links)
        scroll = self.scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(linkes)
        scroll.setMinimumWidth(470)

        self.ausgabe = QPlainTextEdit()
        self.ausgabe.setReadOnly(True)
        self.ausgabe.setMaximumBlockCount(5000)
        self.ausgabe.setStyleSheet("font-family: monospace;")  # Farben kommen pro Zeile als HTML
        self.eingabe = QLineEdit()
        self.eingabe.setPlaceholderText("Befehl eingeben, Enter sendet (z. B. TELEOFF, WIFI ON, SET sr 500)")
        self.eingabe.returnPressed.connect(self.eingabe_senden)
        b_log = QPushButton("Log speichern")
        b_log.clicked.connect(self.log_speichern)
        rechts = QVBoxLayout()
        rechts.addWidget(self.ausgabe, 1)
        rechts.addWidget(self.eingabe)
        rechts.addWidget(b_log)

        mitte = QHBoxLayout()
        mitte.addWidget(scroll)
        mitte.addLayout(rechts, 1)
        lay = QVBoxLayout(self)
        lay.addWidget(self.kopf)
        lay.addLayout(self.baue_statuszeile())
        lay.addLayout(oben)
        lay.addLayout(mitte, 1)
        self.ports_laden()
        self.status = QLabel("")
        lay.addWidget(self.status)
        self.api_starten()

    # ---------- Statuszeile (Bake / Funk / Parrot / Erkannt) ----------
    def baue_statuszeile(self):
        zeile = QHBoxLayout()
        self.st = {}
        for key, titel in (("bake", "Bake"), ("funk", "Funk"), ("parrot", "Parrot"), ("erkannt", "Erkannt"),
                             ("wlan", "WLAN")):
            l = QLabel()
            l.setAlignment(Qt.AlignCenter)
            l.setMinimumHeight(34)
            self.st[key] = (titel, l)
            zeile.addWidget(l, 1)
        self.stand = {"bake": ("nicht verbunden", "grau"), "funk": ("AUS", "grau"), "parrot": ("?", "grau"),
                      "erkannt": ("-", "grau"), "wlan": ("aus", "grau")}
        self.erkannt_call = ""
        self.status_zeigen()
        return zeile

    def status_setzen(self, key, text, farbe):
        if self.stand.get(key) != (text, farbe):
            self.stand[key] = (text, farbe)
            self.status_zeigen()

    def status_zeigen(self):
        for key, (titel, l) in self.st.items():
            text, farbe = self.stand[key]
            bg, fg = STATUS_FARBEN[farbe]
            l.setText(f"{titel}: {text}")
            l.setStyleSheet(f"background:{bg}; color:{fg}; font-weight:bold; font-size:12pt; border-radius:5px; padding:2px 8px;")

    def status_aus_zeile(self, t):
        """Leitet aus den Ausgabezeilen der Bake ab, was sie gerade tut (TX/RX, Modus, Parrot, erkanntes Rufzeichen)."""
        m = re.match(r"BEACON cycle (\d+): .*? ([\d.]+) MHz SR (\d+) kS FEC (\S+)", t)
        if t.startswith("BEACON start"):
            self.status_setzen("bake", "Zyklus laeuft", "gruen")
        elif m:
            self.status_setzen("bake", f"Zyklus {m.group(1)}", "gruen")
            self.status_setzen("funk", f"TX {m.group(2)} MHz SR {m.group(3)} FEC {m.group(4)}", "rot")
        elif t.startswith("TX ON "):
            self.status_setzen("bake", "Testsendung", "rot")
            self.status_setzen("funk", "TX " + " ".join(t.split()[2:5]), "rot")
        elif t.startswith(("BEACON TX OFF", "TX OFF")):
            self.status_setzen("funk", "AUS (Pause/Ende)", "grau")
        elif t.startswith("BEACON pause"):
            if "Parrot listening" in t:
                self.status_setzen("bake", "Pause, Parrot hoert", "gelb")
                self.status_setzen("funk", "RX (hoert zu)", "gruen")
            else:
                self.status_setzen("bake", "Pause", "gelb")
                self.status_setzen("funk", "AUS", "grau")
        elif t.startswith("PARROT listening on"):
            self.status_setzen("funk", "RX (hoert zu)", "gruen")
        elif t.startswith("PARROT reply "):
            self.status_setzen("bake", "Parrot antwortet", "rot")
            self.status_setzen("funk", "TX (Antwort)", "rot")
        elif t.startswith("MUTE Mute Parrot"):
            self.status_setzen("bake", "Parrot stumm", "gelb")
            self.status_setzen("funk", "RX (dauerhaft)", "gruen")
        elif t.startswith("TELE BEACON OFF"):
            self.status_setzen("bake", "BEACON OFF (Fernsteuerung)", "gelb")
            self.status_setzen("funk", "RX (hoert zu)", "gruen")
        elif t.startswith("SLOT ") and " UTC slot " in t:
            tx = "(TX," in t
            self.status_setzen("bake", "Slot-Betrieb", "gelb")
            self.status_setzen("funk", "TX (Slot)" if tx else "RX (Slot)", "rot" if tx else "gruen")
        elif t.startswith("AUTO TX in") or t.startswith("AUTO TX ON"):
            self.status_setzen("bake", t[:26], "gelb")
            self.status_setzen("funk", "AUS", "grau")
        elif t.startswith(("BEACON stopped", "AUTO TX cancelled", "PARROT listening stopped", "MUTE listening stopped",
                           "SLOT stopped", "TELE listening stopped", "BEACON pause stopped")) or t.startswith("=== "):
            self.status_setzen("bake", "Konfigurationsmodus", "blau")
            self.status_setzen("funk", "AUS", "grau")
        elif t.startswith("CFG Parrot "):
            an = t.startswith("CFG Parrot ON")
            self.status_setzen("parrot", "AN" if an else "AUS", "gruen" if an else "grau")
        m = re.match(r'WEB fixed network "(.*)": page at (http://\S+)', t)
        if m:
            self.status_setzen("wlan", f"{m.group(2)} (Netz {m.group(1)})", "gruen")
        elif t.startswith("WEB access point active:"):
            self.status_setzen("wlan", "AP " + t.split(": ", 1)[1] + " (SSID <Rufzeichen>-BEACON)", "gruen")
        elif t.startswith("WEB access point off"):
            self.status_setzen("wlan", "aus", "grau")
        elif t.startswith("WEB fixed network not reached"):
            self.status_setzen("wlan", "Netz nicht erreicht, Fallback-AP", "gelb")
        elif t.startswith("WEB connecting to the network"):
            self.status_setzen("wlan", "verbindet ...", "gelb")
        elif t.startswith("WEB phone connected"):
            self.status_setzen("wlan", self.stand["wlan"][0].split(" (Handy")[0] + " (Handy verbunden)", "gruen")
        m = re.match(r"PARROT callsign (\S+) acquired", t)
        if m:
            self.erkannt_call = m.group(1)
            self.status_setzen("erkannt", f"{m.group(1)} {time.strftime('%H:%M:%S')}", "gruen")
        elif t.startswith(("PARROT no callsign read", "PARROT end of listening")) and not self.erkannt_call:
            self.status_setzen("erkannt", "-", "grau")
        elif t.startswith("PARROT signal"):
            self.status_setzen("erkannt", "Signal, lese Rufzeichen ...", "gelb")

    # ---------- Oberflaeche ----------
    def baue_einstellungen(self):
        g = QGroupBox("Einstellungen (wie Web-Seite)")
        f = QFormLayout(g)

        self.call = QLineEdit("DG7NDV")
        self.loc = QLineEdit("JN59MH")
        self.freq = QDoubleSpinBox()
        self.freq.setRange(2300, 2450)
        self.freq.setDecimals(3)
        self.freq.setSuffix(" MHz")
        self.freq.setValue(2403.25)
        self.sr = QComboBox()
        self.sr.addItems(["125", "250", "333", "500", "1000"])
        self.sr.setCurrentText("333")
        self.fec = QComboBox()
        self.fec.addItems(FECS)
        self.fec.setCurrentText("3/4")
        self.level = QDoubleSpinBox()
        self.level.setRange(-40, -5)
        self.level.setDecimals(1)
        self.level.setSuffix(" dB")
        self.level.setValue(-7.5)
        self.auto = QCheckBox("Beim Start automatisch senden")
        self.wait = self.zahl(10, 600, 30, " s")
        self.mono = self.zahl(0, 3600, 60, " s")
        self.cam = self.zahl(0, 3600, 60, " s")
        self.pause = self.zahl(0, 3600, 0, " s")
        self.pause2 = self.zahl(0, 3600, 0, " s")
        self.pause2.valueChanged.connect(self.pause_geaendert)
        self.monosrc = QComboBox()
        self.monosrc.addItems(["STD", "VIDEO", "IMAGE", "LIVE"])
        self.cammode = QComboBox()
        self.cammode.addItems(["PIP", "FULL"])
        self.pipbg = QComboBox()
        self.pipbg.addItems(["STD", "IMAGE"])
        self.ovl = QCheckBox("Einblendung (Rufzeichen/Locator)")
        self.telem = QCheckBox("Telemetrie")
        self.led = QComboBox()
        self.led.addItems(["NORMAL", "MIN", "OFF"])
        self.camh = QCheckBox("Kamera horizontal spiegeln")
        self.camv = QCheckBox("Kamera vertikal spiegeln")
        self.parrot = QCheckBox("Parrot an (in den Pausen zuhoeren und antworten)")
        self.preply = self.zahl(10, 250, 60, " s")
        self.pstab = self.zahl(0, 30, 3, " s")
        for w in (self.pause, self.parrot, self.preply, self.pstab):
            if isinstance(w, QSpinBox):
                w.valueChanged.connect(self.parrot_hinweis)
        self.parrot.toggled.connect(self.parrot_hinweis)
        self.lo = QDoubleSpinBox()
        self.lo.setRange(0, 100000)
        self.lo.setDecimals(3)
        self.lo.setSuffix(" MHz (0 = kein Mixer)")
        self.xvtr = QComboBox()
        self.xvtr.addItems(["SUM", "DIFF"])
        self.dci = self.zahl(-100, 100, 0, "")
        self.dcq = self.zahl(-100, 100, 0, "")
        self.appass = QLineEdit()
        self.appass.setPlaceholderText("leer = unveraendert, 8 bis 23 Zeichen")

        for name, w in (("Rufzeichen", self.call), ("Locator", self.loc), ("Frequenz", self.freq),
                        ("Symbolrate kS", self.sr), ("FEC", self.fec), ("Pegel", self.level),
                        ("", self.auto), ("Wartezeit beim Start", self.wait),
                        ("Monoskop-Dauer", self.mono), ("Kamera-Dauer", self.cam), ("Pause", self.pause),
                        ("Monoskop-Quelle", self.monosrc), ("Kamera-Modus", self.cammode),
                        ("PiP-Hintergrund", self.pipbg), ("", self.ovl), ("", self.telem),
                        ("LED", self.led), ("", self.camh), ("", self.camv),
                        ("Externer Oszillator", self.lo), ("Mixer", self.xvtr),
                        ("DC I", self.dci), ("DC Q", self.dcq), ("AP-Passwort", self.appass)):
            f.addRow(name, w)
        return g

    def baue_parrot(self):
        g = QGroupBox("Parrot (automatische Antwort)")
        f = QFormLayout(g)
        self.btn_parrot = QPushButton()
        self.btn_parrot.clicked.connect(self.parrot_umschalten)
        self.parrot.toggled.connect(self.parrot_knopf)
        f.addRow(self.btn_parrot)
        f.addRow("", self.parrot)
        f.addRow("Pause (zum Zuhoeren)", self.pause2)
        f.addRow("Antwortdauer", self.preply)
        f.addRow("Wartezeit vor Aufnahme", self.pstab)
        self.parrot_info = QLabel()
        self.parrot_info.setWordWrap(True)
        f.addRow(self.parrot_info)
        self.parrot_status = QLabel("Parrot-Status: -")
        self.parrot_status.setWordWrap(True)
        f.addRow(self.parrot_status)
        self.hoerdauer = self.zahl(5, 3600, 120, " s")
        f.addRow("Empfangstest Dauer", self.hoerdauer)
        b = QPushButton("EMPFANGSTEST (nur zuhoeren, kein Senden)")
        b.setStyleSheet("background:#2e7d32; color:#ffffff; font-weight:bold; padding:6px;")
        b.clicked.connect(self.empfangstest)
        f.addRow(b)
        self.parrot_hinweis()
        self.parrot_knopf()
        return g

    def empfangstest(self):
        """Bake nur zuhoeren lassen (PARROT ... dry): erkennt, dekodiert und zeigt QSO-Werte, sendet aber nichts."""
        if not self.ser:
            self.zeigen("--- nicht verbunden")
            return
        if self.sendet:   # laufende Aussendung zuerst stoppen (jede Taste)
            self.beacon_umschalten()
            time.sleep(1.5)
        self.sende(f"PARROT {self.hoerdauer.value()} {self.preply.value()} {self.pstab.value()} dry")

    def parrot_knopf(self, *_):
        an = self.parrot.isChecked()
        self.btn_parrot.setText("PARROT-MODUS: AN (Klick = aus)" if an else "PARROT-MODUS: AUS (Klick = an)")
        self.btn_parrot.setStyleSheet("background:#e02020; color:#ffffff; font-weight:bold; padding:8px;" if an
                                      else "background:#b8bec4; color:#303840; font-weight:bold; padding:8px;")

    def parrot_umschalten(self):
        """Parrot ein/aus, alle Parrot-Werte an die Bake schicken, speichern und die Bake neu starten (BEACON)."""
        if not self.ser:
            self.zeigen("--- nicht verbunden")
            return
        self.parrot.setChecked(not self.parrot.isChecked())
        if self.parrot.isChecked() and self.pause.value() < PARROT_PAUSE_MIN:
            self.pause.setValue(PARROT_PAUSE_MIN)   # Parrot braucht Pause zum Zuhoeren
        w = self.werte()
        for k in ("parrot", "pause", "preply", "pstab"):
            if not self.sende(f"SET {k} {w[k]}"):
                return
            time.sleep(0.08)
        self.sende("SAVE")
        self.sende("CONFIG")
        self.sende("BEACON")   # Bake danach neu starten (Aussendung im Zyklus, Parrot hoert in der Pause)

    def parrot_hinweis(self, *_):
        tx = self.mono.value() + self.cam.value()
        rx = self.pause.value()
        if self.pause2.value() != rx:
            self.pause2.blockSignals(True)
            self.pause2.setValue(rx)
            self.pause2.blockSignals(False)
        t = (f"Zyklus: {tx} s Senden, {rx} s Pause. Die Gegenstation sendet DVB-S2 QPSK auf "
             f"{self.freq.value():.3f} MHz (+-200 kHz), SR bis 500 kS. Antwort nach etwa "
             f"{self.pstab.value() + 26} s nach Sendebeginn, {self.preply.value()} s lang.")
        if self.parrot.isChecked() and rx < 30:
            t += "  ACHTUNG: Pause mindestens 30 s (besser 35-40 s), sonst kann die Bake nicht zuhoeren."
        elif not self.parrot.isChecked():
            t += "  (Parrot ist aus.)"
        self.parrot_info.setText(t)

    def pause_geaendert(self, v):
        self.pause.setValue(v)

    def parrot_zeile(self, t):
        if t.startswith("PARROT"):
            self.parrot_status.setText("Parrot-Status: " + t[:200])

    # ---------- Neu in Firmware v1.3.0 ----------
    def baue_erweitert(self):
        """Einstellungen von v1.3.0 (Wi-Fi-Client, GPS/Slots, Mute/QSO, Fernsteuerung) als SET-Schluessel."""
        g = QGroupBox("Erweitert (Firmware v1.3.0)")
        f = QFormLayout(g)
        self.erw = {}
        for titel, felder in ERW_GRUPPEN:
            kopf = QLabel(f"<b>{titel}</b>")
            f.addRow(kopf)
            for key, name, art, par in felder:
                if art == "bool":
                    w = QCheckBox()
                elif art == "int":
                    w = self.zahl(par[0], par[1], par[0], "")
                elif art == "wahl":
                    w = QComboBox()
                    w.addItems(par)
                else:
                    w = QLineEdit()
                    w.setPlaceholderText(par or "")
                    if key in ("wspass", "tpin"):
                        w.setEchoMode(QLineEdit.Password)
                self.erw[key] = (art, w)
                f.addRow(name, w)
        b = QPushButton("Erweiterte Werte uebernehmen (SET)")
        b.clicked.connect(self.erw_uebernehmen)
        f.addRow(b)
        return g

    def erw_werte(self):
        out = {}
        for key, (art, w) in self.erw.items():
            if art == "bool":
                out[key] = "on" if w.isChecked() else "off"
            elif art == "int":
                out[key] = str(w.value())
            elif art == "wahl":
                out[key] = w.currentText()
            else:
                t = w.text().strip()
                if t or key not in ("wspass", "tpin"):   # leeres Passwort/PIN = unveraendert lassen
                    out[key] = t
        return out

    def erw_uebernehmen(self):
        for k, v in self.erw_werte().items():
            if k == "wssid" and not v:
                continue   # leere SSID nicht senden
            if not self.sende(f"SET {k} {v}"):
                return
            time.sleep(0.08)
        self.zeigen("--- Erweiterte Werte gesendet; mit 'Speichern (SAVE)' dauerhaft sichern")

    def baue_v130_tasten(self):
        g = QGroupBox("Abfragen und microSD (v1.3.0, ohne Funk)")
        lay = QVBoxLayout(g)
        zeile = QHBoxLayout()
        for i, cmd in enumerate(ABFRAGEN):
            b = QPushButton(cmd)
            b.setToolTip(f"{cmd} an die Bake senden (nur Anzeige)")
            b.clicked.connect(lambda _, c=cmd: self.sende(c))
            zeile.addWidget(b)
            if i % 4 == 3:
                lay.addLayout(zeile)
                zeile = QHBoxLayout()
        if zeile.count():
            lay.addLayout(zeile)
        z2 = QHBoxLayout()
        self.sdfile = QLineEdit()
        self.sdfile.setPlaceholderText("Datei auf der microSD (z. B. test.bin)")
        b_load = QPushButton("SDLOAD")
        b_load.setToolTip("Datei in den PSRAM lesen und pruefen (kein Senden)")
        b_load.clicked.connect(self.sd_laden)
        z2.addWidget(self.sdfile, 1)
        z2.addWidget(b_load)
        lay.addLayout(z2)
        z3 = QHBoxLayout()
        b_zeit = QPushButton("TIMESET (PC-Zeit)")
        b_zeit.setToolTip("Setzt die Uhr der Bake auf die PC-Zeit (Unix-ms), z. B. ohne GPS")
        b_zeit.clicked.connect(lambda: self.sende(f"TIMESET {int(time.time() * 1000)}"))
        b_fmt = QPushButton("SDFORMAT")
        b_fmt.setStyleSheet("background:#f6c9c9; font-weight:bold;")
        b_fmt.setToolTip("microSD als FAT32 formatieren (loescht alles)")
        b_fmt.clicked.connect(self.sd_formatieren)
        z3.addWidget(b_zeit)
        z3.addWidget(b_fmt)
        lay.addLayout(z3)
        z4 = QHBoxLayout()
        for cmd, tip in (("MUTE", "Parrot stumm: hoert und antwortet Stationen (SENDET)"),
                         ("SLOTRUN", "Synchrone Slots starten (SENDET)")):
            b = QPushButton(cmd + " (sendet)")
            b.setStyleSheet("background:#ffcccc; font-weight:bold;")
            b.setToolTip(tip)
            b.clicked.connect(lambda _, c=cmd: self.sende_mit_warnung(c))
            z4.addWidget(b)
        lay.addLayout(z4)
        return g

    def sd_laden(self):
        n = self.sdfile.text().strip()
        if n:
            self.sende(f"SDLOAD {n}")

    def sd_formatieren(self):
        if QMessageBox.question(self, "SDFORMAT", "microSD als FAT32 formatieren? ALLE Dateien gehen verloren.",
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.sende("SDFORMAT CONFERMO")   # die Firmware verlangt genau dieses Wort

    def sende_mit_warnung(self, cmd):
        if QMessageBox.question(self, "Senden", f"{cmd} startet eine Aussendung auf {self.freq.value():.3f} MHz.\n"
                                "Ist ein 13-cm-Bandpassfilter oder eine Dummy-Load am Ausgang?",
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.sende(cmd)

    # ---------- Konfig-Speicherplaetze ----------
    def baue_slots(self):
        g = QGroupBox("Konfigurationen (Klick: leer = speichern, belegt = laden, uebernehmen und SAVE; S = speichern)")
        lay = QHBoxLayout(g)
        self.slot_knoepfe = []
        for i in range(ANZAHL_SLOTS):
            b = QPushButton()
            b.clicked.connect(lambda _, n=i: self.slot_klick(n))
            s = QPushButton("S")
            s.setFixedWidth(26)
            s.setToolTip("Aktuelle Werte in diesen Platz speichern (ueberschreibt)")
            s.clicked.connect(lambda _, n=i: self.slot_speichern(n))
            lay.addWidget(b, 1)
            lay.addWidget(s)
            self.slot_knoepfe.append(b)
        self.slots = self.slots_lesen()
        self.slots_beschriften()
        return g

    def slots_lesen(self):
        try:
            with open(SLOT_DATEI) as f:
                d = json.load(f)
            return d if isinstance(d, dict) else {}
        except Exception:
            return {}

    def slots_beschriften(self):
        for i, b in enumerate(self.slot_knoepfe):
            w = self.slots.get(str(i))
            if w:
                b.setText(f"{i + 1}: {float(w['freq']):.1f}/{w['sr']}")
                b.setToolTip(json.dumps(w, indent=1))
            else:
                b.setText(f"{i + 1}: leer")
                b.setToolTip("Leer: Klick speichert die aktuellen Werte")

    def slot_speichern(self, n):
        self.slots[str(n)] = dict(self.werte())
        with open(SLOT_DATEI, "w") as f:
            json.dump(self.slots, f, indent=1)
        self.slots_beschriften()
        self.zeigen(f"--- Konfiguration in Platz {n + 1} gespeichert")

    def slot_klick(self, n):
        if str(n) not in self.slots:
            self.slot_speichern(n)
            return
        self.werte_setzen(self.slots[str(n)])
        if not self.ser:
            self.zeigen(f"--- Platz {n + 1} ins Formular geladen (nicht verbunden: nichts an die Bake gesendet)")
            return
        # ein Klick: alle Werte an die Bake (SET), dauerhaft speichern (SAVE) und zur Kontrolle zuruecklesen (CONFIG)
        lief = self.sendet   # jede Eingabe stoppt die Sendung: lief die Bake vorher im Zyklus, wird er danach wieder gestartet
        if not self.uebernehmen():
            return
        self.sende("SAVE")
        self.sende("CONFIG")
        self.zeigen(f"--- Platz {n + 1} geladen, an die Bake gesendet und gespeichert (SAVE)")
        if lief:
            self.sende("BEACON")
            self.zeigen("--- Bake lief vorher: Zyklus wird wieder gestartet (BEACON)")

    def werte_setzen(self, w):
        def c(k, widget):
            if k in w:
                widget.setChecked(w[k] == "on")
        self.call.setText(w.get("call", self.call.text()))
        self.loc.setText("" if w.get("loc") == "-" else w.get("loc", self.loc.text()))
        for k, widget in (("freq", self.freq), ("level", self.level), ("lo", self.lo)):
            if k in w:
                widget.setValue(float(w[k]))
        for k, widget in (("wait", self.wait), ("mono", self.mono), ("cam", self.cam), ("pause", self.pause),
                          ("preply", self.preply), ("pstab", self.pstab), ("dci", self.dci), ("dcq", self.dcq)):
            if k in w:
                widget.setValue(int(w[k]))
        for k, widget in (("sr", self.sr), ("fec", self.fec), ("monosrc", self.monosrc),
                          ("cammode", self.cammode), ("pipbg", self.pipbg), ("led", self.led), ("xvtr", self.xvtr)):
            if k in w:
                widget.setCurrentText(w[k])
        for k, widget in (("auto", self.auto), ("ovl", self.ovl), ("telem", self.telem), ("camh", self.camh),
                          ("camv", self.camv), ("parrot", self.parrot)):
            c(k, widget)
        self.parrot_hinweis()

    @staticmethod
    def zahl(lo, hi, v, suffix):
        w = QSpinBox()
        w.setRange(lo, hi)
        w.setValue(v)
        w.setSuffix(suffix)
        return w

    def baue_tasten(self):
        lay = QVBoxLayout()
        z1 = QHBoxLayout()
        z2 = QHBoxLayout()
        z3 = QHBoxLayout()
        for lay_z, text, fn in ((z1, "Aus Geraet lesen", self.lesen), (z1, "Uebernehmen", self.uebernehmen),
                                (z1, "Speichern (SAVE)", lambda: self.sende("SAVE")),
                                (z2, "Standardwerte", self.standard), (z2, "WIFI ON", lambda: self.sende("WIFI ON")),
                                (z2, "WIFI OFF", lambda: self.sende("WIFI OFF")),
                                (z2, "Sichere Konfig speichern (TELESAFE)", lambda: self.sende("TELESAFE")),
                                (z3, "INFO", lambda: self.sende("INFO")),
                                (z3, "BEACON starten", self.beacon_umschalten),
                                (z3, "TELEOFF", lambda: self.sende("TELEOFF"))):
            b = QPushButton(text)
            if text == "BEACON starten":
                self.btn_beacon = b
            farbe = {"BEACON starten": "#8b1111", "TELEOFF": "#ffe3b0", "Speichern (SAVE)": "#c9f0d2",
                     "Standardwerte": "#f6c9c9"}.get(text)
            if farbe:
                b.setStyleSheet(f"background:{farbe}; font-weight:bold;"
                                + (" color:#ffffff;" if text == "BEACON starten" else ""))
            b.clicked.connect(lambda _, f=fn: f())
            lay_z.addWidget(b)
        for z in (z1, z2, z3):
            lay.addLayout(z)
        return lay

    # ---------- Port ----------
    @staticmethod
    def ch340_ports():
        """/dev/ttyUSB*-Ports mit CH340 (USB-ID 1a86:7523): so haengt die Bake am Rechner."""
        out = []
        for p in sorted(glob.glob("/dev/ttyUSB*")):
            try:
                info = subprocess.run(["udevadm", "info", "-q", "property", "-n", p], capture_output=True,
                                      text=True, timeout=3).stdout
                if "ID_VENDOR_ID=1a86" in info:
                    out.append(p)
            except Exception:
                pass
        return out

    def einstellungen_lesen(self):
        try:
            with open(EINSTELL_DATEI) as f:
                d = json.load(f)
            return d if isinstance(d, dict) else {}
        except Exception:
            return {}

    def einstellungen_schreiben(self, **neu):
        d = self.einstellungen_lesen()
        d.update(neu)
        try:
            with open(EINSTELL_DATEI, "w") as f:
                json.dump(d, f)
        except Exception:
            pass

    def ports_laden(self):
        liste = sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/serial/by-id/*"))   # ttyUSB zuerst: by-id ist bei mehreren CH340 mehrdeutig
        self.port.clear()
        self.port.addItems(liste)
        d = self.einstellungen_lesen()
        wahl = d.get("port")
        if wahl not in liste:
            ch = self.ch340_ports()
            wahl = ch[0] if len(ch) == 1 else next((p for k in BEVORZUGT for p in liste if k in p), None)
            if len(ch) == 1:
                self.zeigen(f"--- Port-Vorschlag: {wahl} (einziger CH340 am Rechner)")
        self.chk_auto.setChecked(bool(d.get("auto_verbinden")))
        self.chk_stopp.setChecked(d.get("autostart_abbrechen", True))
        for c in (self.chk_auto, self.chk_stopp):
            c.toggled.connect(lambda *_: self.einstellungen_schreiben(
                auto_verbinden=self.chk_auto.isChecked(), autostart_abbrechen=self.chk_stopp.isChecked()))
        if wahl:
            self.port.setCurrentText(wahl)

    def zeigen(self, text):
        zeit = time.strftime("[%H:%M:%S] ")
        farbe = next((c for k, c in FARBEN if text.startswith(k) or k in text[:12]), "#d8e2ec")
        self.ausgabe.appendHtml(f'<span style="color:#6c7a89">{zeit}</span>'
                               f'<span style="color:{farbe}">{html.escape(text)}</span>')
        self.ausgabe.moveCursor(QTextCursor.End)
        self.verlauf.append(zeit + text)
        del self.verlauf[:-PUFFER_ZEILEN]
        for c in list(self.clients):
            if c.get("roh"):
                self.an_client(c["sock"], text)
        if text.startswith(("BEACON start", "BEACON cycle")):
            self.sendestatus(True)
        elif text.startswith(("BEACON stopped", "AUTO TX cancelled", "=== ", "--- getrennt")):
            self.sendestatus(False)
        self.status_aus_zeile(text)
        if text.startswith("CFG SR ") or text.startswith("CFG Parrot "):
            self.parse(text)
        elif text.startswith(("EXT ", "TELE ON", "TELE OFF")):
            self.parse_erw(text)
        elif text.startswith("PARROT"):
            self.parrot_zeile(text)

    # ---------- API (TCP 127.0.0.1) ----------
    def api_starten(self):
        self.server = QTcpServer(self)
        self.server.newConnection.connect(self.api_neu)
        if self.server.listen(QHostAddress.LocalHost, API_PORT):
            self.status.setText(f"API: 127.0.0.1:{API_PORT} (siehe beacon_api.py)")
            self.status.setStyleSheet("color:#1b8a3a; font-weight:bold;")
        else:
            self.status.setText(f"API nicht gestartet (Port {API_PORT} belegt: laeuft schon eine Konsole?)")
            self.status.setStyleSheet("color:#c0392b; font-weight:bold;")

    def api_neu(self):
        while self.server.hasPendingConnections():
            sock = self.server.nextPendingConnection()
            c = {"sock": sock, "roh": False, "buf": b""}
            self.clients.append(c)
            sock.readyRead.connect(lambda c=c: self.api_lesen(c))
            sock.disconnected.connect(lambda c=c: self.clients.remove(c) if c in self.clients else None)
            self.an_client(sock, "# DATV-Bake Konsole API. Zeile = Befehl an die Bake. !help zeigt die Steuerbefehle.")

    @staticmethod
    def an_client(sock, text):
        try:
            sock.write((text + "\n").encode())
        except Exception:
            pass

    def api_lesen(self, c):
        c["buf"] += bytes(c["sock"].readAll())
        while b"\n" in c["buf"]:
            z, c["buf"] = c["buf"].split(b"\n", 1)
            self.api_befehl(c, z.decode(errors="replace").strip())

    def api_befehl(self, c, t):
        sock = c["sock"]
        if not t:
            return
        if t.startswith("!"):
            k = t[1:].split()
            cmd = k[0].lower() if k else ""
            if cmd == "help":
                for z in ("# !status         verbunden? Port",
                          "# !log [N]        letzte N Zeilen (Standard 50)",
                          "# !watch / !unwatch  alle neuen Zeilen laufend senden / stoppen",
                          "# !connect [Port] / !disconnect",
                          "# !quit           Verbindung zur API schliessen",
                          "# alles andere    wird als Befehl an die Bake geschickt (z. B. INFO, SET sr 500)"):
                    self.an_client(sock, z)
            elif cmd == "status":
                self.an_client(sock, f"STATUS {'verbunden' if self.ser else 'getrennt'} {self.port.currentText()}")
            elif cmd == "log":
                n = int(k[1]) if len(k) > 1 and k[1].isdigit() else 50
                for z in self.verlauf[-n:]:
                    self.an_client(sock, z)
                self.an_client(sock, "# ende")
            elif cmd == "watch":
                c["roh"] = True
            elif cmd == "unwatch":
                c["roh"] = False
            elif cmd == "connect":
                if len(k) > 1:
                    self.port.setCurrentText(k[1])
                if not self.ser:
                    self.umschalten()
                self.an_client(sock, f"STATUS {'verbunden' if self.ser else 'getrennt'}")
            elif cmd == "disconnect":
                if self.ser:
                    self.trennen()
                self.an_client(sock, "STATUS getrennt")
            elif cmd == "quit":
                sock.disconnectFromHost()
            else:
                self.an_client(sock, "# unbekannt, !help")
            return
        if not self.ser:
            self.an_client(sock, "ERR nicht verbunden (!connect)")
            return
        self.sende(t, api=True)
        self.an_client(sock, f"OK gesendet: {t}")

    def umschalten(self):
        if self.ser:
            self.trennen()
            return
        name = self.port.currentText().strip()
        try:
            ser = serial.Serial()
            ser.port = name
            ser.baudrate = 115200
            ser.timeout = 0.2
            ser.dtr = False
            ser.rts = False
            ser.open()
        except Exception as e:
            QMessageBox.warning(self, "Port", f"{name}\n{e}\n(Belegt, z. B. durch den Browser?)")
            return
        self.ser = ser
        self.leser = Leser(ser)
        self.leser.zeile.connect(self.zeigen)
        self.leser.fehler.connect(self.verloren)
        self.leser.start()
        self.btn_verbinden.setText("Trennen")
        self.erkannt_call = ""
        self.status_setzen("bake", "verbunden", "blau")
        self.status_setzen("erkannt", "-", "grau")
        self.zeigen(f"--- verbunden: {name}")
        self.einstellungen_schreiben(port=name, auto_verbinden=self.chk_auto.isChecked(),
                                     autostart_abbrechen=self.chk_stopp.isChecked())
        if self.chk_stopp.isChecked():
            QTimer.singleShot(2500, self.autostart_abbrechen)   # Bake bootet nach dem Oeffnen neu

    def autostart_abbrechen(self):
        if self.ser and not self.sendet:
            try:
                self.ser.write(b"\r\n")
                self.ser.flush()
                self.zeigen("--- Eingabe gesendet (bricht den Autostart der Bake ab)")
            except Exception:
                pass

    def verloren(self, msg):
        self.zeigen(f"--- Verbindung verloren: {msg}")
        self.trennen()

    def trennen(self):
        if self.leser:
            self.leser.laeuft = False
            self.leser.wait(1500)
            self.leser = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.btn_verbinden.setText("Verbinden")
        self.status_setzen("bake", "nicht verbunden", "grau")
        self.status_setzen("funk", "AUS", "grau")
        self.zeigen("--- getrennt")

    # ---------- Befehle ----------
    def sende(self, cmd, api=False):
        if not self.ser:
            self.zeigen("--- nicht verbunden")
            return False
        # Warnfenster vor BEACON deaktiviert (auf Wunsch)
        # if cmd.upper() == "BEACON" and not api:
        #     r = QMessageBox.question(
        #         self, "Senden", f"BEACON startet die Aussendung auf {self.freq.value():.3f} MHz.\n"
        #         "Ist ein 13-cm-Bandpassfilter oder eine Dummy-Load am Ausgang?",
        #         QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        #     if r != QMessageBox.Yes:
        #         return False
        self.zeigen(f">> {cmd}" + ("  (API)" if api else ""))
        try:
            self.ser.write(cmd.encode() + b"\r\n")
            self.ser.flush()
        except Exception as e:
            self.verloren(str(e))
            return False
        return True

    def beacon_umschalten(self):
        if self.sendet:
            self.zeigen(">> BEACON stoppen (Taste)")
            try:
                self.ser.write(b"\r\n")
                self.ser.flush()
            except Exception as e:
                self.verloren(str(e))
        else:
            self.sende("BEACON")

    def sendestatus(self, an):
        self.sendet = an
        self.btn_beacon.setText("BEACON stoppen" if an else "BEACON starten")
        self.btn_beacon.setStyleSheet("background:#ff7a7a; color:#400000; font-weight:bold;" if an
                                      else "background:#8b1111; color:#ffffff; font-weight:bold;")

    def eingabe_senden(self):
        t = self.eingabe.text().strip()
        if t:
            self.sende(t)
        self.eingabe.clear()

    def lesen(self):
        self.sende("CONFIG")

    def standard(self):
        if QMessageBox.question(self, "Standardwerte", "Alle Werte auf Standard setzen (noch nicht gespeichert)?",
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.sende("DEFAULTS")
            self.sende("CONFIG")

    def werte(self):
        onoff = lambda c: "on" if c.isChecked() else "off"
        return {"call": self.call.text().strip(), "loc": self.loc.text().strip() or "-",
                "freq": f"{self.freq.value():.3f}", "sr": self.sr.currentText(),
                "fec": self.fec.currentText(), "level": f"{self.level.value():.1f}",
                "auto": onoff(self.auto), "wait": str(self.wait.value()),
                "mono": str(self.mono.value()), "cam": str(self.cam.value()),
                "pause": str(self.pause.value()), "monosrc": self.monosrc.currentText(),
                "cammode": self.cammode.currentText(), "pipbg": self.pipbg.currentText(),
                "ovl": onoff(self.ovl), "telem": onoff(self.telem), "led": self.led.currentText(),
                "camh": onoff(self.camh), "camv": onoff(self.camv), "parrot": onoff(self.parrot),
                "preply": str(self.preply.value()), "pstab": str(self.pstab.value()),
                "lo": f"{self.lo.value():.3f}", "xvtr": self.xvtr.currentText(),
                "dci": str(self.dci.value()), "dcq": str(self.dcq.value())}

    def uebernehmen(self):
        paare = list(self.werte().items())
        if self.appass.text():
            paare.append(("appass", self.appass.text()))
        for k, v in paare:
            if not self.sende(f"SET {k} {v}"):
                return False
            time.sleep(0.08)
        self.zeigen("--- Werte gesendet; mit 'Speichern (SAVE)' dauerhaft sichern")
        return True

    # ---------- CONFIG-Zeile in die Felder uebernehmen ----------
    def parse(self, t):
        def g(p):
            m = re.search(p, t)
            return m.group(1) if m else None
        if t.startswith("CFG Parrot "):
            self.parrot.setChecked(g(r"Parrot (ON|OFF)") == "ON")
            if g(r"(?:risposta|reply) (\d+) s"):
                self.preply.setValue(int(g(r"(?:risposta|reply) (\d+) s")))
            if g(r"(?:stabilizzazione|settling) (\d+) s"):
                self.pstab.setValue(int(g(r"(?:stabilizzazione|settling) (\d+) s")))
            return
        if g(r"SR (\d+) kS"):
            self.sr.setCurrentText(g(r"SR (\d+) kS"))
        self.auto.setChecked(g(r"auto (ON|OFF)") == "ON")
        if g(r"freq ([\d.]+) MHz"):
            self.freq.setValue(float(g(r"freq ([\d.]+) MHz")))
        if g(r"FEC (\S+) \|"):
            self.fec.setCurrentText(g(r"FEC (\S+) \|"))
        if g(r"(?:livello|level) (-?[\d.]+) dB"):
            self.level.setValue(float(g(r"(?:livello|level) (-?[\d.]+) dB")))
        m = re.search(r"dc (-?\d+)/(-?\d+)", t)
        if m:
            self.dci.setValue(int(m.group(1)))
            self.dcq.setValue(int(m.group(2)))
        m = re.search(r"(?:monoscopio|test card) (\S+) (\d+) s, camera (\S+) (\d+) s, (?:pausa|pause) (\d+) s", t)
        if m:
            self.monosrc.setCurrentText(m.group(1))
            self.mono.setValue(int(m.group(2)))
            self.cammode.setCurrentText(m.group(3))
            self.cam.setValue(int(m.group(4)))
            self.pause.setValue(int(m.group(5)))
        if g(r"(?:sfondo PiP|PiP background) (\S+)"):
            self.pipbg.setCurrentText(g(r"(?:sfondo PiP|PiP background) (\S+)"))
        self.ovl.setChecked(g(r"(?:sovrimpressione|overlay) (ON|OFF)") == "ON")
        if g(r"(?:avvio|start delay) (\d+) s"):
            self.wait.setValue(int(g(r"(?:avvio|start delay) (\d+) s")))
        if g(r"LED (\S+)"):
            self.led.setCurrentText(g(r"LED (\S+)"))
        self.telem.setChecked(g(r"(?:telemetria|telemetry) (ON|OFF)") == "ON")
        if g(r"(?:QRZ|CALL) (\S+)"):
            self.call.setText(g(r"(?:QRZ|CALL) (\S+)"))
        loc = g(r"LOC (\S+)")
        if loc:
            self.loc.setText("" if loc == "-" else loc)
        self.camh.setChecked(("ribaltata H" in t or "flipped H" in t))
        self.camv.setChecked(("ribaltata V" in t or "flipped V" in t))

    def parse_erw(self, t):
        """EXT-/TELE-Zeilen der Firmware v1.3.0 (CONFIG) in die Felder der Gruppe 'Erweitert' uebernehmen."""
        def setze(key, wert):
            art, w = self.erw[key]
            if art == "bool":
                w.setChecked(wert == "ON")
            elif art == "int":
                w.setValue(int(wert))
            elif art == "wahl":
                w.setCurrentText(str(wert))
            else:
                w.setText(wert)
        m = re.match(r'EXT Wi-Fi client (ON|OFF), network "(.*)", password', t)
        if m:
            setze("wsta", m.group(1))
            setze("wssid", m.group(2))
            return
        m = re.match(r"EXT Parrot Mute (ON|OFF): (\d+) replies, same callsign ignored for (\d+) min, SR \+-(\d+)%", t)
        if m:
            setze("mute", m.group(1))
            for k, g in (("muten", 2), ("muteh", 3), ("mutetol", 4)):
                setze(k, m.group(g))
            return
        m = re.match(r"EXT GPS (ON|OFF) on GPIO(\d+)(.*?) \| slot (ON|OFF) (\d+) s, TX in (even|odd) slots", t)
        if m:
            setze("gps", m.group(1))
            setze("gpspin", m.group(2))
            setze("gpsloc", "ON" if "locator" in m.group(3) else "OFF")
            setze("slot", m.group(4))
            setze("slots", m.group(5))
            setze("slotpar", m.group(6))
            return
        m = re.match(r"EXT automatic QSO (ON|OFF): (calls CQ|reply only), CQ every (\d+) TX slots, at most (\d+)", t)
        if m:
            setze("qso", m.group(1))
            setze("qsomode", "cq" if m.group(2) == "calls CQ" else "answer")
            setze("qsoevery", m.group(3))
            setze("qsotries", m.group(4))
            return
        m = re.match(r"TELE (ON|OFF)\b", t)
        if m:
            setze("tele", m.group(1))

    def log_speichern(self):
        ordner = os.path.join(HIER, "logs")
        os.makedirs(ordner, exist_ok=True)
        name = os.path.join(ordner, time.strftime("konsole_%Y%m%d_%H%M%S.log"))
        with open(name, "w") as f:
            f.write(self.ausgabe.toPlainText() + "\n")
        self.zeigen(f"--- Log gespeichert: {name}")

    def closeEvent(self, e):
        self.server.close()
        self.trennen()
        e.accept()


def main():
    app = QApplication(sys.argv)
    app.setDesktopFileName(APP_NAME)
    app.setWindowIcon(QIcon(os.path.join(HIER, "beacon_konsole_icon_256.png")))
    w = Konsole()
    # Startfenster so gross, dass alles sichtbar ist (linke Spalte ohne Scrollen, soweit der Bildschirm reicht)
    # Auf dem Bildschirm oeffnen, auf dem der Mauszeiger steht; Abstand oben/links, damit die Titelleiste sichtbar bleibt
    schirm = app.screenAt(QCursor.pos()) or app.primaryScreen()
    g = schirm.availableGeometry()
    hoehe = min(g.height() - 90, w.scroll.widget().sizeHint().height() + 150)
    w.resize(min(g.width() - 40, 1500), hoehe)
    w.move(g.left() + 20, g.top() + 50)
    w.show()
    if w.chk_auto.isChecked() and w.port.currentText().strip():
        QTimer.singleShot(500, w.umschalten)   # nur wenn der Nutzer "Beim Start verbinden" gewaehlt hat
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()

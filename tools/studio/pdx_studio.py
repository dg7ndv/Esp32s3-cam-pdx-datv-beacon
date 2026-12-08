"""PDX Beacon Studio (IZ7PDX, GPL-3.0) - Windows app for the ESP32-S3-CAM_PDX DATV Beacon.

Tabs:
  Test card .bin    video or image -> PDXES001 test card ready to upload, with 3 MB estimate and preview
                    (optional: remote-control tones of a channel CH00-CH20 added to the audio)
  Remote control    sub-audio tones of a channel as WAV, MP4 for the transmitter or .bin test card, with automatic
                    verification; verification of any file with the beacon recognizer
  Upload to beacon  microSD via Wi-Fi, Wi-Fi (dashboard) or USB (COM): board status, upload, deletion

Interface in 12 languages (i18n.py, lang/*.py); the language is chosen at the top right (automatic restart).

  python pdx_studio.py
"""
from __future__ import annotations

import os
import sys
import tempfile
import traceback
from pathlib import Path

from PySide6.QtCore import QLocale, QObject, QProcess, QRunnable, QSettings, Qt, QThreadPool, QTimer, QUrl, Signal
from PySide6.QtGui import QColor, QDesktopServices, QFont, QIcon, QPalette, QPixmap
from PySide6.QtWidgets import (QApplication, QButtonGroup, QCheckBox, QComboBox, QDialog, QFileDialog, QFormLayout,
                               QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
                               QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QRadioButton, QSizePolicy,
                               QSlider, QDoubleSpinBox, QAbstractItemView, QHeaderView, QTableWidget, QTableWidgetItem,
                               QTabWidget, QVBoxLayout, QWidget)

sys.path.insert(0, str(Path(__file__).resolve().parent))
import i18n  # noqa: E402
import studio_core as core  # noqa: E402
import tele_core as tele  # noqa: E402
from i18n import T, num  # noqa: E402

APP_NAME = "PDX Beacon Studio"
APP_VERSION = "0.2.0"
ACCENT = "#36c2ff"
WORK = Path(tempfile.gettempdir()) / "pdx_beacon_studio"

STYLE = f"""
QWidget {{ font-size: 10pt; }}
QGroupBox {{ border: 1px solid #2c3a46; border-radius: 6px; margin-top: 14px; padding: 8px 8px 6px 8px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 10px; padding: 0 4px; color: {ACCENT}; font-weight: 600; }}
QPushButton {{ background: #22303b; border: 1px solid #34495a; border-radius: 5px; padding: 6px 12px; }}
QPushButton:hover {{ border-color: {ACCENT}; }}
QPushButton:disabled {{ color: #5d6b76; border-color: #26323b; }}
QPushButton#primary {{ background: #0b5f8a; border-color: {ACCENT}; font-weight: 600; padding: 8px 16px; }}
QPushButton#primary:hover {{ background: #0d70a3; }}
QPushButton#danger {{ background: #4a1f24; border-color: #8a3a44; }}
QTabBar::tab {{ padding: 8px 18px; }}
QTabBar::tab:selected {{ color: {ACCENT}; }}
QProgressBar {{ border: 1px solid #34495a; border-radius: 4px; text-align: center; height: 18px; }}
QProgressBar::chunk {{ background: {ACCENT}; border-radius: 3px; }}
QProgressBar#over::chunk {{ background: #e0503c; }}
QPlainTextEdit {{ background: #0f171d; border: 1px solid #26323b; font-family: Consolas; font-size: 9pt; }}
QLabel#preview {{ background: #0b1115; border: 2px dashed #34495a; border-radius: 6px; color: #7f8f9b; }}
QLabel#hint {{ color: #8fa0ac; }}
QLabel#ok {{ color: #5fd38d; font-weight: 600; }}
QLabel#bad {{ color: #ff7a66; font-weight: 600; }}
"""

ALL_FILES = ";;{all} (*)"


def dark_palette() -> QPalette:
    p = QPalette()
    for role, c in ((QPalette.Window, "#151e25"), (QPalette.WindowText, "#dfe7ee"), (QPalette.Base, "#0f171d"),
                    (QPalette.AlternateBase, "#1a252d"), (QPalette.Text, "#dfe7ee"), (QPalette.Button, "#22303b"),
                    (QPalette.ButtonText, "#dfe7ee"), (QPalette.Highlight, ACCENT), (QPalette.HighlightedText, "#081018"),
                    (QPalette.ToolTipBase, "#22303b"), (QPalette.ToolTipText, "#dfe7ee"), (QPalette.PlaceholderText, "#6d7c87")):
        p.setColor(role, QColor(c))
    return p


def open_path(p) -> None:
    """opens a file or a folder with the system program (Windows, Linux, macOS)"""
    QDesktopServices.openUrl(QUrl.fromLocalFile(str(p)))


def flt(desc_key: str, patterns: str) -> str:
    """file filter for the choice dialogs: translated description + 'All files'"""
    return f"{T(desc_key)} ({patterns})" + ALL_FILES.format(all=T("f_all"))


# ------------------------------------------------------------------------------------------------- background jobs

class _Signals(QObject):
    log = Signal(str)
    progress = Signal(int, int)
    done = Signal(object)
    error = Signal(str)


class Job(QRunnable):
    """runs fn(log, progress) outside the interface; the results come back with signals.

    The job stays alive (Job._live) until the result has been delivered: otherwise, once run() finished, the signals
    object was destroyed and the lambda functions connected to done/error were never called."""
    _live: set = set()

    def __init__(self, fn):
        super().__init__()
        self.fn, self.s = fn, _Signals()
        self.setAutoDelete(False)
        Job._live.add(self)
        self.s.done.connect(self._release)
        self.s.error.connect(self._release)

    def _release(self, *_):
        QTimer.singleShot(0, lambda: Job._live.discard(self))     # after the other deliveries of the same result

    def run(self):
        try:
            self.s.done.emit(self.fn(self.s.log.emit, self.s.progress.emit))
        except Exception as e:  # noqa: BLE001 - any error must be shown to the user
            msg = str(e) or e.__class__.__name__
            if not isinstance(e, (RuntimeError, ValueError, OSError)):
                msg += "\n" + traceback.format_exc(limit=3)
            self.s.error.emit(msg)


# ------------------------------------------------------------------------------------------------- video preview

class PreviewDialog(QDialog):
    def __init__(self, mp4: Path, title: str, parent=None):
        super().__init__(parent)
        self.setWindowTitle(T("pv_title", name=title))
        self.resize(720, 480)
        lay = QVBoxLayout(self)
        try:
            from PySide6.QtMultimedia import QAudioOutput, QMediaPlayer
            from PySide6.QtMultimediaWidgets import QVideoWidget
        except ImportError:
            lay.addWidget(QLabel(T("pv_noplayer")))
            open_path(mp4)
            return
        self.video = QVideoWidget()
        self.audio = QAudioOutput()
        self.player = QMediaPlayer()
        self.player.setVideoOutput(self.video)
        self.player.setAudioOutput(self.audio)
        self.player.setLoops(QMediaPlayer.Infinite)
        self.player.setSource(QUrl.fromLocalFile(str(mp4)))
        lay.addWidget(self.video, 1)
        row = QHBoxLayout()
        note = QLabel(T("pv_note"))
        note.setObjectName("hint")
        row.addWidget(note, 1)
        ext = QPushButton(T("pv_external"))
        ext.clicked.connect(lambda: open_path(mp4))
        row.addWidget(ext)
        lay.addLayout(row)
        self.player.play()

    def closeEvent(self, e):
        if hasattr(self, "player"):
            self.player.stop()
        super().closeEvent(e)


# ------------------------------------------------------------------------------------------------- tab 1: test card

class DropPreview(QLabel):
    dropped = Signal(str)

    def __init__(self):
        super().__init__(T("m_drop"))
        self.setObjectName("preview")
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(480, 270)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setAcceptDrops(True)
        self._pix: QPixmap | None = None

    def dragEnterEvent(self, e):
        if e.mimeData().hasUrls():
            e.acceptProposedAction()

    def dropEvent(self, e):
        urls = e.mimeData().urls()
        if urls:
            self.dropped.emit(urls[0].toLocalFile())

    def set_png(self, data: bytes):
        pix = QPixmap()
        pix.loadFromData(data, "PNG")
        self._pix = pix
        self._rescale()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._rescale()

    def _rescale(self):
        if self._pix and not self._pix.isNull():
            self.setPixmap(self._pix.scaled(self.size() - QPixmap(2, 2).size() * 4, Qt.KeepAspectRatio,
                                            Qt.SmoothTransformation))


class MonoscopeTab(QWidget):
    to_upload = Signal(str)

    def __init__(self, pool: QThreadPool):
        super().__init__()
        self.pool = pool
        self.info: core.SourceInfo | None = None
        self.last_bin: Path | None = None
        self.busy = False
        self._thumb_timer = QTimer(self, singleShot=True, interval=250, timeout=self._load_thumb)

        root = QHBoxLayout(self)
        # --- left: source and preview
        left = QVBoxLayout()
        self.preview = DropPreview()
        self.preview.dropped.connect(self.open_source)
        left.addWidget(self.preview, 1)
        self.src_label = QLabel(T("m_nosource"))
        self.src_label.setObjectName("hint")
        self.src_label.setWordWrap(True)
        left.addWidget(self.src_label)
        srow = QHBoxLayout()
        srow.addWidget(QLabel(T("m_start")))
        self.start = QSlider(Qt.Horizontal)
        self.start.setEnabled(False)
        self.start.valueChanged.connect(self._start_changed)
        srow.addWidget(self.start, 1)
        self.start_lbl = QLabel(num(0.0, ".1f") + " s")
        self.start_lbl.setMinimumWidth(110)
        srow.addWidget(self.start_lbl)
        left.addLayout(srow)
        brow = QHBoxLayout()
        b = QPushButton(T("m_open"))
        b.clicked.connect(self._browse)
        brow.addWidget(b)
        b = QPushButton(T("m_std"))
        b.setToolTip(T("m_std_tip"))
        b.clicked.connect(self.clear_source)
        brow.addWidget(b)
        brow.addStretch(1)
        left.addLayout(brow)
        root.addLayout(left, 3)

        # --- right: settings
        right = QVBoxLayout()
        g = QGroupBox(T("m_g_video"))
        f = QFormLayout(g)
        self.loops = QComboBox()
        for n in range(1, 6):
            self.loops.addItem(num(core.LOOP_UNIT_S * n, ".1f") + " s", n)
        self.loops.setToolTip(T("m_loop_tip"))
        f.addRow(T("m_loop"), self.loops)
        fr = QHBoxLayout()
        self.fill = QRadioButton(T("m_fill"))
        self.fitb = QRadioButton(T("m_fit"))
        self.fill.setChecked(True)
        self.fit_group = QButtonGroup(self)
        for w in (self.fill, self.fitb):
            self.fit_group.addButton(w)
            fr.addWidget(w)
        f.addRow(T("m_frame"), fr)
        right.addWidget(g)

        g = QGroupBox(T("m_g_audio"))
        f = QFormLayout(g)
        self.audio = QComboBox()
        self.audio.addItem(T("m_a_tone"), "tone")
        self.audio.addItem(T("m_a_source"), "source")
        self.audio.addItem(T("m_a_file"), "file")
        self.audio.currentIndexChanged.connect(self._audio_changed)
        f.addRow(T("m_a_src"), self.audio)
        self.audio_file_lbl = QLabel("")
        self.audio_file_lbl.setObjectName("hint")
        f.addRow("", self.audio_file_lbl)
        self.audio_file: Path | None = None
        self.akbps = QComboBox()
        for k in (32, 40, 48, 56, 64):
            self.akbps.addItem(f"{k} kbit/s", k)
        self.akbps.setToolTip(T("m_aq_tip"))
        f.addRow(T("m_aq"), self.akbps)
        self.tele_ch = QComboBox()
        self.tele_ch.addItem(T("m_tele_none"), None)
        for ch in range(tele.N_CH):
            self.tele_ch.addItem(tele.ch_label(ch), ch)
        self.tele_ch.setToolTip(T("m_tele_tip"))
        self.tele_level = tele.LEVEL_DEFAULT
        f.addRow(T("tab_tele"), self.tele_ch)
        right.addWidget(g)

        g = QGroupBox(T("m_g_tx"))
        f = QFormLayout(g)
        self.sr = QComboBox()
        for sr in core.SR_CHOICES:
            self.sr.addItem(f"{sr // 1000} kS", sr)
        self.sr.setCurrentIndex(core.SR_CHOICES.index(333000))
        self.sr.setToolTip(T("m_sr_tip"))
        f.addRow(T("m_sr"), self.sr)
        self.fec = QComboBox()
        for fec in core.FEC_CHOICES:
            self.fec.addItem(fec, fec)
        self.fec.setToolTip(T("m_fec_tip"))
        f.addRow(T("m_fec"), self.fec)
        right.addWidget(g)

        g = QGroupBox(T("m_g_text"))
        f = QFormLayout(g)
        self.text = QCheckBox(T("m_text"))
        f.addRow(self.text)
        self.callsign = QLineEdit()
        self.callsign.setPlaceholderText(T("m_call_ph"))
        f.addRow(T("qrz"), self.callsign)
        self.freq = QLineEdit()
        self.freq.setPlaceholderText(T("m_freq_ph"))
        self.freq.setMaxLength(34)
        f.addRow(T("m_freq"), self.freq)
        self.band = QCheckBox(T("m_band"))
        f.addRow(self.band)
        self.text.toggled.connect(self._text_toggled)
        self._text_toggled(False)
        right.addWidget(g)

        g = QGroupBox(T("m_g_est"))
        v = QVBoxLayout(g)
        self.gauge = QProgressBar()
        self.gauge.setRange(0, 1000)
        v.addWidget(self.gauge)
        self.est_lbl = QLabel()
        self.est_lbl.setWordWrap(True)
        v.addWidget(self.est_lbl)
        right.addWidget(g)

        self.make_btn = QPushButton(T("m_make"))
        self.make_btn.setObjectName("primary")
        self.make_btn.clicked.connect(self.make_bin)
        right.addWidget(self.make_btn)
        self.busy_bar = QProgressBar()
        self.busy_bar.setRange(0, 0)
        self.busy_bar.hide()
        right.addWidget(self.busy_bar)
        self.result = QLabel("")
        self.result.setWordWrap(True)
        right.addWidget(self.result)
        rrow = QHBoxLayout()
        self.prev_btn = QPushButton(T("m_preview"))
        self.prev_btn.clicked.connect(self.preview_bin)
        self.up_btn = QPushButton(T("m_to_upload"))
        self.up_btn.clicked.connect(lambda: self.last_bin and self.to_upload.emit(str(self.last_bin)))
        self.folder_btn = QPushButton(T("open_folder"))
        self.folder_btn.clicked.connect(lambda: self.last_bin and open_path(self.last_bin.parent))
        for w in (self.prev_btn, self.up_btn, self.folder_btn):
            w.setEnabled(False)
            rrow.addWidget(w)
        right.addLayout(rrow)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(110)
        right.addWidget(self.log)
        right.addStretch(1)
        wrap = QWidget()
        wrap.setLayout(right)
        wrap.setMaximumWidth(460)
        root.addWidget(wrap, 2)

        for w in (self.loops, self.akbps, self.sr, self.fec):
            w.currentIndexChanged.connect(self.update_estimate)
        self.loops.currentIndexChanged.connect(self._update_start_range)
        self.fit_group.buttonToggled.connect(lambda *_: self._thumb_timer.start())
        self.update_estimate()

    # --- source
    def _browse(self):
        p, _ = QFileDialog.getOpenFileName(self, T("m_pick"), "",
                                           flt("f_media", "*.mp4 *.mov *.mkv *.avi *.m4v *.webm *.ts *.mpg *.jpg *.jpeg "
                                                          "*.png *.bmp *.gif *.webp"))
        if p:
            self.open_source(p)

    def open_source(self, path: str):
        try:
            self.info = core.probe(path)
        except Exception as e:  # noqa: BLE001
            QMessageBox.warning(self, APP_NAME, T("m_cant_read", err=e))
            return
        self.src_label.setText(f"{Path(path).name}: {self.info.describe()}")
        self.src_label.setObjectName("")
        self.audio.model().item(1).setEnabled(not self.info.is_image and self.info.has_audio)
        if self.audio.currentData() == "source" and not (self.info.has_audio and not self.info.is_image):
            self.audio.setCurrentIndex(0)
        elif not self.info.is_image and self.info.has_audio and self.audio.currentData() == "tone":
            self.audio.setCurrentIndex(1)
        self._update_start_range()
        self._thumb_timer.start(10)

    def clear_source(self):
        self.info = None
        self.preview.setPixmap(QPixmap())
        self.preview._pix = None
        self.preview.setText(T("m_std_preview"))
        self.src_label.setText(T("m_nosource"))
        self.audio.model().item(1).setEnabled(False)
        if self.audio.currentData() == "source":
            self.audio.setCurrentIndex(0)
        self.start.setEnabled(False)

    def _update_start_range(self):
        if not self.info or self.info.is_image:
            self.start.setEnabled(False)
            self.start_lbl.setText(T("m_still") if self.info else "")
            return
        loop_s = core.LOOP_UNIT_S * self.loops.currentData()
        span = max(0.0, self.info.duration - loop_s)
        self.start.setEnabled(span > 0.05)
        self.start.setRange(0, int(span * 10))
        if self.info.duration < loop_s:
            self.start_lbl.setText(T("m_repeated"))
            self.start_lbl.setToolTip(T("m_repeated_tip", s=num(self.info.duration, ".1f")))
        else:
            self._start_changed(self.start.value())

    def _start_changed(self, v: int):
        if self.info and not self.info.is_image:
            loop_s = core.LOOP_UNIT_S * self.loops.currentData()
            self.start_lbl.setText(f"{num(v / 10, '.1f')} – {num(v / 10 + loop_s, '.1f')} s")
            self._thumb_timer.start()

    def _load_thumb(self):
        if not self.info:
            return
        t = 0.0 if self.info.is_image else self.start.value() / 10 + 0.5
        fit = "fill" if self.fill.isChecked() else "fit"
        path = self.info.path
        job = Job(lambda log, prog: core.thumbnail(path, t, fit))
        job.s.done.connect(self.preview.set_png)
        self.pool.start(job)

    def _audio_changed(self):
        if self.audio.currentData() == "file":
            p, _ = QFileDialog.getOpenFileName(self, T("m_pick_audio"), "",
                                               flt("f_audio", "*.wav *.mp3 *.m4a *.aac *.flac *.ogg"))
            if p:
                self.audio_file = Path(p)
                self.audio_file_lbl.setText(Path(p).name + "  " + T("m_audio_rep"))
            else:
                self.audio.setCurrentIndex(0)
                return
        else:
            self.audio_file_lbl.setText("")

    def _text_toggled(self, on: bool):
        self.callsign.setEnabled(on)
        self.freq.setEnabled(on)

    # --- estimate
    def update_estimate(self):
        e = core.estimate(self.sr.currentData(), self.fec.currentData(), self.loops.currentData(), self.akbps.currentData())
        frac = e.bytes_est / core.USER_MAX
        self.gauge.setValue(min(1000, int(frac * 1000)))
        self.gauge.setFormat(T("m_gauge", mb=num(e.bytes_est / 1048576, ".2f"), pct=f"{frac * 100:.0f}"))
        self.gauge.setObjectName("over" if frac > 1 else "")
        self.gauge.style().unpolish(self.gauge)
        self.gauge.style().polish(self.gauge)
        txt = T("m_est", ts=f"{e.ts_bps / 1000:.0f}", v=e.video_k, a=e.audio_k, loop=num(e.loop_s, ".1f"))
        red, yellow = "<br><span style='color:#ff7a66'>{}</span>", "<br><span style='color:#e0a020'>{}</span>"
        if e.video_k < 40:
            txt += red.format(T("m_est_low"))
        elif not e.fits:
            txt += red.format(T("m_est_big"))
        elif e.borderline:
            txt += yellow.format(T("m_est_border"))
        elif e.video_k < 120:
            txt += yellow.format(T("m_est_lowish"))
        self.est_lbl.setText(txt)
        self.make_btn.setEnabled(e.fits and not self.busy)

    # --- creation
    def make_bin(self):
        stem = self.info.path.stem if self.info else "monoscope_std"
        default = str(Path.home() / "Documents" / core.bin_file_name(stem, self.sr.currentData(), self.fec.currentData()))
        out, _ = QFileDialog.getSaveFileName(self, T("m_save"), default, f"{T('f_bin')} (*.bin)")
        if not out:
            return
        o = core.BinOptions(source=self.info.path if self.info else None, out=Path(out),
                            start=self.start.value() / 10 if self.start.isEnabled() else 0.0,
                            loops=self.loops.currentData(), fit="fill" if self.fill.isChecked() else "fit",
                            audio=self.audio.currentData(), audio_file=self.audio_file, audio_k=self.akbps.currentData(),
                            sr=self.sr.currentData(), fec=self.fec.currentData(), text=self.text.isChecked(),
                            band=self.band.isChecked(), callsign=self.callsign.text().strip(),
                            label_freq=self.freq.text().strip(), tele_ch=self.tele_ch.currentData(),
                            tele_level=self.tele_level)
        self.log.clear()
        self._set_busy(True)

        def fn(log, prog):
            core.build_bin(o, log)
            if o.tele_ch is not None:
                log(T("t_verifying"))
                v = tele.verify_file(o.out, o.tele_ch)
                log(("OK: " if v.ok else T("warn") + ": ") + v.summary())
            return core.read_bin(o.out)
        job = Job(fn)
        job.s.log.connect(self.log.appendPlainText)
        job.s.done.connect(self._made)
        job.s.error.connect(self._failed)
        self.pool.start(job)

    def _set_busy(self, on: bool):
        self.busy = on
        self.busy_bar.setVisible(on)
        self.make_btn.setEnabled(not on)
        if on:
            self.result.setText("")
            for w in (self.prev_btn, self.up_btn, self.folder_btn):
                w.setEnabled(False)

    def _made(self, info: core.BinInfo):
        self._set_busy(False)
        self.update_estimate()
        self.last_bin = info.path
        self.result.setObjectName("ok" if info.size <= core.USER_MAX else "bad")
        self.result.style().unpolish(self.result)
        self.result.style().polish(self.result)
        ch = self.tele_ch.currentData()
        extra = "\n" + T("m_done_tele", ch=tele.ch_name(ch)) if ch is not None else ""
        self.result.setText(T("done", name=info.path.name) + f"\n{info.describe()}{extra}")
        for w in (self.prev_btn, self.up_btn, self.folder_btn):
            w.setEnabled(True)

    def _failed(self, msg: str):
        self._set_busy(False)
        self.update_estimate()
        self.log.appendPlainText(T("error") + ": " + msg)
        QMessageBox.critical(self, APP_NAME, T("m_not_made", err=msg))

    def set_tele(self, ch: int | None, level: float):
        self.tele_level = level
        self.tele_ch.setCurrentIndex(0 if ch is None else ch + 1)

    def preview_bin(self):
        if not self.last_bin:
            return
        WORK.mkdir(parents=True, exist_ok=True)
        mp4 = WORK / (self.last_bin.stem + "_preview.mp4")
        job = Job(lambda log, prog: core.bin_to_mp4(self.last_bin, mp4))
        job.s.done.connect(lambda p: PreviewDialog(Path(p), self.last_bin.name, self).exec())
        job.s.error.connect(lambda m: QMessageBox.warning(self, APP_NAME, m))
        self.pool.start(job)


# ------------------------------------------------------------------------------------------------- tab: remote control

class TeleTab(QWidget):
    """sub-audio tones of a channel: WAV, MP4 for the transmitter, .bin test card (Test card tab); verification"""
    to_monoscope = Signal(int, float)

    def __init__(self, pool: QThreadPool):
        super().__init__()
        self.pool = pool
        self.busy = False
        self.video: Path | None = None
        self.last: Path | None = None
        root = QHBoxLayout(self)

        # --- left: channel table
        left = QVBoxLayout()
        g = QGroupBox(T("t_g_channels"))
        v = QVBoxLayout(g)
        self.table = QTableWidget(tele.N_CH, 4)
        self.table.setHorizontalHeaderLabels([T("t_channel"), T("t_tone1"), T("t_tone2"), T("t_function")])
        self.table.verticalHeader().hide()
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        for ch in range(tele.N_CH):
            f1, f2 = tele.st.channel_tones(ch)
            vals = (tele.ch_name(ch), f"{num(f1, '.1f')} Hz", f"{num(f2, '.1f')} Hz",
                    T("t_fn_test") if ch == 0 else T("t_fn_dash"))
            for c, t in enumerate(vals):
                it = QTableWidgetItem(t)
                if c < 3:
                    it.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(ch, c, it)
        h = self.table.horizontalHeader()
        for c in range(3):
            h.setSectionResizeMode(c, QHeaderView.ResizeToContents)
        h.setSectionResizeMode(3, QHeaderView.Stretch)
        self.table.itemSelectionChanged.connect(self._row_changed)
        v.addWidget(self.table)
        note = QLabel(T("t_note"))
        note.setObjectName("hint")
        note.setWordWrap(True)
        v.addWidget(note)
        left.addWidget(g)
        root.addLayout(left, 3)

        # --- right: production and verification
        right = QVBoxLayout()
        g = QGroupBox(T("t_g_tones"))
        f = QFormLayout(g)
        self.ch = QComboBox()
        for ch in range(tele.N_CH):
            self.ch.addItem(tele.ch_label(ch), ch)
        self.ch.currentIndexChanged.connect(self._ch_changed)
        f.addRow(T("t_channel"), self.ch)
        self.level = QDoubleSpinBox()
        self.level.setRange(*tele.LEVEL_RANGE)
        self.level.setSingleStep(1.0)
        self.level.setDecimals(0)
        self.level.setSuffix(" " + T("t_dbfs_tone"))
        self.level.setValue(tele.LEVEL_DEFAULT)
        self.level.setToolTip(T("t_level_tip"))
        f.addRow(T("t_level"), self.level)
        self.clean = QCheckBox(T("t_clean"))
        self.clean.setChecked(True)
        self.clean.setToolTip(T("t_clean_tip"))
        f.addRow(self.clean)
        right.addWidget(g)

        g = QGroupBox(T("t_g_out"))
        f = QFormLayout(g)
        self.kind = QComboBox()
        self.kind.addItem(T("t_k_wav"), "wav")
        self.kind.addItem(T("t_k_card"), "card")
        self.kind.addItem(T("t_k_video"), "video")
        self.kind.addItem(T("t_k_bin"), "bin")
        self.kind.addItem(T("t_k_pd4set"), "pd4set")
        self.kind.currentIndexChanged.connect(self._kind_changed)
        f.addRow(T("t_type"), self.kind)
        self.secs = QComboBox()
        for s in (10, 20, 60, 120):
            self.secs.addItem(f"{s} s", s)
        self.secs.setCurrentIndex(1)
        self.secs.setToolTip(T("t_secs_tip"))
        f.addRow(T("t_secs"), self.secs)
        self.callsign = QLineEdit()
        self.callsign.setPlaceholderText(T("t_call_ph"))
        f.addRow(T("qrz"), self.callsign)
        vrow = QHBoxLayout()
        self.video_lbl = QLabel(T("t_novideo"))
        self.video_lbl.setObjectName("hint")
        vrow.addWidget(self.video_lbl, 1)
        self.video_btn = QPushButton(T("t_pick_video_btn"))
        self.video_btn.clicked.connect(self._pick_video)
        vrow.addWidget(self.video_btn)
        f.addRow(T("m_g_video"), vrow)
        right.addWidget(g)

        self.make_btn = QPushButton(T("t_make"))
        self.make_btn.setObjectName("primary")
        self.make_btn.clicked.connect(self.make)
        right.addWidget(self.make_btn)
        self.busy_bar = QProgressBar()
        self.busy_bar.setRange(0, 0)
        self.busy_bar.hide()
        right.addWidget(self.busy_bar)
        self.result = QLabel("")
        self.result.setWordWrap(True)
        right.addWidget(self.result)
        rrow = QHBoxLayout()
        self.play_btn = QPushButton(T("t_play"))
        self.play_btn.clicked.connect(lambda: self.last and open_path(self.last))
        self.folder_btn = QPushButton(T("open_folder"))
        self.folder_btn.clicked.connect(lambda: self.last and open_path(self.last.parent))
        for w in (self.play_btn, self.folder_btn):
            w.setEnabled(False)
            rrow.addWidget(w)
        right.addLayout(rrow)

        g = QGroupBox(T("t_g_verify"))
        v = QVBoxLayout(g)
        lbl = QLabel(T("t_verify_note"))
        lbl.setObjectName("hint")
        lbl.setWordWrap(True)
        v.addWidget(lbl)
        self.verify_btn = QPushButton(T("t_verify_btn"))
        self.verify_btn.clicked.connect(self.verify_pick)
        v.addWidget(self.verify_btn)
        right.addWidget(g)

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(120)
        right.addWidget(self.log, 1)
        wrap = QWidget()
        wrap.setLayout(right)
        wrap.setMaximumWidth(480)
        root.addWidget(wrap, 2)
        self.table.selectRow(0)
        self._kind_changed()

    # --- choices
    def _row_changed(self):
        rows = self.table.selectionModel().selectedRows()
        if rows and rows[0].row() != self.ch.currentIndex():
            self.ch.setCurrentIndex(rows[0].row())

    def _ch_changed(self, i: int):
        rows = self.table.selectionModel().selectedRows()
        if not rows or rows[0].row() != i:
            self.table.selectRow(i)

    def _kind_changed(self):
        k = self.kind.currentData()
        self.secs.setEnabled(k in ("wav", "card"))
        self.callsign.setEnabled(k in ("card", "pd4set"))
        self.video_btn.setEnabled(k == "video")
        self.clean.setEnabled(k in ("video", "bin"))
        self.make_btn.setText(T("t_go_mono") if k == "bin" else T("t_make21") if k == "pd4set" else T("t_make"))

    def _pick_video(self):
        p, _ = QFileDialog.getOpenFileName(self, T("t_pick_video"), "",
                                           flt("f_video", "*.mp4 *.mov *.mkv *.avi *.m4v *.ts *.mpg"))
        if p:
            self.video = Path(p)
            self.video_lbl.setText(self.video.name)

    def _set_busy(self, on: bool):
        self.busy = on
        self.busy_bar.setVisible(on)
        for w in (self.make_btn, self.verify_btn):
            w.setEnabled(not on)
        if on:
            self.result.setText("")
            for w in (self.play_btn, self.folder_btn):
                w.setEnabled(False)

    def _show(self, v: tele.Verify, made: Path | None):
        self._set_busy(False)
        for t, r in v.windows:
            if r.channel is None:
                self.log.appendPlainText(f"{t:6.1f} s  —     {r.reason}")
            else:
                i, j = tele.st.CHANNELS[r.channel]
                self.log.appendPlainText(f"{t:6.1f} s  {tele.ch_name(r.channel)}  S/N {r.snr_db[i]:4.0f} / "
                                         f"{r.snr_db[j]:4.0f} dB  {T('t_level').lower()} {r.level_dbfs[i]:5.1f} dBFS")
        self.result.setObjectName("ok" if v.ok else "bad")
        self.result.style().unpolish(self.result)
        self.result.style().polish(self.result)
        head = T("done", name=made.name) + "\n" if made else f"{v.path.name}\n"
        self.result.setText(head + ("✔ " if v.ok else "✘ ") + v.summary())
        if made:
            self.last = made
            for w in (self.play_btn, self.folder_btn):
                w.setEnabled(True)

    def _failed(self, msg: str):
        self._set_busy(False)
        self.log.appendPlainText(T("error") + ": " + msg)
        QMessageBox.critical(self, APP_NAME, msg)

    # --- actions
    def make(self):
        ch, level, k = self.ch.currentData(), self.level.value(), self.kind.currentData()
        if k == "bin":
            self.to_monoscope.emit(ch, level)
            return
        if k == "pd4set":
            self.make_pd4set(level)
            return
        if k == "video" and not self.video:
            QMessageBox.information(self, APP_NAME, T("t_video_first"))
            return
        name = {"wav": f"telecontrol_{tele.ch_name(ch)}.wav", "card": f"telecontrol_{tele.ch_name(ch)}.mp4",
                "video": f"{self.video.stem if self.video else ''}_{tele.ch_name(ch)}.mp4"}[k]
        ff = f"{T('f_wav')} (*.wav)" if k == "wav" else f"{T('f_mp4')} (*.mp4)"
        out, _ = QFileDialog.getSaveFileName(self, T("save"), str(Path.home() / "Documents" / name), ff)
        if not out:
            return
        out_p, secs, call, clean, video = Path(out), self.secs.currentData(), self.callsign.text().strip(), \
            self.clean.isChecked(), self.video

        def fn(log, prog):
            if k == "wav":
                tele.make_wav(ch, out_p, secs, level)
            elif k == "card":
                tele.make_card_mp4(ch, out_p, secs, level, call)
            else:
                tele.make_video_mp4(video, ch, out_p, level, clean)
            log(T("t_verifying"))
            return tele.verify_file(out_p, ch)
        self.log.clear()
        self.log.appendPlainText(f"{tele.ch_label(ch)}, {level:.0f} {T('t_dbfs_tone')} → {out_p.name}")
        self._run(fn, out_p)

    def make_pd4set(self, level: float):
        """the 21 slides CH00-CH20 as .ts for the MEDIA source of the Pd4Pdx (transmitted as a copy, in a loop)"""
        d = QFileDialog.getExistingDirectory(self, T("t_pd4_folder"), str(Path.home() / "Documents"))
        if not d:
            return
        outdir = Path(d) / "PDX_TELE_Pd4Pdx"
        call = self.callsign.text().strip()

        def fn(log, prog):
            return tele.make_pd4pdx_set(outdir, call, level, log=log)

        def done(items):
            self._set_busy(False)
            bad = [it for it in items if not it.ok]
            kb = max(it.kbps for it in items)
            self.result.setObjectName("bad" if bad else "ok")
            self.result.style().unpolish(self.result)
            self.result.style().polish(self.result)
            self.result.setText(
                T("t_pd4_done", n=len(items), dir=outdir.name) + "\n" +
                ("✘ " + T("t_pd4_bad", n=len(bad), list=", ".join(tele.ch_name(it.ch) for it in bad)) if bad else
                 "✔ " + T("t_pd4_ok", kb=f"{kb:.0f}", max=tele.PD4PDX_MAX_KBPS)) +
                "\n" + T("t_pd4_copy"))
            self.last = items[0].path if items else None
            self.folder_btn.setEnabled(bool(items))
            self.play_btn.setEnabled(bool(items))

        self.log.clear()
        self.log.appendPlainText(T("t_pd4_log", lvl=f"{level:.0f}", dir=outdir))
        self._run(fn, None, done)

    def verify_pick(self):
        p, _ = QFileDialog.getOpenFileName(self, T("t_verify_pick"), "",
                                           flt("f_verify", "*.wav *.mp3 *.m4a *.mp4 *.mov *.mkv *.ts *.bin"))
        if not p:
            return
        path = Path(p)
        self.log.clear()
        self.log.appendPlainText(T("t_verifying_file", name=path.name))
        self._run(lambda log, prog: tele.verify_file(path), None)

    def _run(self, fn, made: Path | None, done=None):
        self._set_busy(True)
        job = Job(fn)
        job.s.log.connect(self.log.appendPlainText)
        job.s.done.connect(done if done is not None else (lambda v: self._show(v, made)))
        job.s.error.connect(self._failed)
        self.pool.start(job)


# ------------------------------------------------------------------------------------------------- tab: upload

class UploadTab(QWidget):
    def __init__(self, pool: QThreadPool):
        super().__init__()
        self.pool = pool
        self.busy = False
        root = QHBoxLayout(self)

        left = QVBoxLayout()
        g = QGroupBox(T("u_g_link"))
        grid = QGridLayout(g)
        self.via_sd = QRadioButton(T("u_via_sd"))
        self.via_wifi = QRadioButton(T("u_via_wifi"))
        self.via_usb = QRadioButton(T("u_via_usb"))
        self.via_sd.setChecked(True)
        self.host = QLineEdit(core.DEFAULT_HOST)
        self.host.setMaximumWidth(160)
        self.host.setToolTip(T("u_host_tip"))
        grid.addWidget(self.via_sd, 0, 0)
        grid.addWidget(self.host, 0, 1, 2, 1)
        grid.addWidget(self.via_wifi, 1, 0)
        grid.addWidget(self.via_usb, 2, 0)
        self.port = QComboBox()
        self.port.setMinimumWidth(240)
        grid.addWidget(self.port, 2, 1)
        rb = QPushButton(T("u_ports"))
        rb.clicked.connect(self.refresh_ports)
        grid.addWidget(rb, 2, 2)
        hint = QLabel(T("u_hint"))
        hint.setObjectName("hint")
        hint.setWordWrap(True)
        grid.addWidget(hint, 3, 0, 1, 3)
        self.check_btn = QPushButton(T("u_read"))
        self.check_btn.clicked.connect(self.read_status)
        grid.addWidget(self.check_btn, 4, 0, 1, 3)
        self.via_usb.toggled.connect(self._usb_warn)
        left.addWidget(g)

        g = QGroupBox(T("u_g_board"))
        v = QVBoxLayout(g)
        self.status = QLabel("—")
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        v.addWidget(self.status)
        erow = QHBoxLayout()
        self.er_video = QPushButton(T("u_er_video"))
        self.er_image = QPushButton(T("u_er_image"))
        for w, k in ((self.er_video, "VIDEO"), (self.er_image, "IMAGE")):
            w.setObjectName("danger")
            w.clicked.connect(lambda _=False, k=k: self.erase(k))
            erow.addWidget(w)
        v.addLayout(erow)
        note = QLabel(T("u_protected"))
        note.setObjectName("hint")
        note.setWordWrap(True)
        v.addWidget(note)
        left.addWidget(g)
        left.addStretch(1)
        root.addLayout(left, 1)

        right = QVBoxLayout()
        g = QGroupBox(T("u_g_file"))
        v = QVBoxLayout(g)
        frow = QHBoxLayout()
        self.file = QLineEdit()
        self.file.setPlaceholderText(T("u_file_ph"))
        self.file.textChanged.connect(self._file_changed)
        frow.addWidget(self.file, 1)
        b = QPushButton(T("u_browse"))
        b.clicked.connect(self._browse)
        frow.addWidget(b)
        v.addLayout(frow)
        self.file_info = QLabel("")
        self.file_info.setWordWrap(True)
        v.addWidget(self.file_info)
        self.up_btn = QPushButton(T("tab_upload"))
        self.up_btn.setObjectName("primary")
        self.up_btn.setEnabled(False)
        self.up_btn.clicked.connect(self.upload)
        v.addWidget(self.up_btn)
        self.bar = QProgressBar()
        self.bar.setValue(0)
        v.addWidget(self.bar)
        after = QLabel(T("u_after"))
        after.setObjectName("hint")
        after.setWordWrap(True)
        v.addWidget(after)
        right.addWidget(g)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        right.addWidget(self.log, 1)
        root.addLayout(right, 1)
        self.kind: str | None = None
        self.refresh_ports()

    def _usb_warn(self, on: bool):
        if on:
            self.log.appendPlainText(T("u_usb_warn"))

    # --- ports and files
    def refresh_ports(self):
        cur = self.port.currentData()
        self.port.clear()
        for dev, desc in core.serial_ports():
            self.port.addItem(f"{dev}  {desc}", dev)
        if self.port.count() == 0:
            self.port.addItem(T("u_noport"), None)
        else:
            i = max(0, self.port.findData(cur))
            for k in range(self.port.count()):                  # prefers the CH340 of the board
                if cur is None and "CH340" in self.port.itemText(k):
                    i = k
            self.port.setCurrentIndex(i)

    def _browse(self):
        p, _ = QFileDialog.getOpenFileName(self, T("u_g_file"), "",
                                           flt("f_upload", "*.bin *.jpg *.jpeg *.png *.bmp *.webp"))
        if p:
            self.file.setText(p)

    def set_file(self, path: str):
        self.file.setText(path)

    def _file_changed(self, text: str):
        self.kind = None
        p = Path(text.strip().strip('"'))
        if not text or not p.is_file():
            self.file_info.setText("")
            self.up_btn.setEnabled(False)
            return
        try:
            if p.suffix.lower() == ".bin":
                info = core.read_bin(p)
                self.kind = info.kind
                ok = info.kind == "IMAGE" or info.size <= core.SD_MAX
                self.file_info.setText(("✔ " if ok else "✘ ") + info.describe())
                self.file_info.setObjectName("ok" if ok else "bad")
                if not ok:
                    self.kind = None
            else:
                si = core.probe(p)
                if not si.is_image:
                    raise ValueError(T("u_video_needs_bin"))
                self.kind = "IMAGE"
                self.file_info.setText("✔ " + T("u_image_info", w=si.width, h=si.height))
                self.file_info.setObjectName("ok")
        except Exception as e:  # noqa: BLE001
            self.file_info.setText(f"✘ {e}")
            self.file_info.setObjectName("bad")
        self.file_info.style().unpolish(self.file_info)
        self.file_info.style().polish(self.file_info)
        self.up_btn.setEnabled(self.kind is not None and not self.busy)

    # --- operations on the board
    def _target(self) -> tuple[str, str]:
        if self.via_sd.isChecked():
            return "sd", self.host.text().strip() or core.DEFAULT_HOST
        if self.via_wifi.isChecked():
            return "wifi", self.host.text().strip() or core.DEFAULT_HOST
        port = self.port.currentData()
        if not port:
            raise ValueError(T("u_noport_chosen"))
        return "usb", port

    def _run(self, fn, done, what: str):
        if self.busy:
            return
        try:
            mode, where = self._target()
        except ValueError as e:
            QMessageBox.warning(self, APP_NAME, str(e))
            return
        self.busy = True
        for w in (self.up_btn, self.check_btn, self.er_video, self.er_image):
            w.setEnabled(False)
        via = {"sd": "microSD via Wi-Fi ", "wifi": "Wi-Fi "}.get(mode, "")
        self.log.appendPlainText(f"{what} ({via}{where})…")
        job = Job(lambda log, prog: fn(mode, where, log, prog))
        job.s.log.connect(self.log.appendPlainText)
        job.s.progress.connect(lambda a, b: (self.bar.setMaximum(b), self.bar.setValue(a)))
        job.s.done.connect(lambda r: (self._idle(), done(r)))
        job.s.error.connect(lambda m: (self._idle(), self.log.appendPlainText(T("error") + ": " + m),
                                       QMessageBox.critical(self, APP_NAME, m)))
        self.pool.start(job)

    def _idle(self):
        self.busy = False
        for w in (self.check_btn, self.er_video, self.er_image):
            w.setEnabled(True)
        self.up_btn.setEnabled(self.kind is not None)

    def read_status(self):
        def fn(mode, where, log, prog):
            if mode == "sd":
                j = core.wifi_sd_list(where)
                if not j.get("ok"):
                    return [T("u_sd_na", why=j.get("why", "?"))]
                lines = [T("u_sd_free", card=j.get("card", ""), free=j.get("free", "?"), mb=j.get("mb", "?"))]
                for f in j.get("files", []):
                    lines.append(f"{'✔' if f.get('ok') else '✘'} {f.get('name')}  {num(f.get('size', 0) / 1048576, '.2f')} MB  "
                                 f"{f.get('desc', '')}")
                if len(lines) == 1:
                    lines.append(T("u_sd_empty"))
                return lines
            if mode == "wifi":
                j = core.wifi_status(where)
                m = j.get("media", {})
                cfg = j.get("cfg", {})
                return [T("u_st_fw", fw=j.get("fw", "?"), mode=j.get("mode", "?"), temp=j.get("temp", "?")),
                        T("u_st_call", call=cfg.get("call", "?"), src=cfg.get("monosrc", "?")),
                        T("u_st_std", v=m.get("es_std", "?")),
                        T("u_st_usr", v=m.get("es_usr", "?")),
                        T("u_st_pip", v=m.get("img_std", "?")),
                        T("u_st_img", v=m.get("img_usr", "?"))]
            with core.Board(where) as b:
                return [line for line in b.media()]
        self._run(fn, lambda lines: (self.status.setText("<br>".join(lines)), self.log.appendPlainText(T("u_st_done"))),
                  T("u_st_reading"))

    @staticmethod
    def _present(mode: str, where: str, kind: str, name: str = "") -> str:
        """description of what the board currently has in the custom area of that type ('' if empty);
        on the microSD: the file with the same name"""
        if mode == "sd":
            j = core.wifi_sd_list(where)
            if not j.get("ok"):
                raise RuntimeError(T("u_sd_na", why=j.get("why", "?")))
            for f in j.get("files", []):
                if f.get("name", "").lower() == name.lower():
                    return f"{f.get('name')} ({f.get('desc', '')})"
            return ""
        if mode == "wifi":
            m = core.wifi_status(where).get("media", {})
            cur = str(m.get("es_usr" if kind == "VIDEO" else "img_usr", "?"))
            return "" if cur.lower().startswith("assente") or cur.lower().startswith("absent") else cur
        key = "video personalizzato" if kind == "VIDEO" else "immagine personalizzata"   # firmware texts (MEDIA)
        with core.Board(where) as b:
            for line in b.media():
                if line.startswith(key):
                    cur = line[len(key):].strip()
                    return "" if cur.lower().startswith("assente") else cur
        return "?"

    def _ask_over(self, kind: str, action: str, then):
        """reads the board, then asks for confirmation saying WHAT will be replaced or deleted"""
        def done(cur: str):
            empty = not cur
            what = T("u_what_video") if kind == "VIDEO" else T("u_what_image")
            if self.via_sd.isChecked():
                what = T("u_what_sd")
            if empty:
                if action == "erase":
                    QMessageBox.information(self, APP_NAME, T("u_already_absent", what=what))
                    return
                msg = T("u_empty_load", name=Path(self.file.text().strip().strip(chr(34))).name)
            else:
                msg = T("u_overwrite_erase" if action == "erase" else "u_overwrite_load", what=what, cur=cur)
            box = QMessageBox(QMessageBox.Question if empty else QMessageBox.Warning, APP_NAME, msg,
                              QMessageBox.Yes | QMessageBox.No, self)
            box.setDefaultButton(QMessageBox.Yes if empty else QMessageBox.No)
            if box.exec() == QMessageBox.Yes:
                then()
        name = Path(self.file.text().strip().strip('"')).name
        self._run(lambda mode, where, log, prog: self._present(mode, where, kind, name), done, T("u_checking"))

    def upload(self):
        p = Path(self.file.text().strip().strip('"'))
        kind = self.kind
        if not kind:
            return
        if self.via_sd.isChecked():
            if kind != "VIDEO":
                QMessageBox.warning(self, APP_NAME, T("u_sd_only_bin"))
                return
            if not core.sd_name_ok(p.name):
                QMessageBox.warning(self, APP_NAME, T("u_sd_bad_name"))
                return
        elif kind == "VIDEO" and p.stat().st_size > core.USER_MAX:
            QMessageBox.warning(self, APP_NAME, T("u_too_big_flash"))
            return
        self._ask_over(kind, "upload", lambda: self._do_upload(p, kind))

    def _do_upload(self, p: Path, kind: str):
        def fn(mode, where, log, prog):
            data = p.read_bytes() if p.suffix.lower() == ".bin" else core.image_bin(p)
            if mode != "sd":
                core.check_upload_data(kind, data)
            log(T("u_bytes", n=len(data)) + ("" if mode in ("wifi", "sd") else
                " " + T("u_usb_time", min=f"{len(data) / 5200 / 60:.0f}")))
            if mode == "sd":
                return core.wifi_sd_upload(p.name, data, where, prog)
            if mode == "wifi":
                return core.wifi_upload(kind, data, where, prog)
            with core.Board(where) as b:
                return b.upload(kind, data, prog)
        self._run(fn, lambda msg: (self.log.appendPlainText(f"OK: {msg}"), self.read_status()), T("u_loading"))

    def erase(self, kind: str):
        if self.via_sd.isChecked():
            QMessageBox.information(self, APP_NAME, T("u_sd_erase_info"))
            return
        self._ask_over(kind, "erase", lambda: self._do_erase(kind))

    def _do_erase(self, kind: str):
        def fn(mode, where, log, prog):
            if mode == "wifi":
                return core.wifi_erase(kind, where)
            with core.Board(where) as b:
                return b.erase(kind)
        self._run(fn, lambda msg: (self.log.appendPlainText(f"OK: {msg}"), self.read_status()), T("u_erasing"))


# ------------------------------------------------------------------------------------------------- window

def settings() -> QSettings:
    return QSettings("IZ7PDX", "PDX Beacon Studio")


def restart_app():
    """restarts the program (language change): the PyInstaller .exe or python + script"""
    args = sys.argv[1:] if getattr(sys, "frozen", False) else [str(Path(__file__).resolve())] + sys.argv[1:]
    QProcess.startDetached(sys.executable, args)
    QApplication.quit()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"{APP_NAME} — ESP32-S3-CAM_PDX DATV Beacon")
        self.resize(1180, 760)
        self.pool = QThreadPool.globalInstance()
        central = QWidget()
        lay = QVBoxLayout(central)
        head = QHBoxLayout()
        t = QLabel(APP_NAME)
        f = QFont()
        f.setPointSize(17)
        f.setBold(True)
        t.setFont(f)
        t.setStyleSheet(f"color: {ACCENT};")
        head.addWidget(t)
        sub = QLabel(T("app_sub"))
        sub.setObjectName("hint")
        head.addWidget(sub)
        head.addStretch(1)
        self.lang = QComboBox()
        for code, name in i18n.LANGS:
            self.lang.addItem(name, code)
        self.lang.setCurrentIndex(i18n.CODES.index(i18n.lang()))
        self.lang.setToolTip(T("lang_tip"))
        self.lang.currentIndexChanged.connect(self._lang_changed)
        head.addWidget(self.lang)
        ver = QLabel(f"IZ7PDX · GPL-3.0 · {APP_VERSION}")
        ver.setObjectName("hint")
        head.addWidget(ver)
        lay.addLayout(head)
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        line.setStyleSheet("color: #2c3a46;")
        lay.addWidget(line)
        self.tabs = QTabWidget()
        self.mono = MonoscopeTab(self.pool)
        self.tele = TeleTab(self.pool)
        self.upload = UploadTab(self.pool)
        self.tabs.addTab(self.mono, T("tab_mono"))
        self.tabs.addTab(self.tele, T("tab_tele"))
        self.tabs.addTab(self.upload, T("tab_upload"))
        self.mono.to_upload.connect(self._go_upload)
        self.tele.to_monoscope.connect(self._go_mono)
        lay.addWidget(self.tabs, 1)
        self.setCentralWidget(central)

    def _lang_changed(self, i: int):
        code = self.lang.itemData(i)
        if code == i18n.lang():
            return
        settings().setValue("lang", code)
        if any(tab.busy for tab in (self.mono, self.tele, self.upload)):
            i18n.set_lang(code)
            QMessageBox.information(self, APP_NAME, T("lang_later"))
            return
        restart_app()

    def _go_mono(self, ch: int, level: float):
        self.mono.set_tele(ch, level)
        self.tabs.setCurrentWidget(self.mono)
        self.mono.log.appendPlainText(T("m_tele_go", ch=tele.ch_label(ch), lvl=f"{level:.0f}"))

    def _go_upload(self, path: str):
        self.upload.set_file(path)
        self.tabs.setCurrentWidget(self.upload)


def selftest(out_dir: str) -> int:
    """package check without an interface: standard test card + preview, result in selftest.txt"""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    lines = [f"{APP_NAME} {APP_VERSION}"]
    try:
        lines.append(f"ffmpeg: {core.ffmpeg()}")
        missing = [c for c in i18n.CODES if set(i18n.table("it")) - set(i18n.table(c))]
        lines.append("lang: " + ("OK " + " ".join(i18n.CODES) if not missing else "MISSING KEYS " + " ".join(missing)))
        o = core.BinOptions(None, out / "selftest.bin", text=True, callsign="TEST", label_freq="2375.000 MHz")
        core.build_bin(o, log=lambda s: None)
        info = core.read_bin(o.out)
        lines.append(f"bin: {info.describe()}")
        p = core.probe(core.bin_to_mp4(o.out, out / "selftest.mp4"))
        lines.append(f"preview: {p.describe()}")
        ok = info.kind == "VIDEO" and info.video_units == 480 and p.width == 640 and not missing
    except BaseException as e:  # noqa: BLE001
        lines.append(f"ERROR: {e!r}")
        ok = False
    lines.append("SELFTEST OK" if ok else "SELFTEST FAILED")
    (out / "selftest.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if ok else 1


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--selftest":
        return selftest(sys.argv[2])
    app = QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    saved = settings().value("lang", "")
    i18n.set_lang(saved if saved in i18n.CODES else i18n.guess(QLocale.system().name()))
    app.setStyle("Fusion")
    app.setPalette(dark_palette())
    app.setStyleSheet(STYLE)
    icon = Path(__file__).with_name("pdx_studio.ico")
    if icon.exists():
        app.setWindowIcon(QIcon(str(icon)))
    try:
        core.ffmpeg()
    except SystemExit:
        QMessageBox.critical(None, APP_NAME, T("no_ffmpeg"))
        return 1
    w = MainWindow()
    w.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())

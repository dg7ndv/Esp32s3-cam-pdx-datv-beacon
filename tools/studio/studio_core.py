"""PDX Beacon Studio (IZ7PDX, GPL-3.0) - app logic, without a graphical interface (testable on its own).

Uses the repository tools as they are: make_es.py (PDXES001 test card), make_bg.py (PDXIMG01 image),
the same protocol as upload_media.py (serial) and the dashboard APIs (/api/status, /api/upload, /api/erase).
"""
from __future__ import annotations

import contextlib
import http.client
import io
import json
import os
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

if getattr(sys, "frozen", False):                       # PyInstaller .exe: tools and ffmpeg inside the package
    BASE = Path(getattr(sys, "_MEIPASS"))
    TOOLS = BASE / "tools"
    os.environ["PATH"] = str(BASE / "ffmpeg") + os.pathsep + os.environ.get("PATH", "")
else:
    TOOLS = Path(__file__).resolve().parent.parent
for p in (TOOLS, TOOLS / "dvbs2", TOOLS / "subtone"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import encoder as dvbs2  # noqa: E402
import make_bg  # noqa: E402
import make_es  # noqa: E402
from make_symbols import find_ffmpeg  # noqa: E402

LOOP_UNIT_S = make_es.LOOP_UNIT_S                       # 19.2 s
USER_MAX = make_es.USER_MAX                             # 3 MB
SR_CHOICES = (125000, 250000, 333000, 500000, 1000000)
FEC_CHOICES = ("1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10")
NOWIN = 0x08000000 if os.name == "nt" else 0             # no console windows for ffmpeg

ProgressFn = Callable[[int, int], None]
LogFn = Callable[[str], None]


def _run(cmd: list[str], **kw) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, check=True, capture_output=True, creationflags=NOWIN, **kw)


def ffmpeg() -> str:
    return find_ffmpeg("ffmpeg")


def ffprobe() -> str:
    return find_ffmpeg("ffprobe")


# ------------------------------------------------------------------------------------------------- source

IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".gif", ".webp", ".tif", ".tiff", ".heic"}


@dataclass
class SourceInfo:
    path: Path
    is_image: bool
    width: int
    height: int
    duration: float          # 0 for images
    has_audio: bool

    def describe(self) -> str:
        if self.is_image:
            return f"immagine {self.width}x{self.height}"
        a = "con audio" if self.has_audio else "senza audio"
        return f"video {self.width}x{self.height}, {self.duration:.1f} s, {a}"


def probe(path: str | Path) -> SourceInfo:
    path = Path(path)
    r = _run([ffprobe(), "-v", "error", "-show_entries", "stream=codec_type,width,height:format=duration",
              "-of", "json", str(path)])
    j = json.loads(r.stdout or b"{}")
    streams = j.get("streams", [])
    v = next((s for s in streams if s.get("codec_type") == "video"), None)
    if not v:
        raise ValueError("nessuna immagine o video nel file")
    dur = float(j.get("format", {}).get("duration") or 0)
    is_image = path.suffix.lower() in IMAGE_EXT or dur < 0.2
    return SourceInfo(path, is_image, int(v.get("width", 0)), int(v.get("height", 0)), 0.0 if is_image else dur,
                      any(s.get("codec_type") == "audio" for s in streams))


def _fit_filter(fit: str) -> str:
    """'fill' = fills the 16:9 by cropping at the center; 'fit' = whole picture with black bars"""
    if fit == "fill":
        return "scale=640:360:force_original_aspect_ratio=increase,crop=640:360,setsar=1"
    return "scale=640:360:force_original_aspect_ratio=decrease,pad=640:360:(ow-iw)/2:(oh-ih)/2,setsar=1"


def thumbnail(path: str | Path, t: float = 0.0, fit: str = "fill") -> bytes:
    """one 640x360 frame as PNG, as it will appear in the test card"""
    r = _run([ffmpeg(), "-v", "error", "-ss", f"{max(0.0, t):.3f}", "-i", str(path), "-frames:v", "1",
              "-vf", _fit_filter(fit), "-f", "image2pipe", "-c:v", "png", "-"])
    return r.stdout


# ------------------------------------------------------------------------------------------------- estimate

@dataclass
class Estimate:
    ts_bps: float
    video_k: int
    audio_k: int
    loop_s: float
    bytes_est: int

    @property
    def fits(self) -> bool:
        """the estimate is conservative: up to 115% of the 3 MB is tried (make_es checks the real size)"""
        return self.bytes_est <= USER_MAX * 1.15 and self.video_k >= 40

    @property
    def borderline(self) -> bool:
        return USER_MAX < self.bytes_est <= USER_MAX * 1.15


def estimate(sr: int, fec: str, loops: int, audio_k: int) -> Estimate:
    """same formula as make_es: video sized on the firmware multiplexer (tables, whole packets, audio)"""
    ts = dvbs2.Encoder(fec, "normal", True).ts_bitrate(sr)
    video_k = make_es.video_kbps(ts, audio_k)
    loop_s = LOOP_UNIT_S * loops
    # x265 with VBV usually stays below the nominal, but at low bitrates (125 kS) it exceeds it by up to ~9%: +10% to be safe;
    # plus 16 table bytes per unit and the header
    units = int(loop_s * 25) + int(loop_s * 48000 / 1024)
    return Estimate(ts, video_k, audio_k, loop_s, int((video_k + audio_k) * 1000 / 8 * loop_s * 1.10) + 16 * units + 64)


# ------------------------------------------------------------------------------------------------- test card .bin

@dataclass
class BinOptions:
    source: Path | None                    # None = standard test card (bars)
    out: Path
    start: float = 0.0
    loops: int = 1
    fit: str = "fill"                      # fill | fit
    audio: str = "tone"                    # tone | source | file
    audio_file: Path | None = None
    audio_k: int = 32
    sr: int = 333000
    fec: str = "1/2"
    text: bool = False
    band: bool = False
    callsign: str = ""
    label_freq: str = ""
    tele_ch: int | None = None             # remote control: channel CH00-CH20 added to the audio (None = none)
    tele_level: float = -24.0              # dBFS per tone


def bin_file_name(stem: str, sr: int, fec: str) -> str:
    """proposed name for the test card: source + minimum SR + most robust FEC it is to be transmitted with,
    e.g. IZ7PDX_SR_Min_333kS_FEC1-2.bin; only characters suitable for the microSD, at most 47 characters"""
    tail = f"_SR_Min_{sr // 1000}kS_FEC{fec.replace('/', '-')}.bin"
    clean = "".join(ch if ch.isascii() and (ch.isalnum() or ch in "-_") else "_" for ch in stem).strip("_") or "monoscopio"
    return clean[:47 - len(tail)] + tail


def prepare_source(o: BinOptions, info: SourceInfo | None, workdir: Path, log: LogFn) -> tuple[list[str], list[str]]:
    """cut (start and loop length) and 16:9 framing of the source into a near-lossless intermediate file;
    returns the video and audio arguments for make_es"""
    # the intermediate file name becomes the test card label (make_es uses the file name)
    stem = "".join(ch if ch.isascii() and (ch.isalnum() or ch in "-_") else "_" for ch in (o.source.stem if o.source else "std"))[:35] or "monoscopio"
    if o.source is None or info is None:
        vargs = []
    elif info.is_image:
        png = workdir / f"{stem}.png"
        _run([ffmpeg(), "-v", "error", "-y", "-i", str(o.source), "-frames:v", "1", "-vf", _fit_filter(o.fit), str(png)])
        vargs = ["--image", str(png)]
    else:
        loop_s = LOOP_UNIT_S * o.loops
        mp4 = workdir / f"{stem}.mp4"
        log(f"preparo la sorgente: da {o.start:.1f} s, {loop_s:.1f} s, 640x360 25 fps ({'ritaglio' if o.fit == 'fill' else 'bande nere'})")
        cmd = [ffmpeg(), "-v", "error", "-y", "-ss", f"{o.start:.3f}", "-i", str(o.source), "-t", f"{loop_s + 1.0:.3f}",
               "-vf", _fit_filter(o.fit) + ",fps=25", "-c:v", "libx264", "-preset", "veryfast", "-crf", "12",
               "-pix_fmt", "yuv420p"]
        cmd += ["-c:a", "aac", "-b:a", "192k", "-ac", "1", "-ar", "48000"] if info.has_audio else ["-an"]
        _run(cmd + [str(mp4)])
        vargs = ["--video", str(mp4)]
    aargs: list[str] = []
    if o.audio == "source":
        if info is None or info.is_image or not info.has_audio:
            raise ValueError("la sorgente non ha audio: scegliere il tono o un file")
        aargs = ["--audio", vargs[1]]
    elif o.audio == "file":
        if not o.audio_file:
            raise ValueError("scegliere il file audio")
        aargs = ["--audio", str(o.audio_file)]
    if o.tele_ch is not None:
        import tele_core
        media = Path(vargs[1]) if vargs and vargs[0] == "--video" and info is not None and info.has_audio else None
        log(f"telecontrollo: {tele_core.ch_label(o.tele_ch)} a {o.tele_level:.0f} dBFS per tono")
        aargs = ["--audio", str(tele_core.bin_audio(o, media, workdir))]
    return vargs, aargs


def build_bin(o: BinOptions, log: LogFn = print) -> Path:
    """creates the PDXES001 test card with make_es.py; returns the file path"""
    info = probe(o.source) if o.source else None
    with tempfile.TemporaryDirectory(prefix="pdxstudio_") as td:
        vargs, aargs = prepare_source(o, info, Path(td), log)
        argv = ["make_es.py", "--sr", str(o.sr), "--rate-fec", o.fec, "--loops", str(o.loops),
                "--audio-kbps", str(o.audio_k), "-o", str(o.out), *vargs, *aargs]
        if not o.text:
            argv.append("--no-text")
        else:
            if o.callsign:
                argv += ["--callsign", o.callsign]
            if o.label_freq:
                argv += ["--label-freq", o.label_freq]
        if not o.band:
            argv.append("--no-band")
        log("codifica H.265 + AAC (può richiedere qualche minuto)…")
        buf = io.StringIO()
        old = sys.argv
        try:
            sys.argv = argv
            with contextlib.redirect_stdout(buf):
                make_es.main()
        except SystemExit as e:
            raise RuntimeError(str(e) or "make_es: errore") from None
        except subprocess.CalledProcessError as e:
            raise RuntimeError(f"ffmpeg: {(e.stderr or b'').decode('utf-8', 'replace')[-400:]}") from None
        finally:
            sys.argv = old
            for line in buf.getvalue().splitlines():
                log(line)
    return o.out


# ------------------------------------------------------------------------------------------------- reading .bin

@dataclass
class BinInfo:
    path: Path
    size: int
    kind: str              # VIDEO (PDXES001) | IMAGE (PDXIMG01)
    label: str
    loop_s: float = 0.0
    video_units: int = 0
    audio_units: int = 0
    vcodec: str = ""

    def describe(self) -> str:
        if self.kind == "IMAGE":
            return f"immagine PDXIMG01 \"{self.label}\", {self.size / 1024:.0f} KB"
        ok = "entra nei 3 MB" if self.size <= USER_MAX else "OLTRE i 3 MB"
        return (f"monoscopio \"{self.label}\": {self.vcodec}, loop {self.loop_s:.1f} s, {self.video_units} immagini, "
                f"{self.audio_units} frame audio, {self.size / 1048576:.2f} MB ({ok})")


def read_bin(path: str | Path) -> BinInfo:
    path = Path(path)
    d = path.read_bytes()
    if d[:8] == b"PDXIMG01":
        _, w, h, fmt, n, crc, lab = struct.unpack_from("<8sHHIII36s", d)
        return BinInfo(path, len(d), "IMAGE", lab.split(b"\0")[0].decode("ascii", "replace"))
    if d[:8] != b"PDXES001":
        raise ValueError("non è un file del beacon (PDXES001 o PDXIMG01)")
    _, units, ticks, vtype, atype, off, lab = struct.unpack_from("<8sIIIII36s", d)
    kinds = [struct.unpack_from("<B3xIII", d, 64 + 16 * i)[0] for i in range(units)]
    return BinInfo(path, len(d), "VIDEO", lab.split(b"\0")[0].decode("ascii", "replace"), ticks / 90000,
                   kinds.count(0), kinds.count(1), "H.265" if vtype == 0x24 else "H.264")


def read_es_units(path: str | Path) -> list[tuple[int, int, bytes]]:
    """units of a PDXES001 test card as make_es uses them: [(type 0 video / 1 audio, pts, data)]"""
    d = Path(path).read_bytes()
    if d[:8] != b"PDXES001":
        raise ValueError("non è un monoscopio video (PDXES001)")
    _, units, ticks, vtype, atype, off, _ = struct.unpack_from("<8sIIIII36s", d)
    out = []
    for i in range(units):
        k, pts, o, n = struct.unpack_from("<B3xIII", d, 64 + 16 * i)
        out.append((k, pts, d[off + o:off + o + n]))
    return out


def bin_to_mp4(path: str | Path, out: str | Path) -> Path:
    """rebuilds a viewable MP4 from the .bin: it is exactly the content the beacon will transmit"""
    d = Path(path).read_bytes()
    if d[:8] != b"PDXES001":
        raise ValueError("anteprima solo per i monoscopi video (PDXES001)")
    _, units, ticks, vtype, atype, off, _ = struct.unpack_from("<8sIIIII36s", d)
    v, a = bytearray(), bytearray()
    for i in range(units):
        k, pts, o, n = struct.unpack_from("<B3xIII", d, 64 + 16 * i)
        (v if k == 0 else a).extend(d[off + o:off + o + n])
    out = Path(out)
    with tempfile.TemporaryDirectory(prefix="pdxstudio_") as td:
        vf, af = Path(td) / ("v.hevc" if vtype == 0x24 else "v.h264"), Path(td) / "a.aac"
        vf.write_bytes(v)
        af.write_bytes(a)
        _run([ffmpeg(), "-v", "error", "-y", "-r", "25", "-i", str(vf), "-i", str(af), "-c:v", "copy", "-c:a", "copy",
              *(["-tag:v", "hvc1"] if vtype == 0x24 else []), str(out)])
    return out


def image_bin(path: str | Path) -> bytes:
    """any image -> PDXIMG01 (16:9 center crop, 320x180), like the web page"""
    return make_bg.build(str(path), Path(path).stem)


# ------------------------------------------------------------------------------------------------- board via Wi-Fi

DEFAULT_HOST = "192.168.4.1"


def wifi_status(host: str = DEFAULT_HOST, timeout: float = 3.0) -> dict:
    c = http.client.HTTPConnection(host, 80, timeout=timeout)
    try:
        c.request("GET", "/api/status")
        r = c.getresponse()
        return json.loads(r.read().decode("utf-8", "replace"))
    finally:
        c.close()


def wifi_upload(kind: str, data: bytes, host: str = DEFAULT_HOST, progress: ProgressFn | None = None) -> str:
    """POST /api/upload?kind=video|image like the dashboard, in blocks for the progress bar"""
    c = http.client.HTTPConnection(host, 80, timeout=60)
    try:
        c.putrequest("POST", f"/api/upload?kind={kind.lower()}")
        c.putheader("Content-Type", "application/octet-stream")
        c.putheader("Content-Length", str(len(data)))
        c.endheaders()
        step = 4096
        for off in range(0, len(data), step):
            c.send(data[off:off + step])
            if progress:
                progress(min(off + step, len(data)), len(data))
        j = json.loads(c.getresponse().read().decode("utf-8", "replace"))
    finally:
        c.close()
    if not j.get("ok"):
        raise RuntimeError(j.get("msg", "caricamento non riuscito"))
    return j.get("msg", "caricato")


def wifi_erase(kind: str, host: str = DEFAULT_HOST) -> str:
    c = http.client.HTTPConnection(host, 80, timeout=30)
    try:
        c.request("POST", f"/api/erase?kind={kind.lower()}", body=b"")
        j = json.loads(c.getresponse().read().decode("utf-8", "replace"))
    finally:
        c.close()
    if not j.get("ok"):
        raise RuntimeError(j.get("msg", "cancellazione non riuscita"))
    return j.get("msg", "cancellato")


# ------------------------------------------------------------------------------------------------- microSD via Wi-Fi
# firmware v1.3.0-dev-NET5 and later: several .bin test cards in the /beacon folder of the board's microSD

SD_MAX = 4 * 1024 * 1024


def sd_name_ok(name: str) -> bool:
    bad = set('"\\/|:*?<>')
    return (5 <= len(name) <= 47 and name.lower().endswith(".bin") and all(32 <= ord(c) <= 126 for c in name)
            and not any(c in bad for c in name))


def wifi_sd_list(host: str = DEFAULT_HOST, timeout: float = 10.0) -> dict:
    """GET /api/sd: {"ok":..,"card":..,"mb":..,"free":..,"files":[{"name","size","ok","desc"}]}"""
    c = http.client.HTTPConnection(host, 80, timeout=timeout)
    try:
        c.request("GET", "/api/sd")
        r = c.getresponse()
        if r.status == 404:
            raise RuntimeError("il firmware della scheda non gestisce ancora la microSD (serve v1.3.0-dev-NET5 o seguente)")
        return json.loads(r.read().decode("utf-8", "replace"))
    finally:
        c.close()


def wifi_sd_upload(name: str, data: bytes, host: str = DEFAULT_HOST, progress: ProgressFn | None = None) -> str:
    """POST /api/sdupload?name=<file.bin>: the file goes into the /beacon folder of the microSD (same name = replaced)"""
    if not sd_name_ok(name):
        raise ValueError("nome del file non adatto alla microSD: .bin, al massimo 47 caratteri, senza caratteri speciali")
    if len(data) > SD_MAX:
        raise ValueError("file oltre 4 MB")
    from urllib.parse import quote
    c = http.client.HTTPConnection(host, 80, timeout=60)
    try:
        c.putrequest("POST", "/api/sdupload?name=" + quote(name))
        c.putheader("Content-Type", "application/octet-stream")
        c.putheader("Content-Length", str(len(data)))
        c.endheaders()
        step = 8192
        for off in range(0, len(data), step):
            c.send(data[off:off + step])
            if progress:
                progress(min(off + step, len(data)), len(data))
        j = json.loads(c.getresponse().read().decode("utf-8", "replace"))
    finally:
        c.close()
    if not j.get("ok"):
        raise RuntimeError(j.get("msg", "caricamento non riuscito"))
    return j.get("msg", "caricato")


# ------------------------------------------------------------------------------------------------- board via USB

def serial_ports() -> list[tuple[str, str]]:
    from serial.tools import list_ports
    return [(p.device, p.description) for p in sorted(list_ports.comports(), key=lambda p: p.device)]


class Board:
    """serial port of the beacon (115200, no reset on opening); same protocol as upload_media.py"""
    BLOCK = 2048

    def __init__(self, port: str):
        import serial
        self.p = serial.Serial()
        self.p.port, self.p.baudrate, self.p.timeout = port, 115200, 0.2
        self.p.dtr = self.p.rts = False
        self.p.open()
        time.sleep(0.2)
        self.p.reset_input_buffer()
        self._buf = b""

    def close(self):
        self.p.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()

    def _line(self, prefixes: tuple, timeout: float) -> str:
        end = time.time() + timeout
        while True:
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                s = line.decode("utf-8", "replace").strip()
                if s.startswith(prefixes):
                    return s
            if time.time() > end:
                raise RuntimeError("nessuna risposta dalla scheda (TX ferma? porta giusta?)")
            self._buf += self.p.read(256)

    def media(self) -> list[str]:
        self.p.write(b"MEDIA\n")
        out = [self._line(("MEDIA",), 5)]
        for _ in range(3):
            out.append(self._line(("MEDIA",), 2))
        return [s[6:].strip() for s in out]

    def erase(self, kind: str) -> str:
        self.p.write(f"MEDIAERASE {kind.upper()}\n".encode())
        r = self._line(("OK", "ERR"), 15)
        if r.startswith("ERR"):
            raise RuntimeError(r)
        return r

    def upload(self, kind: str, data: bytes, progress: ProgressFn | None = None) -> str:
        self.p.write(f"MEDIAW {kind.upper()} {len(data)} {zlib.crc32(data):08x}\n".encode())
        r = self._line(("READY", "ERR"), 15)
        if r.startswith("ERR"):
            raise RuntimeError(r)
        for off in range(0, len(data), self.BLOCK):
            self.p.write(data[off:off + self.BLOCK])
            r = self._line(("ACK", "ERR"), 15)
            if r.startswith("ERR"):
                raise RuntimeError(r)
            if progress:
                progress(min(off + self.BLOCK, len(data)), len(data))
        r = self._line(("OK", "ERR"), 30)
        if r.startswith("ERR"):
            raise RuntimeError(r)
        return r


def check_upload_data(kind: str, data: bytes) -> None:
    magic = b"PDXES001" if kind.upper() == "VIDEO" else b"PDXIMG01"
    if data[:8] != magic:
        raise ValueError(f"il file non è un {'monoscopio video (PDXES001)' if kind.upper() == 'VIDEO' else 'immagine PDXIMG01'}")
    if kind.upper() == "VIDEO" and len(data) > USER_MAX:
        raise ValueError("file oltre i 3 MB dell'area del video personalizzato")

"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - test card as elementary streams for the TS multiplexer of the firmware (ESPLAY, phase C2).

Generates with ffmpeg the test card (H.265 640x360 25 fps, GOP 48 = 1.92 s, AAC mono 32 kbit/s, 1 kHz tone) lasting
exactly 19.2 s: common multiple of the pictures (40 ms) and of the AAC frames (1024 samples at 48 kHz = 21.33 ms), so the
loop restarts from an IDR picture and the audio stays in step. Then it extracts the PES from the TS (one unit = one PES) with the relative PTS.

Format "PDXES001" (little endian):
  64-byte header: magic[8], units, loop duration (90 kHz ticks), video stream_type, audio stream_type,
                         data offset, label[36]
  table: per unit  type (0 video, 1 audio), 3 reserved bytes, relative pts (90 kHz), offset, length
  data: content of the PES without PES header
Standard test card (protected, written only by whoever prepares the board, at 6 MB in the "symbols" partition):
  python make_es.py -o out/mono_es.bin
  python -m esptool --port COM3 write-flash 0x810000 out/mono_es.bin
Custom test card (video or image; then web page or tools/upload_media.py, see docs/MONOSCOPIO.md):
  python make_es.py --video my.mp4 --loops 2 --no-band -o out/my_es.bin
The video bitrate is computed for the most robust FEC (--rate-fec, default 1/2): the file works with all the FECs.
"""
import argparse
import struct
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parent / "dvbs2"))
import encoder as dvbs2  # noqa: E402
import make_symbols  # noqa: E402

LOOP_UNIT_S = 19.2                         # exactly 480 pictures and 900 AAC frames
ES_OFFSET = 0x600000                       # inside the "symbols" partition
USER_MAX = 0x300000                        # area of the custom video


def parse_pes(ts: bytes, pid: int):
    """[(pts, payload)] of the PES of the given PID."""
    out, cur = [], None
    for i in range(0, len(ts) - 187, 188):
        p = ts[i:i + 188]
        if ((p[1] & 0x1F) << 8 | p[2]) != pid:
            continue
        afc = (p[3] >> 4) & 3
        off = 4 + (1 + p[4] if afc & 2 else 0)
        if not afc & 1:
            continue
        if p[1] & 0x40:
            if cur:
                out.append(cur)
            h = p[off:]
            assert h[:3] == b"\x00\x00\x01"
            hl = h[8]
            q = h[9:14]
            pts = ((q[0] >> 1) & 7) << 30 | q[1] << 22 | (q[2] >> 1) << 15 | q[3] << 7 | q[4] >> 1
            cur = [pts, bytearray(h[9 + hl:])]
        elif cur:
            cur[1] += p[off:]
    if cur:
        out.append(cur)
    return out


# multiplexer del firmware (ts_mux.h, dal 30/11/2026): PAT+PMT ogni 0,25 s, PCR ogni 80 ms, SDT ogni 1 s (TS sotto
# 150 kbit/s: 0,5 s e 100 ms), fino a 8 frame AAC (max 1024 byte) in un PES. Il firmware rifiuta i file oltre il 97%
# del TS; sopra il ~95% il video arriva dopo il suo PTS e i ricevitori dal vivo si fermano fino all'immagine I seguente.
MUX_PSI_S, MUX_PSI_LOW_S, MUX_PCR_S, MUX_PCR_LOW_S = 0.25, 0.5, 0.08, 0.1
MUX_AGROUP, MUX_ABUF = 8, 1024
MUX_LOAD_TARGET = 0.90                     # occupazione a cui si mira (margine per le immagini I e la VBV di x265)
MUX_LOAD_MAX = 0.94                        # oltre: si ricodifica con meno video


def _pes_packets(n: int) -> int:
    return (n + 14 + 183) // 184


def _fixed_pps(ts_bps: float) -> float:
    low = ts_bps < 150000
    return 2 / (MUX_PSI_LOW_S if low else MUX_PSI_S) + 1 / (MUX_PCR_LOW_S if low else MUX_PCR_S) + 1


def mux_need_bps(units, loop_ticks: int, ts_bps: float) -> float:
    """come pdx_mux_need_bps del firmware: bit/s di TS per i PES interi (audio raggruppato) più le tabelle"""
    pk, ga, gn = 0, 0, 0
    for k, _, d in units:
        if k == 0:
            pk += _pes_packets(len(d))
        else:
            if gn and (gn == MUX_AGROUP or ga + len(d) > MUX_ABUF):
                pk += _pes_packets(ga)
                ga = gn = 0
            ga += len(d)
            gn += 1
    if gn:
        pk += _pes_packets(ga)
    return (pk / (loop_ticks / 90000) + _fixed_pps(ts_bps)) * 1504


def video_kbps(ts_bps: float, audio_k: int, fps: int = 25) -> int:
    """bitrate del video perché il monoscopio occupi MUX_LOAD_TARGET del TS nel multiplexer del firmware"""
    frame_b = audio_k * 1000 / 8 * 1024 / 48000 * 1.1          # frame AAC (+10%: varia attorno al nominale)
    g = max(1, min(MUX_AGROUP, int(MUX_ABUF // frame_b)))
    audio_pps = 48000 / 1024 / g * _pes_packets(int(g * frame_b))
    pad_bps = fps * (14 + 92) * 8                                # intestazione PES + mezzo pacchetto di riempimento
    avail = ts_bps * MUX_LOAD_TARGET - (_fixed_pps(ts_bps) + audio_pps) * 1504 - pad_bps
    return int(avail * 184 / 188 / 1000)


def encode(a, bitrate: float, loop_s: float, loop_ticks: int, video_k: int):
    """codifica con ffmpeg e ritorna (unità ordinate, PES video del TS, frame AAC)"""
    with tempfile.TemporaryDirectory() as td:
        tsp = str(Path(td) / "m.ts")
        # audio longer than the loop: 900 consecutive frames are taken (the first arrives after the encoder delay)
        make_symbols.make_ts(SimpleNamespace(callsign=a.callsign, label_freq=a.label_freq, fec=a.fec, fec_label="",
                                             sr=a.sr, image=a.image, video=a.video, no_text=a.no_text,
                                             audio=a.audio, audio_kbps=a.audio_kbps,
                                             no_band=a.no_band, no_sr=True),
                             bitrate, loop_s + 1.0, tsp, keyint=48, loop_s=loop_s, video_k=video_k)
        ts = Path(tsp).read_bytes()
    video = parse_pes(ts, 0x100)
    audio = parse_pes(ts, 0x101)
    base = video[0][0]
    units = [(0, pts - base, bytes(d)) for pts, d in video if 0 <= pts - base < loop_ticks]
    # audio: un'unità per frame AAC (ADTS, 1024 campioni = 1920 tick); 900 frame consecutivi = 19,2 s esatti, ridistribuiti
    # da 0: il tono da 1 kHz fa 19200 periodi interi nel loop, quindi la fase coincide al giro
    frames = []
    for _, d in audio:
        i = 0
        while i + 7 <= len(d):
            assert d[i] == 0xFF and d[i + 1] & 0xF0 == 0xF0, "ADTS sync lost"
            fl = ((d[i + 3] & 3) << 11) | (d[i + 4] << 3) | (d[i + 5] >> 5)
            frames.append(bytes(d[i:i + fl]))
            i += fl
    need = loop_ticks // 1920
    if len(frames) < need:
        raise SystemExit(f"only {len(frames)} AAC frames, {need} are needed")
    units += [(1, k * 1920, frames[k]) for k in range(need)]
    units.sort(key=lambda u: (u[1], u[0]))
    return units, video, frames


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sr", type=int, default=333000)
    ap.add_argument("--rate-fec", default="1/2", help="FEC per il calcolo del bitrate (il più robusto che si userà)")
    ap.add_argument("--callsign", default="ESP32-S3-CAM_PDX", help="prima riga del monoscopio (il monoscopio standard pubblico porta il nome del progetto; il nominativo di chi trasmette arriva dalla SDT)")
    ap.add_argument("--label-freq", default="", help="frequenza scritta nell'immagine (predefinito: nessuna; la frequenza finale arriva dalla SDT e dai modi dal vivo)")
    ap.add_argument("--image", help="immagine fissa (ritagliata/riquadrata a 640x360)")
    ap.add_argument("--video", help="video (ripetuto se più corto, tagliato se più lungo)")
    ap.add_argument("--audio", help="audio al posto del tono da 1 kHz (ripetuto se più corto; per un loop perfetto: 19,2 s)")
    ap.add_argument("--audio-kbps", type=int, default=32, help="bitrate AAC mono (32..64; il video si riduce di conseguenza)")
    ap.add_argument("--loops", type=int, default=1, help="durata del loop in multipli di 19,2 s (1..5)")
    ap.add_argument("--no-text", action="store_true", help="senza le scritte QRZ / frequenza / modulazione")
    ap.add_argument("--no-band", action="store_true", help="senza la fascia con scanner e contatore in basso")
    ap.add_argument("-o", "--output", default="out/mono_es.bin")
    a = ap.parse_args()
    if not 1 <= a.loops <= 5:
        raise SystemExit("--loops 1..5")
    LOOP_S = LOOP_UNIT_S * a.loops
    LOOP_TICKS = int(round(LOOP_S * 90000))
    a.fec = a.rate_fec
    e = dvbs2.Encoder(a.rate_fec, "normal", True)
    bitrate = e.ts_bitrate(a.sr)
    video_k = video_kbps(bitrate, a.audio_kbps)
    for attempt in range(4):
        units, video, frames = encode(a, bitrate, LOOP_S, LOOP_TICKS, video_k)
        need = mux_need_bps(units, LOOP_TICKS, bitrate)
        print(f"occupazione del TS nel firmware: {need / 1000:.0f} kbit/s su {bitrate / 1000:.0f} "
              f"({need / bitrate * 100:.0f}%, video {video_k} kbit/s)")
        if need <= bitrate * MUX_LOAD_MAX:
            break
        if attempt == 3 or video_k <= 20:
            raise SystemExit(f"il monoscopio non sta nel TS ({need / bitrate * 100:.0f}%): ridurre l'audio o alzare lo SR")
        video_k = max(20, int(video_k * (1 - (need - bitrate * MUX_LOAD_TARGET) / (video_k * 1000))) - 2)
        print(f"troppo pesante: ricodifico con il video a {video_k} kbit/s")
    nv = sum(1 for u in units if u[0] == 0)
    print(f"video: {nv} pictures ({len(video)} in the TS), audio: {sum(1 for u in units if u[0] == 1)} AAC frames "
          f"(of {len(frames)} available); loop {LOOP_S} s = {LOOP_TICKS} ticks")
    if nv != int(LOOP_S * 25):
        print("WARNING: number of pictures different from 25 fps x loop duration")
    table, data = b"", b""
    hdr_len = 64
    data_off = hdr_len + 16 * len(units)
    for k, pts, d in units:
        table += struct.pack("<B3xIII", k, pts, len(data), len(d))
        data += d
    src = Path(a.video or a.image).stem if (a.video or a.image) else a.callsign
    label = f"{src}".encode("ascii", "replace")[:35]                 # without SR: the test card is valid for every SR
    hdr = struct.pack("<8sIIIII36s", b"PDXES001", len(units), LOOP_TICKS, 0x24, 0x0F, data_off, label)
    assert len(hdr) == 64
    Path(a.output).parent.mkdir(parents=True, exist_ok=True)
    if (a.video or a.image) and len(hdr + table + data) > USER_MAX:
        raise SystemExit(f"file of {len(hdr + table + data)} bytes: beyond the {USER_MAX} of the custom area (reduce --loops)")
    Path(a.output).write_bytes(hdr + table + data)
    print(f"{a.output}: {len(units)} units, {len(hdr + table + data)} bytes (TS {bitrate:.0f} bit/s, "
          f"content {len(data) * 8 / LOOP_S / 1000:.0f} kbit/s)")


if __name__ == "__main__":
    main()

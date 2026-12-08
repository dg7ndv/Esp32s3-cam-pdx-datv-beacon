"""PDX Beacon Studio - test of the remote control without a board (python test_tele_core.py).

For some channels it creates WAV, MP4 slide, MP4 video with audio (pink noise) and .bin test cards (1 kHz tone, audio of
the source, image + audio file) and has the beacon recognizer read them. It also checks the loop wrap and that a
test card without tones gives no false alarms.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import studio_core as core  # noqa: E402
import tele_core as tc  # noqa: E402
import subtone as st  # noqa: E402

fails = 0


def check(name, cond, extra=""):
    global fails
    fails += not cond
    print(f"{'ok ' if cond else 'ERR'} {name} {extra}")


def verified(name, path, ch):
    v = tc.verify_file(path, ch)
    check(name, v.ok, f"| {v.summary()}")
    return v


with tempfile.TemporaryDirectory() as td:
    td = Path(td)
    ff = core.ffmpeg()
    video = td / "noise_video.mp4"           # video with "full" audio even below 280 Hz (strong pink noise)
    core._run([ff, "-y", "-v", "error", "-f", "lavfi", "-i", "testsrc2=size=640x360:rate=25:duration=24",
               "-f", "lavfi", "-i", "anoisesrc=color=pink:amplitude=0.35:duration=24", "-c:v", "libx264",
               "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "128k", "-shortest", str(video)])
    image = td / "img.png"
    core._run([ff, "-y", "-v", "error", "-f", "lavfi", "-i", "smptehdbars=size=1280x720", "-frames:v", "1", str(image)])
    music = td / "music.wav"
    st.write_wav(music, 0.3 * np.sin(2 * np.pi * 220 * np.arange(10 * st.FS) / st.FS)
                 + 0.2 * np.random.default_rng(1).standard_normal(10 * st.FS).clip(-3, 3) / 3)

    # frequencies for the loop: small shift
    worst = max(abs(a - b) for ch in range(tc.N_CH) for a, b in zip(tc.loop_freqs(ch, 19.2), st.channel_tones(ch)))
    check("spostamento delle frequenze per il loop 19,2 s", worst < 0.03, f"| max {worst:.3f} Hz")

    for ch in (0, 10, 20):
        n = tc.ch_name(ch)
        w = tc.make_wav(ch, td / f"{n}.wav", 20)
        verified(f"{n} WAV 20 s", w, ch)
        x, _ = st.read_wav(w)
        jump = abs(x[0] - x[-1])
        check(f"{n} WAV giro del loop continuo", jump < 0.01, f"| salto {jump:.4f}")
        verified(f"{n} cartello MP4", tc.make_card_mp4(ch, td / f"{n}_card.mp4", 20, callsign="IZ7PDX"), ch)
        verified(f"{n} video MP4 (rumore rosa)", tc.make_video_mp4(video, ch, td / f"{n}_video.mp4"), ch)

    for name, o in (
        ("bin, tono 1 kHz + CH00", core.BinOptions(None, td / "b1.bin", tele_ch=0)),
        ("bin, audio sorgente + CH05, da 3 s", core.BinOptions(video, td / "b2.bin", start=3, audio="source", tele_ch=5)),
        ("bin, immagine + file audio + CH20, 2 loop", core.BinOptions(image, td / "b3.bin", audio="file",
                                                                      audio_file=music, loops=2, tele_ch=20)),
        ("bin, 125 kS 2/3, -30 dBFS + CH14", core.BinOptions(None, td / "b4.bin", sr=125000, fec="2/3", tele_ch=14, tele_level=-30)),
    ):
        core.build_bin(o, log=lambda s: None)
        v = verified(name, o.out, o.tele_ch)
        check(f"  durata ({name})", abs(v.seconds - core.LOOP_UNIT_S * o.loops) < 0.3, f"| {v.seconds:.1f} s")

    # .bin loop wrap: the beacon repeats the file, the window straddling it must still recognize the channel
    with tempfile.TemporaryDirectory() as t2:
        mp4 = core.bin_to_mp4(td / "b1.bin", Path(t2) / "v.mp4")
        x = tc.load_audio(mp4)
    xx = np.concatenate([x, x])
    v = tc.verify_audio(xx[len(x) - int(0.95 * st.FS):len(x) + int(0.95 * st.FS)], td / "giro", 0)
    check("bin: finestra a cavallo del giro del loop", v.ok, f"| {v.summary()}")

    # no false alarms
    o = core.BinOptions(video, td / "plain.bin", audio="source")
    core.build_bin(o, log=lambda s: None)
    v = tc.verify_file(o.out)
    check("bin senza toni: nessun canale", v.main_channel is None, f"| {v.summary()}")
    v = tc.verify_file(video)
    check("video sorgente senza toni: nessun canale", v.main_channel is None, f"| {v.summary()}")

    # 21 channels for the Pd4Pdx: H.264 Baseline + AAC .ts, below the limit of the narrowest channel, also in a loop
    items = tc.make_pd4pdx_set(td / "pd4", "IZ7PDX", channels=[0, 10, 20])
    for it in items:
        check(f"Pd4Pdx {tc.ch_name(it.ch)}: riconosciuto, loop ok, <= {tc.PD4PDX_MAX_KBPS} kb/s", it.ok,
              f"| {it.kbps:.0f} kb/s, {it.single.summary()}")
    info = core.probe(items[0].path)
    check("Pd4Pdx: durata 16 s", abs(info.duration - tc.PD4PDX_SECONDS) < 0.2, f"| {info.duration:.2f} s")
    hdr = subprocess.run([core.ffmpeg(), "-hide_banner", "-i", str(items[0].path)], capture_output=True,
                         text=True).stderr
    check("Pd4Pdx: H.264 Baseline + AAC, 640x360, 12,5 fps",
          "Baseline" in hdr and "aac" in hdr and "640x360" in hdr and "12.50 fps" in hdr)
    check("Pd4Pdx: nome del file con canale e toni", items[1].path.name == "PDX_TELE_CH10_127.3+162.2Hz.ts" or
          items[1].path.name.startswith("PDX_TELE_CH10_"), f"| {items[1].path.name}")

    for bad in ((21, -24.0), (0, -6.0)):
        try:
            tc.make_wav(bad[0], td / "x.wav", 5, bad[1])
            check(f"rifiuto {bad}", False)
        except ValueError:
            check(f"rifiuto {bad}", True)

print(f"\n{'TUTTO OK' if not fails else f'{fails} ERRORI'}")
sys.exit(1 if fails else 0)

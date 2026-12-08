"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - 320x240 YUYV image "PDXIMG01" for the PiP and for the custom fixed test card.

Format (little endian): 64-byte header  magic[8] "PDXIMG01", width u16, height u16, format u32 (1 = YUYV),
data bytes u32, CRC-32 of the data u32, label[36], 4 reserved bytes; then 320x240x2 bytes YUYV (Y0 U Y1 V).

STANDARD PiP background (coloured bars; protected, written only by whoever prepares the board):
  python make_bg.py -o out/bg_std.bin
  python -m esptool --port COM3 write-flash 0xC10000 out/bg_std.bin
CUSTOM image (then web page or tools/upload_media.py IMAGE):
  python make_bg.py --image photo.jpg -o out/my_img.bin
The image is cropped at the centre to 4:3 (as the web page does).
"""
import argparse
import struct
import subprocess
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from make_symbols import find_ffmpeg  # noqa: E402

W, H = 320, 240


def build(image: str | None, label: str) -> bytes:
    if image:
        vin = ["-i", image]
        # since v1.2.0 the central 16:9 strip is transmitted (320x180, rows 30..209): the image goes there, black above and below
        vf = f"scale={W}:180:force_original_aspect_ratio=increase,crop={W}:180,pad={W}:{H}:0:30:black,setsar=1"
    else:
        vin = ["-f", "lavfi", "-i", f"smptebars=size={W}x{H}:rate=1"]
        vf = "null"
    raw = subprocess.run([find_ffmpeg(), "-hide_banner", "-loglevel", "error", *vin, "-frames:v", "1", "-vf", vf,
                          "-pix_fmt", "yuyv422", "-f", "rawvideo", "-"], check=True, capture_output=True).stdout
    if len(raw) != W * H * 2:
        raise SystemExit(f"ffmpeg produced {len(raw)} bytes instead of {W * H * 2}")
    lab = label.encode("ascii", "replace")[:35]
    hdr = struct.pack("<8sHHIII36s4x", b"PDXIMG01", W, H, 1, len(raw), zlib.crc32(raw), lab)
    assert len(hdr) == 64
    return hdr + raw


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--image", help="custom image (otherwise standard coloured bars)")
    ap.add_argument("--label", help="name shown in the web page")
    ap.add_argument("-o", "--output", default="out/bg_std.bin")
    a = ap.parse_args()
    data = build(a.image, a.label or (Path(a.image).stem if a.image else "standard bars"))
    Path(a.output).parent.mkdir(parents=True, exist_ok=True)
    Path(a.output).write_bytes(data)
    print(f"{a.output}: {len(data)} byte, 320x240 YUYV")


if __name__ == "__main__":
    main()

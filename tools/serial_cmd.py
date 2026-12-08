"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - sends commands without TX to the firmware and prints the replies (maximum wait per command in seconds).

Usage: python serial_cmd.py COM3 60 "CAMBENCH 320 240 100 300 12" ["other command" ...]
For the commands that transmit use tx_ctl.py.
"""
import sys
import time

import serial


def main():
    port, wait = sys.argv[1], float(sys.argv[2])
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = port, 115200, 0.2
    p.dtr = False
    p.rts = False
    p.open()
    time.sleep(0.2)
    p.reset_input_buffer()
    for cmd in sys.argv[3:]:
        if cmd.split()[0].upper() in ("CW", "TONE", "QPSK", "PLAY", "ESPLAY", "BEACON"):
            raise SystemExit("command that transmits: use tx_ctl.py")
        print(">", cmd, flush=True)
        p.write((cmd + "\n").encode())
        buf, t_end = b"", time.time() + wait
        while time.time() < t_end:
            buf += p.read(512)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").strip()
                if text:
                    print(time.strftime("%H:%M:%S"), text, flush=True)
                if text.startswith(("OK ", "ERR")) and not text.startswith("OK symbols"):
                    t_end = min(t_end, time.time() + 0.5)        # another half second for the detail lines
    p.close()


if __name__ == "__main__":
    main()

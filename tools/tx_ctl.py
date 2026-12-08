"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - sending of a TX command to the firmware on the TTL port.

Usage: python tx_ctl.py COM3 "CW 2400.000 200 300" [stop_file] [max_seconds]
Opens the port without resetting the board, sends the command and prints the replies up to "TX OFF".
If stop_file exists during the TX it sends a character, which stops the transmission.
"""
import os
import sys
import time

import serial


def main():
    sys.stdout.reconfigure(errors="replace")   # the restart of the board sends non-printable characters
    port, cmd = sys.argv[1], sys.argv[2]
    stop_file = sys.argv[3] if len(sys.argv) > 3 else None
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = port, 115200, 0.2
    p.dtr = False  # DTR and RTS idle: no reset and no download mode
    p.rts = False
    p.open()
    time.sleep(0.2)
    p.reset_input_buffer()
    p.write((cmd + "\n").encode())
    is_tx = cmd.split()[0].upper() in ("CW", "TONE", "QPSK", "PLAY", "ESPLAY", "BEACON")
    max_s = float(sys.argv[4]) if len(sys.argv) > 4 else (330 if is_tx else 2)   # maximum duration of the listening
    buf, t_end, stopped = b"", time.time() + max_s, False
    while time.time() < t_end:
        buf += p.read(256)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("utf-8", "replace").strip()
            if text:
                print(time.strftime("%H:%M:%S"), text, flush=True)
            if text.startswith(("TX OFF", "ERR", "BEACON stopped")):
                p.close()
                return
        if stop_file and not stopped and os.path.exists(stop_file):
            p.write(b"x")
            stopped = True
            print(time.strftime("%H:%M:%S"), "stop requested", flush=True)
    p.close()
    if is_tx:
        print("timeout without TX OFF", flush=True)


if __name__ == "__main__":
    main()

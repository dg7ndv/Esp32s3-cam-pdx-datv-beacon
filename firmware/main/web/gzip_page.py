"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - compresses the web page for the firmware (build): maximum gzip,
fixed date, so the same index.html always gives the same file. Usage: python gzip_page.py index.html index.html.gz"""
import gzip
import sys

data = open(sys.argv[1], "rb").read()
open(sys.argv[2], "wb").write(gzip.compress(data, compresslevel=9, mtime=0))

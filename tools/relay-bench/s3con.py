#!/usr/bin/env python3
# s3con.py TIMEOUT "cmd" ["cmd" ...] : run commands on a bench console,
# printing output until the prompt returns (or TIMEOUT seconds per command).
import os, serial, sys, time
PORT = os.environ.get("PORT") or "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_E0:72:A1:F3:D5:40-if00"
s = serial.Serial()
s.port = PORT; s.baudrate = 115200; s.timeout = 0.2
s.dtr = False; s.rts = False   # don't reset the S3 on open
s.open()
tmo = float(sys.argv[1])
time.sleep(0.3); s.read(65536)
for cmd in sys.argv[2:]:
    print("$", cmd, flush=True)
    s.write((cmd + "\n").encode())
    end = time.time() + tmo; buf = b""
    while time.time() < end:
        b = s.read(4096)
        if b:
            buf += b
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                print(time.strftime("%H:%M:%S"), line.decode(errors="replace").rstrip(), flush=True)
            if buf.endswith(b"> "):
                break
    else:
        print("(timeout)", flush=True)

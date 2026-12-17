#!/usr/bin/env python3
# bench.py STEP ... : drives both boards. A step is "s:CMD" (S3), "c:CMD" (C5),
# "w:SECONDS", or "poll:SECONDS:EVERY" (stat on both, until the time is up).
# Opening a port resets the board, so one run keeps both open.
# Ports: S3PORT and C5PORT in the environment, /dev/serial/by-id paths.
import os, sys, time
import serial

T0 = time.time()


def say(who, text):
    print(f"{time.strftime('%H:%M:%S')} {who} {text}", flush=True)


def opened(path):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = path, 115200, 0.05
    s.dtr = s.rts = False
    s.open()
    return s


ports = {"s": opened(os.environ["S3PORT"])}
if os.environ.get("C5PORT"):  # leave it unset to run without the C5's console
    ports["c"] = opened(os.environ["C5PORT"])
left = {"s": b"", "c": b""}
booting = True


def pump(who):
    """Print whole lines; true if what is left is the prompt."""
    left[who] += ports[who].read(65536)
    while b"\n" in left[who]:
        line, left[who] = left[who].split(b"\n", 1)
        line = line.decode(errors="replace").strip()
        if line.startswith("> "):
            line = line[2:]
        if line and not booting:
            say(who, line)
    return left[who].endswith(b"> ")


def wait(seconds):
    end = time.time() + seconds
    while time.time() < end:
        for who in ports:
            pump(who)


def run(who, cmd, timeout=90):
    pump(who)
    left[who] = b""
    say(who, "$ " + cmd)
    ports[who].write((cmd + "\n").encode())
    end = time.time() + timeout
    while time.time() < end:
        if pump(who):
            return
    say(who, "(no prompt)")


wait(2.5)
booting = False
for step in sys.argv[1:]:
    kind, _, arg = step.partition(":")
    if kind in ports:
        run(kind, arg)
    elif kind == "w":
        wait(float(arg))
    elif kind == "poll":
        total, every = map(float, arg.split(":"))
        end = time.time() + total
        while time.time() < end:
            wait(min(every, max(0, end - time.time())))
            for who in ports:
                run(who, "stat")

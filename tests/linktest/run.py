#!/usr/bin/env python3
"""Run the ESP-NOW link test's parsing, packet and loss-counting code on the host.

Requires Python 3 and a C compiler; no ESP-IDF installation or hardware needed.
Run from any directory with: python3 tests/linktest/run.py

The fixtures are four frames of 5.1 AC-3 from FFmpeg's encoder at 384 and
640 kbps, and the 384 kbps file again as FFmpeg's spdif muxer wraps it.
"""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SRC = ROOT / "main/linktest"

# None of these has an ESP-IDF dependency, so they are compiled as they are.
with tempfile.TemporaryDirectory(prefix="linktest-tests-") as temporary:
    build = Path(temporary)
    command = shlex.split(os.environ.get("CC", "cc")) + [
        "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", "-O1",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-I", str(SRC),
        str(HERE / "test.c"), str(SRC / "iec61937.c"),
        str(SRC / "ac3_frame.c"), str(SRC / "linktest_proto.c"),
        str(SRC / "linktest_rx.c"),
        str(SRC / "linktest_fec.c"), str(SRC / "linktest_clock.c"),
        "-o", str(build / "test"),
    ]
    print("Link test host tests", flush=True)
    subprocess.run(command, check=True)
    subprocess.run([str(build / "test"), str(HERE)], check=True)

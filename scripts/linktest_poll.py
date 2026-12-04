#!/usr/bin/env python3
"""Poll the ESP-NOW link test's boards and log their counts.

    scripts/linktest_poll.py --sender 192.168.1.50 \\
        --set copies=2 --set spacing_ms=5 --set rate=24 \\
        --minutes 60 --out run1.csv 192.168.1.51 192.168.1.52

Each listener is asked for /api/linktest every --interval seconds, lightly,
so the probe does not disturb what it measures. --set posts settings to the
sender first, which starts a new run and zeroes every listener's counts.
With no --sender, the listeners are only watched: use that when the sender
is off Wi-Fi and driven from its UART console.

Needs only Python 3. Stop it early with Ctrl-C; the verdict is still printed.
See docs/features/link-test.md.
"""

import argparse
import csv
import json
import sys
import time
import urllib.error
import urllib.request

TIMEOUT_S = 4
DECODE_LIMIT_PCT = 50.0

FIELDS = [
    "time", "host", "stream_id", "format", "rate", "copies", "spacing_ms",
    "frame_len", "run_s", "packets", "frames_first", "frames_recovered",
    "frames_lost", "frames_partial", "burst_max", "burst_hist",
    "done_by_copy", "dup_packets", "late_packets", "rssi_min", "rssi_avg",
    "rssi_max", "jitter_radio_max_us", "jitter_radio_hist",
    "jitter_callback_max_us", "jitter_callback_hist", "callback_lag_min_us",
    "callback_lag_max_us", "ac3_crc_fail", "pattern_fail", "decode_frames",
    "decode_load_pct", "decode_max_us", "decode_dropped", "decode_errors",
]


def request(host, body=None):
    url = f"http://{host}/api/linktest"
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data)
    if data is not None:
        req.add_header("Content-Type", "application/json")
    with urllib.request.urlopen(req, timeout=TIMEOUT_S) as reply:
        return json.load(reply)


def row_for(host, status):
    lis = status.get("listener", {})
    if not lis.get("receiving"):
        return None
    decode = lis.get("decode", {})
    row = {key: lis.get(key, "") for key in FIELDS}
    row.update({
        "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "host": host,
        "burst_hist": " ".join(map(str, lis.get("burst_hist", []))),
        "done_by_copy": " ".join(map(str, lis.get("done_by_copy", []))),
        "jitter_radio_max_us": lis.get("jitter_radio", {}).get("max_us", ""),
        "jitter_radio_hist":
            " ".join(map(str, lis.get("jitter_radio", {}).get("hist", []))),
        "jitter_callback_max_us":
            lis.get("jitter_callback", {}).get("max_us", ""),
        "jitter_callback_hist":
            " ".join(map(str, lis.get("jitter_callback", {}).get("hist", []))),
        "decode_frames": decode.get("frames", ""),
        "decode_load_pct": round(decode.get("load_pct", 0.0), 2),
        "decode_max_us": decode.get("max_us", ""),
        "decode_dropped": decode.get("dropped", ""),
        "decode_errors": decode.get("errors", ""),
    })
    return row


def summary(host, row):
    done = row["frames_first"] + row["frames_recovered"]
    return (f"{host:>15}  {row['run_s']:7.0f} s  ok {done:7d}  "
            f"repeat {row['frames_recovered']:5d}  lost {row['frames_lost']:4d}"
            f"  burst {row['burst_max']:3d}  rssi {row['rssi_avg']:5.1f}  "
            f"jitter {row['jitter_radio_max_us'] / 1000:5.1f} ms  "
            f"decode {row['decode_load_pct']:4.1f} %")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("listeners", nargs="+", help="listener addresses")
    parser.add_argument("--sender", help="sender's address, if it is on Wi-Fi")
    parser.add_argument("--set", action="append", default=[],
                        metavar="KEY=VALUE", help="setting to post to the "
                        "sender before the run (repeatable)")
    parser.add_argument("--interval", type=float, default=5.0,
                        help="seconds between polls (default 5)")
    parser.add_argument("--minutes", type=float, default=60.0,
                        help="length of the run (default 60)")
    parser.add_argument("--out", help="CSV file to append every poll to")
    args = parser.parse_args()

    if args.set:
        if not args.sender:
            parser.error("--set needs --sender")
        settings = {}
        for item in args.set:
            key, _, value = item.partition("=")
            settings[key] = int(value)
        status = request(args.sender, settings)
        sender = status["sender"]
        print(f"sender {args.sender}: run {sender['stream_id']}, "
              f"{sender['copies']} copies {sender['spacing_ms']} ms apart at "
              f"{sender['rate']} Mbps ({sender['rate_result']}), "
              f"channel {status['channel']}")

    out = None
    writer = None
    if args.out:
        out = open(args.out, "a", newline="")
        writer = csv.DictWriter(out, fieldnames=FIELDS)
        if out.tell() == 0:
            writer.writeheader()

    last = {}
    unreachable = {host: 0 for host in args.listeners}
    end = time.monotonic() + args.minutes * 60
    try:
        while time.monotonic() < end:
            for host in args.listeners:
                try:
                    row = row_for(host, request(host))
                except (OSError, ValueError, urllib.error.URLError) as err:
                    unreachable[host] += 1
                    print(f"{host:>15}  no answer: {err}")
                    continue
                if row is None:
                    print(f"{host:>15}  not receiving")
                    continue
                last[host] = row
                print(summary(host, row))
                if writer:
                    writer.writerow(row)
            if out:
                out.flush()
            print()
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print("stopped")

    if args.sender:
        try:
            sender = request(args.sender)["sender"]
            print(f"sender: {sender['ac3_ok']} AC-3 frames from USB "
                  f"({sender['ac3_kbps']} kbps), {sender['ac3_crc_fail']} "
                  f"failed their checksum, {sender['packets_sent']} packets "
                  f"sent, {sender['send_no_mem']} retried, "
                  f"{sender['send_gave_up']} + {sender['send_err']} not "
                  f"sent, {sender['overflow']} frames dropped, copies up "
                  f"to {sender['late_max_us'] / 1000:.1f} ms late")
        except (OSError, ValueError, KeyError) as err:
            print(f"sender {args.sender}: no answer: {err}")

    failed = False
    for host in args.listeners:
        row = last.get(host)
        if row is None:
            print(f"FAIL {host}: never received")
            failed = True
            continue
        problems = []
        if row["frames_lost"]:
            problems.append(f"{row['frames_lost']} frames lost")
        if row["ac3_crc_fail"] or row["pattern_fail"]:
            problems.append("corrupt frames")
        if row["decode_load_pct"] >= DECODE_LIMIT_PCT:
            problems.append(f"decode {row['decode_load_pct']} % of a core")
        if row["decode_dropped"] or row["decode_errors"]:
            problems.append("decoder fell behind or refused frames")
        note = (f" ({unreachable[host]} polls unanswered)"
                if unreachable[host] else "")
        if problems:
            failed = True
            print(f"FAIL {host}: {', '.join(problems)}{note}")
        else:
            print(f"PASS {host}: {row['run_s']:.0f} s, nothing lost, "
                  f"{row['frames_recovered']} frames needed a repeat{note}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

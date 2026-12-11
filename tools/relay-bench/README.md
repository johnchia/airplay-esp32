# Relay bench tools

Bench programs for the relay link: an ESP32-S3 (main module) wired to an
ESP32-C5 (radio module) over a UART, with the S3 holding the C5's EN and boot
strap. They were written for Part 1 of the relay bench test, which checks that
the S3 can reflash the C5 over the link. The audio firmware itself is the main
project built with `config/sdkconfig.defaults.relaymain` and
`config/sdkconfig.defaults.relayradio`.

| Path | What it is |
|---|---|
| `s3flash/` | S3 program: resets the C5 and reflashes it over the link, from a USB console |
| `c5app/` | C5 program: reports its version on the link once a second |
| `mkslot.py` | Wraps one C5 app image for the S3's `c5a`/`c5b` slot (`C5IM`) |
| `mkslot2.py` | Builds a multi-region image (`C5MR`); also the format `POST /api/relay/flash` takes |
| `s3con.py` | Runs commands on the `s3flash` console without resetting the S3 |

## Wiring

| Signal | S3 pin | C5 pin |
|---|---|---|
| S3 TX to C5 RX | GPIO 40 | GPIO 12 |
| C5 TX to S3 RX | GPIO 41 | GPIO 11 |
| C5 reset | GPIO 2 | EN |
| C5 boot strap | GPIO 48 | GPIO 28 |

The pins are the `#define`s at the top of `s3flash/main/s3flash.c`.

## Build

Use ESP-IDF 6.1 (`. ~/esp/esp-idf-v6.1/export.sh`).

The C5 program, as versions A and B. `pad.bin` only makes the image the size
of the real firmware, and is not tracked:

```bash
cd c5app
head -c 1724048 /dev/urandom > main/pad.bin
for v in A B; do
  idf.py -B build-$v -DSDKCONFIG=build-$v/sdkconfig \
    -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.$v" build
done
```

The S3 program. `s3flash/main/c5_boot.bin` and `c5_pt.bin` are the C5's
bootloader and partition table from a `c5app` build
(`build-A/bootloader/bootloader.bin`,
`build-A/partition_table/partition-table.bin`); they are embedded so that
`flash ... base` can write them too. Replace them if `c5app`'s partition table
or the IDF version changes.

```bash
cd s3flash
idf.py -p /dev/serial/by-id/<the S3's port> flash
```

## Load the slots

The S3 keeps two images in its own flash: `c5a` at 0x400000 and `c5b` at
0x800000, 4 MB each.

```bash
./mkslot.py c5app/build-A/relay_c5.bin A.slot.bin
./mkslot.py c5app/build-B/relay_c5.bin B.slot.bin
esptool.py -p /dev/serial/by-id/<the S3's port> write_flash \
  0x400000 A.slot.bin 0x800000 B.slot.bin
```

A multi-region image, for example the bootloader, partition table and app:

```bash
./mkslot2.py out.slot.bin VERSION 0x2000:bootloader.bin \
  0x8000:partition-table.bin 0x10000:app.bin
```

Write that to a slot for `flashm`, or post it to the relay firmware on the S3:

```bash
wget -O - --post-file=out.slot.bin \
  --header="Content-Type: application/octet-stream" \
  "http://<S3 address>/api/relay/flash?baud=2000000"
```

## Console commands

On the S3's USB console (115200 baud):

| Command | What it does |
|---|---|
| `reset` | Pulses the C5's EN, then shows the link for 3 s |
| `dl` | Holds the boot strap low, pulses EN, and checks that the ROM waits for a download |
| `mon S` | Shows the link for S seconds |
| `slots` | Lists the images held in the slots |
| `flash A\|B [rom\|stub] [baud] [z] [halt=P] [base]` | Writes a slot's app to the C5. `z` sends it compressed; `halt=P` stops at P percent, to test recovery; `base` also writes the bootloader and partition table |
| `flashm A\|B [baud]` | Writes a multi-region (`C5MR`) image from a slot |
| `cycle N [rom\|stub] [baud] [z]` | Writes A and B in turn N times and reports the pass count and times |

`s3con.py TIMEOUT "cmd" ...` runs commands from a script. Set `PORT` at the top
of it to the S3's `/dev/serial/by-id` path. It needs pyserial.

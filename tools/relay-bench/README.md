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
| `s3con.py` | Runs commands on the `s3flash` console |
| `i2sslave/` | Part 3: one C5 as an I2S slave in both directions, with an S3 on both ends of it |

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

`s3con.py TIMEOUT "cmd" ...` runs commands from a script. Give the S3's
`/dev/serial/by-id` path as `PORT` in the environment. It needs pyserial.

## `i2sslave`: the C5 as an I2S slave

For a board whose one C5 receives an S/PDIF receiver's I2S and feeds the amp on
the same clocks. The S3's port 0 stands in for the receiver (clock master) and
its port 1 for the amp (slave). Port 0 sends a sample counter, the C5 sends back
what it receives 2,688 samples (56 ms) later, and both boards check every
sample. The right slot is the left one XOR a constant, so a stream that is off
by a bit does not pass.

| Signal | S3 pin | In the wire | C5 pin |
|---|---|---|---|
| Port 0 WS | GPIO 14 | 330 Ω | GPIO 2 |
| Port 0 BCLK | GPIO 13 | 330 Ω | GPIO 3 |
| Port 0 data out | GPIO 12 | 22 Ω | GPIO 0 |
| Port 1 data in | GPIO 11 | 22 Ω | GPIO 1 |
| Port 1 WS | GPIO 9 | 22 Ω | GPIO 2, at the C5's end of the 330 Ω |
| Port 1 BCLK | GPIO 10 | 22 Ω | GPIO 3, at the C5's end of the 330 Ω |
| Reset | GPIO 8 | | RST |
| Request: C5 to be clock master | GPIO 17 | | GPIO 6 |
| Answer: C5 is clock master | GPIO 18 | | GPIO 10 |

One project builds both programs. It uses the main firmware's partition table,
so a board's stored settings survive:

```bash
cd i2sslave
for t in esp32s3 esp32c5; do
  idf.py -B build-$t -DSDKCONFIG=build-$t/sdkconfig -DIDF_TARGET=$t build
done
idf.py -B build-esp32s3 -DSDKCONFIG=build-esp32s3/sdkconfig \
  -p /dev/serial/by-id/<the S3's port> flash   # and the same for the C5
```

`bench.py` drives both consoles, for example an hour with the radio sending.
Opening a port resets the board, so one run has to hold all its steps:

```bash
export S3PORT=/dev/serial/by-id/... C5PORT=/dev/serial/by-id/...
./bench.py "s:drive 48000" "c:radio 1" w:3 s:clear c:clear poll:3600:300
```

| S3 command | What it does |
|---|---|
| `drive [rate]`, `stop`, `release` | Port 0 runs; stops its clocks with the pins still driven; lets the pins go |
| `hand N` | Hands the clocks to the C5 and back N times |
| `lost N [off_ms] [rate]` | Stops the clocks and starts them again, at `rate` every other time |
| `fight S` | Both boards drive the clocks for S seconds |
| `rst N [hold_ms]` | Resets the C5 and waits for its program |
| `req 0\|1` | Sets the request line, to check the wire |

| C5 command | What it does |
|---|---|
| `slave`, `rx` | Both directions, or receive only |
| `radio 0\|1\|CHANNEL` | Sends the received audio as the relay does: 512 pairs a frame, 2 + 2 shards, 24 Mbps, channel 165. The gain in the packets is 0, so a listener plays silence |
| `delay N`, `div N` | The delay in samples; the slave's internal clock as a multiple of BCLK |
| `rate R` | The rate it uses as clock master |
| `pins` | Edges and level on each header pin, to check the wiring |

Both have `stat`, `events` and `clear`.

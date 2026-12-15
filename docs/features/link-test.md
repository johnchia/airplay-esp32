# ESP-NOW link test (test firmware)

Test firmware, not a feature. It measures whether ESP-NOW broadcast can carry audio from
one ESP32 to several others: how many frames are lost, how the losses bunch together, the
arrival jitter, the signal strength, and how much of a core an AC-3 decode takes. Nothing
is played.

One board, the **sender**, takes a real AC-3 stream from a computer over USB and relays
each frame as ESP-NOW packets. Up to six **listeners** put the frames back together, check
them, decode them and count.

!!! warning "USB audio is not played in a link-test build"

    The host sends a compressed stream in passthrough. Played as PCM it is full-scale
    noise, so a build with `CONFIG_LINK_TEST` never sends USB audio to the amplifier.
    AirPlay still plays as usual.

## Building

Layer `config/sdkconfig.defaults.linktest` last on any board's defaults:

```bash
# A listener: any Wi-Fi board
idf.py -B build-lt -DSDKCONFIG=build-lt/sdkconfig \
  -DSDKCONFIG_DEFAULTS="config/sdkconfig.defaults;config/sdkconfig.defaults.<board>;config/sdkconfig.defaults.linktest" build

# The sender: a board that can be a USB speaker
idf.py -B build-lt-uac -DSDKCONFIG=build-lt-uac/sdkconfig \
  -DSDKCONFIG_DEFAULTS="config/sdkconfig.defaults;config/sdkconfig.defaults.<board>;config/sdkconfig.defaults.uac;config/sdkconfig.defaults.linktest" build
```

Every board built this way listens. A board becomes the sender when its USB host sends
AC-3, or when it is told to start a pattern run. It needs ESP-IDF 5.4 or later for
ESP-NOW v2.0, whose packets hold more than a kilobyte.

ESP-NOW rides on the Wi-Fi driver, so a board running on Ethernet has no test.

## Sending AC-3 from a computer

The host must be bit-exact: 48 kHz, 16-bit stereo, volume at 100 %, no mixer or resampler
in the path. On Linux:

```bash
ffmpeg -re -stream_loop -1 -i test.ac3 -c:a copy -f spdif - \
  | aplay -D hw:<card> -f S16_LE -c 2 -r 48000
```

`aplay -l` lists the cards; the board shows up under its AirPlay name. The sender checks
both checksums of every frame, so a host that alters the samples shows at once as
`ac3_crc_fail` with `ac3_ok` staying at zero.

## Watching a run

Each board answers `GET /api/linktest` with its counts. `scripts/linktest_poll.py` asks
every listener every few seconds, logs to CSV and prints a verdict:

```bash
scripts/linktest_poll.py --sender 192.168.1.50 \
  --set copies=2 --set spacing_ms=5 --set rate=24 \
  --minutes 60 --out run1.csv 192.168.1.51 192.168.1.52
```

A run passes when no listener lost a frame and the decode stayed under 50 % of a core.

The boards stay on the home Wi-Fi while they are polled, so these runs are on the
router's 2.4 GHz channel. That the polling works at all is a result too: it is the same
coexistence a speaker needs if it stays on Wi-Fi while it plays.

## Settings

`POST /api/linktest` with a JSON object of any of these. Every change starts a new run:
the sender picks a new stream id and every listener starts its counts again.

| Key | Values | Meaning |
|---|---|---|
| `copies` | 1–4 | Times each frame is sent |
| `spacing_ms` | 0–30 | Gap between those copies |
| `rate` | 1, 6, 9, 12, 18, 24, 36, 48, 54 | PHY rate in Mbps. `rate_result` in the status says whether the radio accepted it |
| `decode` | 0, 1 | Decode received AC-3 to measure the load (listener) |
| `channel` | 1–13, 36–177 | Radio channel, only while the board is not joined to an access point |
| `pcm_slots` | 1–6 | Mono 48 kHz 16-bit channels in a pattern run's frames |
| `pcm_frame_ms` | 2–5 | Length of those frames |
| `pat_bytes` | 0–6400 | Frame size for a pattern run in place of the PCM size; 0 goes back to it. 6144 every 32 ms is the rate of stereo 16-bit PCM at 48 kHz |
| `pat_period_ms` | 2–100 | How often such a frame is sent. 2,560 bytes every 32 ms puts the same packets on air as AC-3 at 640 kbps |
| `standalone` | 0/1 | Leave the access point while a pattern run lasts, staying on its channel, and join again afterwards. The sender cannot be reached until the run ends |
| `tx_lock` | 0/1 | Hold the Wi-Fi driver's own lock across each send, on unless turned off. It closes a race in the driver that leaves its transmit queue broken (ESP-IDF issues 18682 and 19269). `lock_max_us` and `lock_wait_max_us` in the status are the longest a send held the lock and waited for it |
| `tx_raw` | 0/1 | Build the same frame by hand and send it with `esp_wifi_80211_tx()` instead of `esp_now_send()`. That call takes the driver's lock itself, so `tx_lock` does nothing while this is on. Listeners see no difference. |
| `tx_cap` | 0–32 | The most packets the sender leaves in the Wi-Fi driver at once; 0 for no limit, where the driver takes up to 32. A packet the driver holds cannot be taken back, so with a low cap a busy channel leaves the backlog on the sender, which can skip what has gone stale. The sender reports `send_held`, the times a packet waited for the cap, and `inflight_max` |
| `give_up_ms` | 1–200 | A copy or shard this late against its own time is skipped. 20 unless set |
| `fec_data` | 0–8 | Use an erasure code instead of copies: each frame is cut into this many equal packets ("shards") and sent once, with `fec_parity` parity shards after them and `spacing_ms` between one shard and the next. 0 sends copies as before. A frame of 2,560 bytes in four shards makes 640-byte packets; a shard must fit one packet (1,398 bytes), so a long frame needs enough of them: a 6,144-byte stereo PCM frame needs at least five |
| `fec_parity` | 0–8 | Parity shards per frame. Any `fec_data` of the shards sent rebuild the frame (Reed-Solomon), so this many may be lost |
| `run_channel` | 0, 1–13, 36–177 | The channel a board moves to while it is off its access point; 0 stays on the access point's |
| `away_s` | 0–86400 | Leave the access point for this many seconds and listen on `run_channel`, then join again. For a run on another channel: send the listeners away first, then start a `standalone` sender with the same `run_channel`. A board that is away cannot be reached; its counts are there when it returns |
| `country` | 0, 1, 2 | Regulatory domain, fixed and not taken from an access point: 0 the world-wide default ("01"), 1 Canada, 2 the United States. It decides which channels and how much power the radio allows. The status shows the code in force |
| `tx_power` | 8–84 | The most the radio may transmit, in quarter dBm (84 is 21 dBm). The status shows the value in force |
| `audio` | 0/1 | On a USB-speaker sender: relay the host's audio as mono PCM for the listeners to play, in place of looking for AC-3. See [Playing audio](#playing-audio) |
| `play` | 0/1 | On a listener: play the audio it hears, on unless turned off. Off, it counts the frames and leaves its output alone, which shows what playing costs the link |
| `play_ms` | 40–500 | On a listener: how long after a sample reached the sender it is played. 120 unless set |
| `diag_s` | 0–3600 | Print the Wi-Fi driver's own counts to the console this often during a run; 0 for never |
| `pcm_seconds` | 0–86400 | Start a pattern run of this length; 0 stops one |
| `reset` | 1 | Zero this board's listener counts |

The defaults are two copies 5 ms apart at 24 Mbps.

A board that is off Wi-Fi takes the same settings on its console: `lt` prints the
status and `lt copies=3 rate=12` changes settings. The console is wherever the build
puts it, UART0 or the USB serial port; a USB-speaker build has it on UART0, since USB
is the audio device. A board with no network stored can run the whole test this way:
`away_s` or `standalone` also shuts its set-up access point while it is away.

Channels 36 and up are 5 GHz, on a chip that has it (ESP32-C5).

## Raw PCM limit

A pattern run finds how much uncompressed audio the link carries. The sender generates
frames of pseudo-random bytes the size of real PCM frames, and the listeners verify every
byte. It needs no host:

```bash
scripts/linktest_poll.py --sender 192.168.1.50 \
  --set pcm_slots=6 --set pcm_frame_ms=2 --set copies=1 --set rate=24 \
  --set pcm_seconds=600 --minutes 10 192.168.1.51
```

Two slots stand for stereo PCM (1.54 Mbps), four for 3.1 and six for 5.1 (4.61 Mbps).
On the sender, `send_no_mem` counts packets the radio had no buffer for and that were
tried again a millisecond later. `send_gave_up`, `overflow` and `late_max_us` show when
it can no longer keep up. `confirm` times each packet inside the driver, from being
accepted to being confirmed sent: a histogram with bins under 1, 2, 5, 10, 15, 20, 30,
40, 50, 60, 80, 100 and 150 ms, then the rest, and the longest in `max_us`. It means
nothing after a radio stall.

## Playing audio

With `audio=1` a USB-speaker sender stops looking for AC-3 and relays what its
host plays: 48 kHz stereo mixed to mono, in frames of 1,536 samples, as many as
an AC-3 frame holds. A frame is 3,084 bytes every 32 ms, a fifth more than AC-3
at 640 kbps. The sender plays nothing itself. Every listener that hears the
frames plays them on both channels of its own output, at the volume AirPlay
last left it.

```
lt audio=1 standalone=1 run_channel=1 tx_raw=1 fec_data=4 fec_parity=4 spacing_ms=1 tx_cap=4 give_up_ms=40
```

By `POST /api/linktest` or on the sender's UART console. With `standalone` the
sender leaves the access point for channel 1 once its host starts to play, and
joins again when the host has been silent for half a minute, so it can be
reached between runs. Send the listeners to the same channel first with
`run_channel` and `away_s`. Any player on the host will do; nothing
has to be bit-exact.

A listener places the sender's samples on its own clock by when their packets
arrive: the quickest packet of each second gives one point, and a line through
the last sixteen gives the offset and the drift. Each sample is played `play_ms`
after it reached the sender. That has to cover the 32 ms a frame takes to fill,
what the output holds ahead of the DAC (`output_us`, some tens of milliseconds)
and the time the frame may spend on the link. Listeners work from the same packets, so they play together without
talking to each other. The audio engine's drift servo keeps the output on the
sender's sample clock, and a frame that did not arrive in time is silence.

A pause of more than a fifth of a second in the host's stream starts a new run,
and the listeners take about a second to find the clock again.

`player` in a listener's status:

| Field | Meaning |
|---|---|
| `playing`, `anchored`, `state` | Whether the output is taken, the clock found, and what the engine's scheduler is doing |
| `frames`, `frames_late` | Whole frames taken, and those that became whole only after their first sample was due |
| `lead_min_us`, `lead_avg_us` | How long before that moment frames became whole. A frame with less than `output_us` in hand is partly too late to play |
| `output_us` | What the output holds ahead of the DAC |
| `clock_ppm` | How much faster this board's clock runs than the sender's sample clock |
| `concealed_samples`, `conceal_events` | Silence played in place of audio that was not there |
| `blocks_refused` | Thirds of a frame that arrived too late to play |
| `servo_trims`, `servo_steps`, `playout_error_samples` | The drift servo's corrections and its present error |

The sender reports `audio_frames`, the frames it made from the host's stream.

## What a listener reports

| Field | Meaning |
|---|---|
| `frames_first` | Frames complete from first copies alone |
| `frames_recovered` | Frames that needed at least one repeat |
| `frames_lost` | Frames that never completed. One lost AC-3 frame is a 32 ms dropout |
| `frames_partial` | Of the lost, those of which some fragment did arrive |
| `done_by_copy` | Complete frames by the latest copy they needed: first, second, third, fourth |
| `burst_hist`, `burst_max` | Runs of 1, 2, 3, 4, 5–8 and 9 or more lost frames in a row, and the longest |
| `bursts`, `burst_longest` | The last eight loss bursts, newest first, and the longest: first frame lost, frames in a row, and seconds since it ended. The frame number places it on the sender's clock |
| `done_at_shard` | With the erasure code: complete frames by the number, from 0, of the shard that completed them. Entry `fec_data` − 1 is frames that lost nothing; each entry after it is one more shard that had to be waited for |
| `jitter_radio` | Change in spacing between packets against the sender's own send times, by the radio's receive timestamp. Bins: under 0.25, 0.5, 1, 2, 5, 10, 20 and 50 ms, then the rest |
| `lateness` | How long after its own time each complete frame became whole, measured against the quickest frame of the last half minute to a minute: the delay a playout buffer has to cover. It includes the sender running late and the wait for a repeat; lost frames are not in it. Bins: under 2, 5, 10, 15, 20, 25, 30, 40, 50, 60, 80, 100 and 150 ms, then the rest |
| `jitter_callback` | The same by the clock read in the receive callback |
| `holds` | Hold-ups: a packet that arrived 20 ms or more later than the sender's own stamps put it after the one before. `phase_hist` counts them by where in the access point's beacon interval the hold-up began, in 16 bins of 6.4 ms with a beacon at the start of the first; `phase_hist_long` counts those of 40 ms or more. Hold-ups caused by what follows a beacon pile up in the first bins. It assumes a beacon every 102.4 ms and needs this board joined to the access point |
| `callback_lag_min_us`, `callback_lag_max_us` | The callback's clock less the radio's timestamp |
| `rssi_min`, `rssi_avg`, `rssi_max` | Signal strength in dBm |
| `ac3_crc_fail`, `pattern_fail` | Complete frames whose contents were wrong |
| `decode.load_pct` | Average AC-3 decode time as a share of one core. It is wall time, so it includes whatever pre-empted the decoder |

The decoder is liba52, decoding all six channels of every frame and discarding them.

A frame is given up on once eight later frames have started to arrive, so the last few
frames of a run are not yet counted either way.

## Limits

- The counts live in RAM and a restart clears them.
- A listener cannot yet leave the home Wi-Fi for a run and report afterwards, so runs on
  a channel other than the router's need listeners with no stored network.
- Alignment between listeners is not measured.

## Relay link latency test, 2026-12-10

Chain: S3 (relay main) → UART → relay C5 → ESP-NOW, channel 165 → listener C5
→ MAX98357A → speaker. Measured with an ICS-43434 microphone on the S3, a few
centimetres from the speaker. Test signals only, no AirPlay playback.

Latency here is the time from the S3 handing a sample to its output stage to
the sound reaching the microphone. It is the blip's arrival after its due time
on the S3 plus the S3's render lead (about 51.5 ms).

### Result

| Setup | Listener delay (`play_ms`) | Total latency | Drops |
|---|---|---|---|
| Before the fix, 1536-sample frames, 8×256 ring | 120 | about 166 ms (the tone hour read 154.3–156.4 ms after due) | 0 in 1 h |
| Fix on both ends, same frames | 120 | about 126 ms | not run long |
| Fix, 512-sample frames, FEC 2+2, listener ring 4×128 | 120 | about 126.5 ms | not run long |
| Same | 70 | about 77 ms | 0 in 200 s |
| Same | 55 | about 61 ms | 0 in 200 s |
| Same | 50 | **about 56.5 ms** | 0 in 1 h (see below) |
| Same | 45 | about 51.5 ms | 0 in 200 s |

The target was 50–60 ms.

### The hour at 50 ms (20:44–21:44)

- Blips: 5.00–5.09 ms after due at the start and at the end.
- Tone correlator: 1,697 estimates, 5.20–5.43 ms after due.
- Listener: 0 late frames, 0 lost frames, 15 rebuilt from parity, one
  concealment of 3 samples at lock-on.
- ESP-NOW: 310,081 frames, 1,240,324 packets, 0 failed, 0 given up.
- UART: 0 CRC errors, 0 lost.
- One half-second cluster of 10 microphone events at 20:50:31 (dips up to
  9.4 dB). Nothing in the link counts matches it. The tone was only about 7 dB
  above the microphone's noise floor at this level, so a sound in the room is
  the likely cause. Not proven.

### What was wrong

`i2s_channel_write` fills the buffer that has just finished playing, so a
sample plays a whole ring later (8 × 256 frames = 46.4 ms). After a fresh
enable the firmware's count of frames submitted but not yet sent read near
zero, so the output played about 36 ms later than the firmware believed.
`output_cursor_sync()` in `audio_output.c` now finds the buffer boundary with
short silent writes and sets the count to the true ring delay.

Checked on the S3's own speaker: 37.3 ms with 8 buffers, 14.1 ms with 4, a
difference of exactly 4 buffers.

### Not yet checked

- The fix during AirPlay playback.
- A fixed 5 ms allowance (`OUTPUT_PIPELINE_LATENCY_US`) that probably makes
  the estimate 5 ms long.
- One episode where the listener played nothing after an OTA and a channel
  move, until the S3 started a new stream.
- The listener's lead margin at 50 ms (its minimum-lead counter was not
  cleared before the hour).
- The listener build's settings (ring 4×128) live in a scratch defaults file,
  not in the repository.

## Where the relay firmware should live

A note of 2026-12-14, after the relay bench test (`tools/relay-bench/`). It is a
recommendation, not a decision. The relay is a box with two modules: a main module
(ESP32-S3) that takes the audio in and sends it over a UART to a radio module
(ESP32-C5), which sends it by ESP-NOW to ESP32-C5 speakers.

**Recommended: the main module and the speakers stay on this firmware, and the radio
module gets its own small firmware in this repository.** The radio firmware's size and
start-up time have not been measured.

### Main module: a board build of this firmware

- It needs most of what is already here: Wi-Fi setup, the web pages, OTA, settings and
  AirPlay input, and on a board with an amp header the TAS5805M driver and the board
  code.
- The bench build changed about 300 lines in existing files outside the link test,
  mainly `audio_output.c`, `web_server.c` and `main.c`. The rest is new files behind
  Kconfig options.
- The work still to do (an S/PDIF receiver driver, CEC, the EDID read, burst parsing
  and pairing) is new modules beside the existing ones, as Sendspin is.
- A separate firmware would not remove the one real risk, a busy main module glitching
  the TV's audio. That is a matter of task priorities and cores either way, and is
  untested with I2S capture running.
- The cost: it sits behind options that default to off, on a branch that has to keep
  taking merges from `staging`.

### Radio module: its own firmware, in this repository

- It uses almost none of this firmware. It never joins Wi-Fi, serves no pages, has no
  DAC and is flashed by the main module. Its work is UART in, parity coding and the raw
  send.
- A small image helps twice: the main module reflashes it over the link (14.7 s for a
  1.7 MB image on the bench) and resets it when sending stalls.
- It has to match the main module's version, which is why it belongs in this
  repository: the main module's build should carry the radio image and reflash the
  radio when the versions differ.
- It needs one change first: the packet format, the parity code and the raw sender move
  out of `main/linktest/` into a component that both projects use.

### Speakers: this firmware

- They need the amp and tuning code that is here: the crossover, driver EQ and bass
  filters run in the TAS5805M through the existing driver and the `/bq` page.
- A relay receiver is one more source behind `audio_output_set_source()`, the way
  Sendspin is, so a speaker can still be an AirPlay speaker.
- The C5 has the room: about 66 % of its CPU was spare playing AirPlay, and one channel
  of AC-3 costs about 7 %.

Two things follow for the speakers:

- **One radio, one band at a time.** A listening speaker is off the home Wi-Fi unless
  the router is on the link's channel. Its web page and OTA cannot be reached then, so
  level, delay and updates have to go through the relay, or wait for a switch back to
  Wi-Fi.
- **The mode should be a stored setting that takes effect on a restart**, so the
  AirPlay services do not start in relay mode. Internal RAM on the C5 was down to 68 KB
  with AirPlay running.

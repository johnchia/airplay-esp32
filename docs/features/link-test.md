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
| `channel` | 1–13 | Radio channel, only while the board is not joined to an access point |
| `pcm_slots` | 1–6 | Mono 48 kHz 16-bit channels in a pattern run's frames |
| `pcm_frame_ms` | 2–5 | Length of those frames |
| `pat_bytes` | 0–3840 | Frame size for a pattern run in place of the PCM size; 0 goes back to it |
| `pat_period_ms` | 2–100 | How often such a frame is sent. 2,560 bytes every 32 ms puts the same packets on air as AC-3 at 640 kbps |
| `standalone` | 0/1 | Leave the access point while a pattern run lasts, staying on its channel, and join again afterwards. The sender cannot be reached until the run ends |
| `tx_lock` | 0/1 | Hold the Wi-Fi driver's own lock across each send, on unless turned off. It closes a race in the driver that leaves its transmit queue broken (ESP-IDF issues 18682 and 19269). `lock_max_us` and `lock_wait_max_us` in the status are the longest a send held the lock and waited for it |
| `tx_raw` | 0/1 | Build the same frame by hand and send it with `esp_wifi_80211_tx()` instead of `esp_now_send()`. That call takes the driver's lock itself, so `tx_lock` does nothing while this is on. Listeners see no difference. |
| `tx_cap` | 0–32 | The most packets the sender leaves in the Wi-Fi driver at once; 0 for no limit, where the driver takes up to 32. A packet the driver holds cannot be taken back, so with a low cap a busy channel leaves the backlog on the sender, which can skip what has gone stale. The sender reports `send_held`, the times a packet waited for the cap, and `inflight_max` |
| `give_up_ms` | 1–200 | A copy or shard this late against its own time is skipped. 20 unless set |
| `fec_data` | 0–8 | Use an erasure code instead of copies: each frame is cut into this many equal packets ("shards") and sent once, with `fec_parity` parity shards after them and `spacing_ms` between one shard and the next. 0 sends copies as before. A frame of 2,560 bytes in four shards makes 640-byte packets; a shard must fit one packet, so a long frame needs enough of them |
| `fec_parity` | 0–8 | Parity shards per frame. Any `fec_data` of the shards sent rebuild the frame (Reed-Solomon), so this many may be lost |
| `run_channel` | 0–13 | The channel a board moves to while it is off its access point; 0 stays on the access point's |
| `away_s` | 0–86400 | Leave the access point for this many seconds and listen on `run_channel`, then join again. For a run on another channel: send the listeners away first, then start a `standalone` sender with the same `run_channel`. A board that is away cannot be reached; its counts are there when it returns |
| `diag_s` | 0–3600 | Print the Wi-Fi driver's own counts to the console this often during a run; 0 for never |
| `pcm_seconds` | 0–86400 | Start a pattern run of this length; 0 stops one |
| `reset` | 1 | Zero this board's listener counts |

The defaults are two copies 5 ms apart at 24 Mbps.

A sender that is off Wi-Fi takes the same settings on its UART console: `lt` prints the
status and `lt copies=3 rate=12` changes settings. A USB-speaker build has its console on
UART0, since USB is the audio device.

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

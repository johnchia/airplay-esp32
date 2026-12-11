// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

/**
 * ESP-NOW link test (CONFIG_LINK_TEST): relays the AC-3 frames a USB host
 * sends in passthrough, or a synthetic stand-in for PCM, to other boards by
 * ESP-NOW broadcast and counts what arrives. Test firmware, not a feature:
 * see docs/features/link-test.md.
 *
 * Every board listens. A board becomes the sender when its USB host sends
 * IEC 61937 bursts, or when it is told to start a PCM run or to relay its
 * host's audio (`audio`), which the listeners then play.
 */

/** Start ESP-NOW and the test's tasks. Wi-Fi must already be started. */
esp_err_t linktest_init(void);

/**
 * The USB host's 16-bit stereo stream, as it arrives. Called from the USB
 * speaker task.
 */
void linktest_usb_feed(const uint8_t *data, size_t len);

/**
 * A Relay-EH radio module's audio from the serial link: `frames` 16-bit
 * stereo pairs, sent on as stereo PCM frames. A new `link_stream` or rate
 * starts a new stream for the listeners.
 */
void linktest_relay_feed(const uint8_t *pairs, size_t frames, uint32_t rate_hz,
                         uint32_t gain_q15, uint16_t link_stream);

struct cJSON;
/** The sender's main counts, added to `o`. */
void linktest_sender_summary(struct cJSON *o);

/** Everything the test has counted, as JSON. The caller frees it. */
char *linktest_status_json(void);

/**
 * Change one setting; linktest_apply() then starts a new run with them.
 * ESP_ERR_NOT_FOUND for a key that does not exist, ESP_ERR_INVALID_ARG for
 * a value out of range.
 *
 *   copies        1-4   times each frame is sent
 *   spacing_ms    0-30  gap between those copies
 *   rate          1, 6, 9, 12, 18, 24, 36, 48 or 54 Mbps
 *   decode        0/1   decode received AC-3 to measure the load
 *   channel       1-13, 36-177  only while not joined to an access point
 *   pcm_slots     1-6   mono 48 kHz 16-bit channels in a PCM run's frames
 *   pcm_frame_ms  2-5   length of those frames
 *   pat_bytes     0-6400  frame size for the run instead, 0 for the PCM size
 *                         (6144 and 32: stereo 16-bit PCM at 48 kHz)
 *   pat_period_ms 2-100   and how often one is sent (2560 and 32: AC-3)
 *   standalone    0/1   leave the access point while a run lasts
 *   tx_lock       0/1   hold the Wi-Fi driver's lock across each send (on)
 *   tx_raw        0/1   send through esp_wifi_80211_tx, not esp_now_send
 *   tx_cap        0-32  most packets left in the driver at once; 0 no limit
 *   give_up_ms    1-200 skip a copy or shard this late (20)
 *   fec_data      0-8   erasure code: cut each frame into this many shards
 *                       and send it once, spacing_ms between shards; 0 sends
 *                       copies as before
 *   fec_parity    0-8   parity shards added; any fec_data of the lot rebuild
 *   run_channel   0, 1-13, 36-177  channel to use while off the access point; 0
 * its own away_s        leave the access point for this long, to listen
 * elsewhere country       0-2   regulatory domain: 0 world default, 1 CA, 2 US
 *   tx_power      8-84  most the radio may transmit, in quarter dBm
 *   audio         0/1   relay the USB host's audio as mono PCM frames, for
 *                       the listeners to play (linktest_player.h)
 *   play          0/1   a listener plays the audio it hears (on); off, it
 *                       only counts
 *   play_ms       40-500  a listener plays a sample this long after it
 *                       reached the sender (120)
 *   diag_s        0-3600  print the Wi-Fi driver's counts this often in a run
 *   pcm_seconds   start a PCM run of this length; 0 stops one
 *   reset         1     zero this board's listener counts
 */
esp_err_t linktest_set(const char *key, int value);
void linktest_apply(void);

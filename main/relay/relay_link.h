// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "esp_err.h"

#include <stddef.h>
#include <stdint.h>

/**
 * Relay-EH serial link (CONFIG_RELAY_LINK, test firmware): the UART between
 * the main module and the radio module, as on the bench test's dev kits.
 *
 * Main role: everything the output plays also goes out on the link as
 * stereo 16-bit PCM frames of 512 pairs, each with a CRC, at the volume
 * still to be applied. Radio role: frames that arrive are played by the
 * link test's player (linktest_player.h), and once a second the radio sends
 * its counts back, which the main module shows at GET /api/relay.
 *
 * Frame on the wire: A5 5A, a 16-bit length, then that many bytes (a 16-byte
 * header and the payload), then a CRC-32 of those bytes. Little-endian.
 */

/** Start the link and its tasks. */
void relay_link_start(void);

/**
 * Main role: what the output is about to play, before EQ and volume. From
 * the playback task. `frames` stereo pairs at `rate_hz`, the first of them
 * to be heard at `play_us` on this board's clock; `volume_q15` is the
 * volume still to be applied (32768 is full level).
 */
void relay_link_feed(int16_t *pcm, size_t frames, uint32_t rate_hz,
                     int64_t play_us, int32_t volume_q15);

/** Main role: both ends' counts, as JSON. The caller frees it. */
char *relay_link_status_json(void);

/**
 * Main role: write a multi-region image (tools/relay-bench/mkslot2.py format:
 * "C5MR", a region table, deflated regions) to the radio module over the link,
 * with its EN and boot strap, then boot it. The link's audio stops meanwhile.
 * Blocks for the whole write; `report` gets a line per step.
 */
esp_err_t relay_link_flash_radio(const uint8_t *img, size_t len, uint32_t baud,
                                 char *report, size_t report_len);

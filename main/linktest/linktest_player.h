// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "cJSON.h"
#include "linktest_proto.h"

/**
 * The link test's listener as a speaker: plays the PCM frames a sender
 * relays, mono (LT_FORMAT_PCM) on both channels of this board's output or
 * stereo (LT_FORMAT_PCM2) as it comes.
 *
 * The sender's samples are placed on this board's clock by when their
 * packets arrive (linktest_clock.h), and each is played a fixed time after
 * it reached the sender. Every listener works that out from the same
 * packets, so they play together. The audio engine's drift servo keeps the
 * output on the sender's sample clock, and a frame that never came is
 * played as silence.
 */

/**
 * One packet of a PCM frame, as it arrives: `rx_us` is the radio's receive
 * time on this board's clock. From the Wi-Fi task.
 */
void linktest_player_packet(const lt_header_t *h, int64_t rx_us);

/** A whole PCM frame. From the Wi-Fi task. */
void linktest_player_frame(const lt_header_t *h, const uint8_t *frame,
                           size_t len);

/** Once a second, from a task that may block: starts and stops the output. */
void linktest_player_tick(void);

/** How long after a sample reached the sender it is played, 40 to 500 ms. */
void linktest_player_set_delay_ms(int ms);

/**
 * Whether to play at all. Off, the frames are still counted and the clock
 * still followed, with the output left to AirPlay: a listener that tells
 * what playing itself costs the link.
 */
void linktest_player_set_play(bool play);

void linktest_player_status(cJSON *obj);

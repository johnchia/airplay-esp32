// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "esp_err.h"
#include "esp_http_server.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct cJSON;

/**
 * Bench measurements with an I2S MEMS microphone (ICS-43434) on the Relay-EH
 * main module (CONFIG_RELAY_MIC). The main module knows every sample it sends
 * and when it is meant to be heard; the microphone hears what a speaker
 * actually played. Lining the two up gives:
 *
 *  - latency: when the sound arrived against when it was due, about once
 *    every two seconds, from music (GCC-PHAT cross-correlation);
 *  - clicks and dropouts: short bursts the source does not have, and
 *    sudden silences it does not have either, timed against the source.
 *
 * Test code, not a feature.
 */

/** Start the microphone and the analysis. */
esp_err_t relay_mic_start(void);

/**
 * What the main module plays, as it plays it: 16-bit stereo, the first frame
 * due at play_us (esp_timer clock). Called from the playback task.
 */
void relay_mic_ref(const int16_t *pcm, size_t frames, uint32_t rate_hz,
                   int64_t play_us);

/**
 * Tone mode (`/api/relay/mic/set?tone=1`): the main module sends a steady
 * 200.45 Hz tone (220 samples a period) in place of what it plays, at full
 * level on the speakers, and the microphone watches it for bursts, level
 * drops and phase steps. relay_mic_tone_fill() writes `frames` stereo pairs.
 */
bool relay_mic_tone_on(void);
/** Tone mode played by the main module's own output (`set?local=1`). */
bool relay_mic_tone_local(void);
void relay_mic_tone_fill(int16_t *pcm, size_t frames);

/** The microphone's counts and the last estimate, added to `o`. */
void relay_mic_status(struct cJSON *o);

/**
 * HTTP: GET /api/relay/mic/events?since=N, /api/relay/mic/lat?since=N,
 * /api/relay/mic/wav?s=S (float stereo: microphone, then the source moved by
 * the latency) and /api/relay/mic/set?click_db=&drop_db=.
 */
esp_err_t relay_mic_http_handler(httpd_req_t *req);

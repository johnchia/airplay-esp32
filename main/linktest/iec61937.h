// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * IEC 61937 burst parser.
 *
 * A compressed bitstream on S/PDIF, or in the 16-bit stereo PCM a USB host
 * sends in passthrough, travels as bursts: four 16-bit preamble words (Pa
 * 0xF872, Pb 0x4E1F, Pc the data type, Pd the payload length in bits), the
 * payload as big-endian 16-bit words, then zero stuffing up to the next
 * burst. This takes the little-endian byte stream in pieces of any size and
 * hands back each payload in its natural byte order.
 *
 * No ESP-IDF dependencies, so tests/linktest compiles it on the host.
 */

#define IEC61937_TYPE_AC3 0x01
/** The longest payload kept: an AC-3 frame at 640 kbps and 32 kHz. */
#define IEC61937_MAX_PAYLOAD 3840

/**
 * Called from iec61937_feed() once a burst's payload is complete.
 * `stream_offset` is the byte offset of the burst's preamble in the stream.
 */
typedef void (*iec61937_burst_cb_t)(void *ctx, uint8_t data_type,
                                    const uint8_t *payload, size_t len,
                                    uint64_t stream_offset);

typedef struct {
  iec61937_burst_cb_t cb;
  void *ctx;
  uint64_t offset;       /**< bytes fed so far */
  uint64_t burst_offset; /**< where the current burst's preamble began */
  uint64_t window;       /**< the last eight bytes, newest in the low byte */
  uint8_t data_type;
  size_t want; /**< payload bytes still to come, rounded up to a word */
  size_t len;  /**< payload length the preamble gave, in bytes */
  size_t have;
  uint32_t bursts;    /**< complete bursts handed to the callback */
  uint32_t oversized; /**< preambles naming a payload too long to keep */
  uint8_t payload[IEC61937_MAX_PAYLOAD];
} iec61937_t;

void iec61937_init(iec61937_t *p, iec61937_burst_cb_t cb, void *ctx);
void iec61937_feed(iec61937_t *p, const uint8_t *data, size_t len);

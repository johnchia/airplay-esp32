// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "linktest_fec.h"

/**
 * The link test's packet format: one audio frame, split over as many ESP-NOW
 * v2.0 packets as it needs, each sent `copy_count` times. Or, with `fec_k`
 * set, cut into that many equal shards and sent once with `fec_m` parity
 * shards (linktest_fec.h): `frag_idx` is then the shard's number and
 * `frag_count` how many there are in all.
 *
 * No ESP-IDF dependencies.
 */

#define LT_MAGIC       0x544C /* "LT" on the wire */
#define LT_VERSION     2
#define LT_HEADER_SIZE 28
/* 44 bytes under ESP-NOW's 1470, so that the frame around a packet stays
 * within the 1500 bytes esp_wifi_80211_tx() takes (the `tx_raw` path). */
#define LT_MAX_PACKET 1426
#define LT_MAX_FRAG   (LT_MAX_PACKET - LT_HEADER_SIZE)
#define LT_MAX_FRAME  3840
/* Room for a frame cut into shards, the last one padded. */
#define LT_MAX_SHARDED (LT_MAX_FRAME + LT_FEC_MAX_DATA)
#define LT_MAX_FRAGS   3
#define LT_MAX_COPIES  4

#define LT_FORMAT_AC3     1 /* one AC-3 frame, as the host sent it */
#define LT_FORMAT_PATTERN 2 /* lt_pattern_fill(), standing in for PCM */

typedef struct {
  uint8_t format;
  uint16_t stream_id; /**< changes whenever the sender starts a new run */
  uint8_t frag_idx;
  uint8_t frag_count;
  uint32_t frame_no;
  uint16_t frame_len; /**< whole frame, bytes */
  uint8_t fec_k;      /**< data shards, 0 when the frame goes as copies */
  uint8_t fec_m;      /**< parity shards */
  /** Where this packet's payload sits in the frame; worked out, not sent. */
  uint16_t frag_off;
  uint8_t copy_idx;
  uint8_t copy_count;
  uint8_t rate_mbps;  /**< PHY rate the sender asked for, for the record */
  uint8_t spacing_ms; /**< gap between copies */
  uint32_t tx_us;     /**< sender's clock as this packet was handed over */
  uint32_t frame_us;  /**< sender's clock as the frame was captured */
} lt_header_t;

void lt_header_pack(const lt_header_t *h, uint8_t out[LT_HEADER_SIZE]);

/**
 * Read and validate a packet's header. False if the packet is not one of
 * ours or its fields do not fit together; `len` is the whole packet.
 */
bool lt_header_parse(const uint8_t *pkt, size_t len, lt_header_t *h);

/** How many packets a frame of `frame_len` bytes takes. */
unsigned lt_frag_count(size_t frame_len);

/** A frame of pseudo-random bytes that depends only on its number. */
void lt_pattern_fill(uint8_t *buf, size_t len, uint32_t frame_no);
bool lt_pattern_check(const uint8_t *buf, size_t len, uint32_t frame_no);

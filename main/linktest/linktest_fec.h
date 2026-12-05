// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * An erasure code across the packets of one frame: Reed-Solomon over bytes.
 * The frame is cut into `k` equal shards, the last padded with zeros, and up
 * to LT_FEC_MAX_PARITY parity shards are made from them. Any `k` shards of
 * the lot give the frame back. The data shards are the frame itself, so a
 * listener that holds them all has nothing to work out.
 *
 * Shards are numbered 0 to k-1 for data and k upwards for parity.
 *
 * No ESP-IDF dependencies.
 */

#define LT_FEC_MAX_DATA   8
#define LT_FEC_MAX_PARITY 8

/** Bytes in each shard of a frame of `frame_len` bytes cut into `k`. */
size_t lt_fec_shard_len(size_t frame_len, unsigned k);

/**
 * Make parity shard `j` (0 for the first) of a frame.
 * `out` takes lt_fec_shard_len() bytes.
 */
void lt_fec_parity(const uint8_t *frame, size_t frame_len, unsigned k,
                   unsigned j, uint8_t *out);

/**
 * Rebuild a frame from `k` different shards. `idx[i]` is the number of the
 * shard at `shards + i * shard_len`. `out` takes k * shard_len bytes, of
 * which the frame is the first frame_len. False if the shards cannot give
 * the frame: a number out of range or twice.
 */
bool lt_fec_decode(unsigned k, const uint8_t *idx, const uint8_t *shards,
                   size_t shard_len, uint8_t *out);

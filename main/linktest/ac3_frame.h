// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * AC-3 frame header and checksums (ATSC A/52, sections 5.4.1 and 7.10).
 * No ESP-IDF dependencies.
 */

typedef struct {
  uint32_t sample_rate;  /**< Hz */
  uint16_t bitrate_kbps; /**< nominal */
  uint16_t frame_bytes;  /**< whole frame, sync word included */
} ac3_frame_info_t;

/** Read the sync word and the sizes. False if `data` is not a frame start. */
bool ac3_frame_parse(const uint8_t *data, size_t len, ac3_frame_info_t *info);

/**
 * True if `data` holds one whole frame whose two checksums both pass: crc1
 * over the first five eighths and crc2 over all of it.
 */
bool ac3_frame_check(const uint8_t *data, size_t len);

/** CRC-16, polynomial 0x8005, most significant bit first, as AC-3 uses. */
uint16_t ac3_crc16(uint16_t crc, const uint8_t *data, size_t len);

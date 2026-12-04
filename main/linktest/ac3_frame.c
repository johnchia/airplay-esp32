// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ac3_frame.h"

// Nominal bit rate for frmsizecod >> 1 (A/52 table 5.18).
static const uint16_t BITRATE_KBPS[19] = {32,  40,  48,  56,  64,  80,  96,
                                          112, 128, 160, 192, 224, 256, 320,
                                          384, 448, 512, 576, 640};

static uint16_t s_crc_table[256];
static bool s_crc_table_ready;

static void crc_table_build(void) {
  for (unsigned i = 0; i < 256; i++) {
    uint16_t crc = (uint16_t)(i << 8);
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005)
                           : (uint16_t)(crc << 1);
    }
    s_crc_table[i] = crc;
  }
  s_crc_table_ready = true;
}

uint16_t ac3_crc16(uint16_t crc, const uint8_t *data, size_t len) {
  // Racing builders write the same values, so no lock is needed.
  if (!s_crc_table_ready) {
    crc_table_build();
  }
  for (size_t i = 0; i < len; i++) {
    crc = (uint16_t)((crc << 8) ^ s_crc_table[(crc >> 8) ^ data[i]]);
  }
  return crc;
}

bool ac3_frame_parse(const uint8_t *data, size_t len, ac3_frame_info_t *info) {
  if (len < 6 || data[0] != 0x0B || data[1] != 0x77) {
    return false;
  }
  unsigned fscod = data[4] >> 6;
  unsigned frmsizecod = data[4] & 0x3F;
  unsigned bsid = data[5] >> 3;
  // bsid above 10 is E-AC-3, whose header is laid out differently.
  if (fscod == 3 || frmsizecod >= 38 || bsid > 10) {
    return false;
  }
  unsigned kbps = BITRATE_KBPS[frmsizecod >> 1];
  unsigned words;
  switch (fscod) {
  case 0:
    info->sample_rate = 48000;
    words = kbps * 2;
    break;
  case 1:
    info->sample_rate = 44100;
    words = (320 * kbps) / 147 + (frmsizecod & 1);
    break;
  default:
    info->sample_rate = 32000;
    words = kbps * 3;
    break;
  }
  info->bitrate_kbps = (uint16_t)kbps;
  info->frame_bytes = (uint16_t)(words * 2);
  return true;
}

bool ac3_frame_check(const uint8_t *data, size_t len) {
  ac3_frame_info_t info;
  if (!ac3_frame_parse(data, len, &info) || len != info.frame_bytes) {
    return false;
  }
  // Both checksums are stored so that the remainder over their span, the
  // sync word left out, is zero.
  size_t words = len / 2;
  size_t first = ((words >> 1) + (words >> 3)) * 2;
  uint16_t crc = ac3_crc16(0, data + 2, first - 2);
  if (crc != 0) {
    return false;
  }
  return ac3_crc16(crc, data + first, len - first) == 0;
}

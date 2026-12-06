// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "linktest_proto.h"

static void put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v) {
  put16(p, (uint16_t)v);
  put16(p + 2, (uint16_t)(v >> 16));
}

static uint16_t get16(const uint8_t *p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get32(const uint8_t *p) {
  return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16);
}

void lt_header_pack(const lt_header_t *h, uint8_t out[LT_HEADER_SIZE]) {
  put16(out + 0, LT_MAGIC);
  out[2] = LT_VERSION;
  out[3] = h->format;
  put16(out + 4, h->stream_id);
  out[6] = h->frag_idx;
  out[7] = h->frag_count;
  put32(out + 8, h->frame_no);
  put16(out + 12, h->frame_len);
  out[14] = h->fec_k;
  out[15] = h->fec_m;
  out[16] = h->copy_idx;
  out[17] = h->copy_count;
  out[18] = h->rate_mbps;
  out[19] = h->spacing_ms;
  put32(out + 20, h->tx_us);
  put32(out + 24, h->frame_us);
}

bool lt_header_parse(const uint8_t *pkt, size_t len, lt_header_t *h) {
  if (len <= LT_HEADER_SIZE || len > LT_MAX_PACKET || get16(pkt) != LT_MAGIC ||
      pkt[2] != LT_VERSION) {
    return false;
  }
  h->format = pkt[3];
  h->stream_id = get16(pkt + 4);
  h->frag_idx = pkt[6];
  h->frag_count = pkt[7];
  h->frame_no = get32(pkt + 8);
  h->frame_len = get16(pkt + 12);
  h->fec_k = pkt[14];
  h->fec_m = pkt[15];
  h->copy_idx = pkt[16];
  h->copy_count = pkt[17];
  h->rate_mbps = pkt[18];
  h->spacing_ms = pkt[19];
  h->tx_us = get32(pkt + 20);
  h->frame_us = get32(pkt + 24);

  size_t payload = len - LT_HEADER_SIZE;
  if (h->frame_len == 0 || h->frame_len > LT_MAX_FRAME) {
    return false;
  }
  if (h->fec_k != 0) {
    size_t shard = lt_fec_shard_len(h->frame_len, h->fec_k);
    h->frag_off = 0;
    return h->fec_k <= LT_FEC_MAX_DATA && h->fec_m <= LT_FEC_MAX_PARITY &&
           h->frag_count == h->fec_k + h->fec_m &&
           h->frag_idx < h->frag_count && h->copy_count == 1 &&
           h->copy_idx == 0 && shard <= LT_MAX_FRAG && payload == shard;
  }
  if (h->frag_count != lt_frag_count(h->frame_len) ||
      h->frag_idx >= h->frag_count || h->copy_count == 0 ||
      h->copy_count > LT_MAX_COPIES || h->copy_idx >= h->copy_count) {
    return false;
  }
  // Every fragment but the last is full, so the offset follows the index.
  size_t off = (size_t)h->frag_idx * LT_MAX_FRAG;
  size_t want = h->frame_len - off;
  if (want > LT_MAX_FRAG) {
    want = LT_MAX_FRAG;
  }
  h->frag_off = (uint16_t)off;
  return payload == want;
}

void lt_pcm_head_pack(const lt_pcm_head_t *h, uint8_t out[LT_PCM_HEAD]) {
  put32(out + 0, h->rate_hz);
  put32(out + 4, h->pos);
  put32(out + 8, h->gain_q15);
}

bool lt_pcm_head_parse(const uint8_t *frame, size_t len, lt_pcm_head_t *h) {
  if (len <= LT_PCM_HEAD || (len - LT_PCM_HEAD) % 2 != 0) {
    return false;
  }
  h->rate_hz = get32(frame + 0);
  h->pos = get32(frame + 4);
  h->gain_q15 = get32(frame + 8);
  return h->rate_hz >= 8000 && h->rate_hz <= 192000 && h->gain_q15 <= 32768;
}

unsigned lt_frag_count(size_t frame_len) {
  return (unsigned)((frame_len + LT_MAX_FRAG - 1) / LT_MAX_FRAG);
}

static uint32_t xorshift32(uint32_t x) {
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  return x;
}

static uint32_t pattern_seed(uint32_t frame_no) {
  // Never zero, which xorshift would hold for ever.
  return (frame_no * 2654435761U) | 1U;
}

void lt_pattern_fill(uint8_t *buf, size_t len, uint32_t frame_no) {
  uint32_t x = pattern_seed(frame_no);
  for (size_t i = 0; i < len; i++) {
    if ((i & 3) == 0) {
      x = xorshift32(x);
    }
    buf[i] = (uint8_t)(x >> ((i & 3) * 8));
  }
}

bool lt_pattern_check(const uint8_t *buf, size_t len, uint32_t frame_no) {
  uint32_t x = pattern_seed(frame_no);
  for (size_t i = 0; i < len; i++) {
    if ((i & 3) == 0) {
      x = xorshift32(x);
    }
    if (buf[i] != (uint8_t)(x >> ((i & 3) * 8))) {
      return false;
    }
  }
  return true;
}

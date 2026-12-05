// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "linktest_fec.h"

#include <string.h>

// GF(256) with the polynomial x^8 + x^4 + x^3 + x^2 + 1.
static uint8_t s_exp[510];
static uint8_t s_log[256];
static bool s_ready;

static void tables(void) {
  if (s_ready) {
    return;
  }
  unsigned x = 1;
  for (unsigned i = 0; i < 255; i++) {
    s_exp[i] = (uint8_t)x;
    s_exp[i + 255] = (uint8_t)x;
    s_log[x] = (uint8_t)i;
    x <<= 1;
    if (x & 0x100) {
      x ^= 0x11D;
    }
  }
  s_ready = true;
}

static uint8_t mul(uint8_t a, uint8_t b) {
  if (a == 0 || b == 0) {
    return 0;
  }
  return s_exp[s_log[a] + s_log[b]];
}

static uint8_t inv(uint8_t a) {
  return s_exp[255 - s_log[a]];
}

// out ^= c * in, over n bytes.
static void mul_add(uint8_t *out, const uint8_t *in, size_t n, uint8_t c) {
  if (c == 0) {
    return;
  }
  if (c == 1) {
    for (size_t i = 0; i < n; i++) {
      out[i] ^= in[i];
    }
    return;
  }
  const uint8_t *row = s_exp + s_log[c];
  for (size_t i = 0; i < n; i++) {
    if (in[i] != 0) {
      out[i] ^= row[s_log[in[i]]];
    }
  }
}

// What parity shard j takes of data shard i: a Cauchy matrix, 1 / (x + y)
// with the x of the parity rows and the y of the data columns all different.
// Every square piece of such a matrix can be inverted, which is what makes
// any k shards enough.
static uint8_t coeff(unsigned j, unsigned i) {
  return inv((uint8_t)((LT_FEC_MAX_DATA + j) ^ i));
}

size_t lt_fec_shard_len(size_t frame_len, unsigned k) {
  return k == 0 ? 0 : (frame_len + k - 1) / k;
}

void lt_fec_parity(const uint8_t *frame, size_t frame_len, unsigned k,
                   unsigned j, uint8_t *out) {
  tables();
  size_t shard = lt_fec_shard_len(frame_len, k);
  memset(out, 0, shard);
  for (unsigned i = 0; i < k; i++) {
    size_t off = i * shard;
    if (off >= frame_len) {
      break;
    }
    // The last shard's padding is zeros, which add nothing.
    size_t n = frame_len - off < shard ? frame_len - off : shard;
    mul_add(out, frame + off, n, coeff(j, i));
  }
}

bool lt_fec_decode(unsigned k, const uint8_t *idx, const uint8_t *shards,
                   size_t shard_len, uint8_t *out) {
  if (k == 0 || k > LT_FEC_MAX_DATA) {
    return false;
  }
  tables();
  // Row r of `a` says how shard r was made from the data shards. Inverting
  // it, with `b` following along from the identity, says how each data shard
  // is made from the shards held.
  uint8_t a[LT_FEC_MAX_DATA][LT_FEC_MAX_DATA];
  uint8_t b[LT_FEC_MAX_DATA][LT_FEC_MAX_DATA];
  for (unsigned r = 0; r < k; r++) {
    if (idx[r] >= k + LT_FEC_MAX_PARITY) {
      return false;
    }
    for (unsigned c = 0; c < k; c++) {
      if (idx[r] < k) {
        a[r][c] = idx[r] == c;
      } else {
        a[r][c] = coeff(idx[r] - k, c);
      }
      b[r][c] = r == c;
    }
  }
  for (unsigned c = 0; c < k; c++) {
    unsigned p = c;
    while (p < k && a[p][c] == 0) {
      p++;
    }
    if (p == k) {
      return false; // a shard given twice
    }
    if (p != c) {
      for (unsigned x = 0; x < k; x++) {
        uint8_t t = a[p][x];
        a[p][x] = a[c][x];
        a[c][x] = t;
        t = b[p][x];
        b[p][x] = b[c][x];
        b[c][x] = t;
      }
    }
    uint8_t scale = inv(a[c][c]);
    for (unsigned x = 0; x < k; x++) {
      a[c][x] = mul(a[c][x], scale);
      b[c][x] = mul(b[c][x], scale);
    }
    for (unsigned r = 0; r < k; r++) {
      uint8_t f = a[r][c];
      if (r == c || f == 0) {
        continue;
      }
      for (unsigned x = 0; x < k; x++) {
        a[r][x] ^= mul(f, a[c][x]);
        b[r][x] ^= mul(f, b[c][x]);
      }
    }
  }
  memset(out, 0, k * shard_len);
  for (unsigned d = 0; d < k; d++) {
    for (unsigned r = 0; r < k; r++) {
      mul_add(out + d * shard_len, shards + r * shard_len, shard_len, b[d][r]);
    }
  }
  return true;
}

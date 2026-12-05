// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#include "linktest_rx.h"

#include <string.h>

static const uint32_t JITTER_EDGES_US[LT_JITTER_BINS - 1] = {
    250, 500, 1000, 2000, 5000, 10000, 20000, 50000};

static const uint32_t LATE_EDGES_US[LT_LATE_BINS - 1] = {
    2000,  5000,  10000, 15000, 20000,  25000, 30000,
    40000, 50000, 60000, 80000, 100000, 150000};

void lt_rx_init(lt_rx_t *rx, lt_rx_frame_cb_t cb, void *ctx) {
  memset(rx, 0, sizeof(*rx));
  rx->cb = cb;
  rx->ctx = ctx;
}

static void restart(lt_rx_t *rx, uint32_t streams) {
  rx->started = false;
  rx->cur_burst = 0;
  rx->have_prev = false;
  rx->late_n = 0;
  rx->late_have_prev = false;
  memset(&rx->stats, 0, sizeof(rx->stats));
  rx->stats.streams = streams;
  for (int i = 0; i < LT_RX_WINDOW; i++) {
    rx->slots[i].active = false;
  }
}

void lt_rx_reset(lt_rx_t *rx) {
  restart(rx, 0);
}

static void burst_close(lt_rx_t *rx) {
  uint32_t n = rx->cur_burst;
  if (n == 0) {
    return;
  }
  unsigned bin = n <= 4 ? n - 1 : (n <= 8 ? 4 : 5);
  rx->stats.burst_hist[bin]++;
  if (n > rx->stats.burst_max) {
    rx->stats.burst_max = n;
  }
  lt_burst_t burst = {
      .first_frame = rx->cur_first, .frames = n, .end_us = rx->now_us};
  rx->stats.burst_log[rx->stats.bursts % LT_BURST_LOG] = burst;
  rx->stats.bursts++;
  if (n > rx->stats.burst_longest.frames) {
    rx->stats.burst_longest = burst;
  }
  rx->cur_burst = 0;
}

// Before the window moves: the frames lost start at its base.
static void count_lost(lt_rx_t *rx, uint32_t n) {
  if (rx->cur_burst == 0) {
    rx->cur_first = rx->base;
  }
  rx->stats.frames_lost += n;
  rx->cur_burst += n;
  // Kept current, so a burst still running shows in the maximum.
  if (rx->cur_burst > rx->stats.burst_max) {
    rx->stats.burst_max = rx->cur_burst;
  }
}

// Give up on the oldest open frame and move the window on by one.
static void evict(lt_rx_t *rx) {
  lt_rx_slot_t *slot = &rx->slots[rx->base % LT_RX_WINDOW];
  bool mine = slot->active && slot->frame_no == rx->base;
  if (mine && slot->done) {
    burst_close(rx);
  } else {
    if (mine) {
      rx->stats.frames_partial++;
    }
    count_lost(rx, 1);
  }
  slot->active = false;
  rx->base++;
}

static void jitter_add(lt_jitter_t *j, uint32_t rx_delta, uint32_t tx_delta) {
  int32_t d = (int32_t)(rx_delta - tx_delta);
  uint32_t mag = d < 0 ? (uint32_t)(-(int64_t)d) : (uint32_t)d;
  unsigned bin = 0;
  while (bin < LT_JITTER_BINS - 1 && mag >= JITTER_EDGES_US[bin]) {
    bin++;
  }
  j->hist[bin]++;
  if (mag > j->max_us) {
    j->max_us = mag;
  }
}

// A frame is whole. Both clocks wrap and run apart, so the offsets are only
// ever compared by their signed difference.
static void late_add(lt_rx_t *rx, uint32_t frame_us) {
  uint32_t d = rx->now_us - frame_us;
  if (rx->late_n == 0 || (int32_t)(d - rx->late_min_cur) < 0) {
    rx->late_min_cur = d;
  }
  uint32_t ref = rx->late_min_cur;
  if (rx->late_have_prev && (int32_t)(rx->late_min_prev - ref) < 0) {
    ref = rx->late_min_prev;
  }
  uint32_t late = d - ref;
  lt_late_t *l = &rx->stats.lateness;
  if (late > l->max_us) {
    l->max_us = late;
  }
  int bin = 0;
  while (bin < LT_LATE_BINS - 1 && late >= LATE_EDGES_US[bin]) {
    bin++;
  }
  l->hist[bin]++;
  if (++rx->late_n >= LT_LATE_WINDOW) {
    rx->late_min_prev = rx->late_min_cur;
    rx->late_have_prev = true;
    rx->late_n = 0;
  }
}

void lt_rx_packet(lt_rx_t *rx, const uint8_t *pkt, size_t len, uint32_t mac_us,
                  uint32_t cb_us, int8_t rssi) {
  lt_header_t h;
  if (!lt_header_parse(pkt, len, &h)) {
    rx->stats.bad_packets++;
    return;
  }
  lt_rx_stats_t *st = &rx->stats;
  rx->now_us = cb_us;

  if (!rx->started || h.stream_id != st->stream_id) {
    uint32_t bad = st->bad_packets;
    restart(rx, st->streams + 1);
    st->bad_packets = bad;
    rx->started = true;
    rx->base = h.frame_no;
    st->stream_id = h.stream_id;
    st->first_frame_no = h.frame_no;
    st->last_frame_no = h.frame_no;
    st->rssi_min = rssi;
    st->rssi_max = rssi;
  }

  st->packets++;
  st->format = h.format;
  st->copy_count = h.copy_count;
  st->fec_k = h.fec_k;
  st->fec_m = h.fec_m;
  st->rate_mbps = h.rate_mbps;
  st->spacing_ms = h.spacing_ms;
  st->frame_len = h.frame_len;
  st->rssi_sum += rssi;
  if (rssi < st->rssi_min) {
    st->rssi_min = rssi;
  }
  if (rssi > st->rssi_max) {
    st->rssi_max = rssi;
  }

  if (rx->have_prev) {
    uint32_t tx_delta = h.tx_us - rx->prev_tx_us;
    jitter_add(&st->jitter_mac, mac_us - rx->prev_mac_us, tx_delta);
    jitter_add(&st->jitter_cb, cb_us - rx->prev_cb_us, tx_delta);
  }
  rx->have_prev = true;
  rx->prev_tx_us = h.tx_us;
  rx->prev_mac_us = mac_us;
  rx->prev_cb_us = cb_us;

  int32_t ahead = (int32_t)(h.frame_no - rx->base);
  if (ahead < 0) {
    st->late_packets++;
    return;
  }
  if ((int32_t)(h.frame_no - st->last_frame_no) > 0) {
    st->last_frame_no = h.frame_no;
  }
  if (ahead >= LT_RX_WINDOW) {
    uint32_t moves = (uint32_t)ahead - LT_RX_WINDOW + 1;
    uint32_t walked = moves < LT_RX_WINDOW ? moves : LT_RX_WINDOW;
    for (uint32_t i = 0; i < walked; i++) {
      evict(rx);
    }
    // Past the window nothing was ever received: count the rest at once.
    if (moves > walked) {
      count_lost(rx, moves - walked);
      rx->base += moves - walked;
    }
  }

  lt_rx_slot_t *slot = &rx->slots[h.frame_no % LT_RX_WINDOW];
  if (!slot->active || slot->frame_no != h.frame_no) {
    slot->active = true;
    slot->done = false;
    slot->frame_no = h.frame_no;
    slot->frame_len = h.frame_len;
    slot->have = 0;
    slot->max_copy = 0;
    slot->fec_k = h.fec_k;
    slot->got = 0;
  }
  uint16_t bit = (uint16_t)(1U << h.frag_idx);
  if (slot->done || (slot->have & bit) != 0 || slot->frame_len != h.frame_len ||
      slot->fec_k != h.fec_k) {
    st->dup_packets++;
    return;
  }
  if (h.fec_k != 0) {
    // Any k shards will do, so the first k to arrive are the ones kept.
    size_t shard = len - LT_HEADER_SIZE;
    memcpy(slot->data + slot->got * shard, pkt + LT_HEADER_SIZE, shard);
    slot->idx[slot->got++] = h.frag_idx;
    slot->have |= bit;
    if (slot->got < h.fec_k) {
      return;
    }
    slot->done = true;
    const uint8_t *frame = slot->data;
    bool in_order = true;
    for (unsigned i = 0; i < h.fec_k; i++) {
      in_order = in_order && slot->idx[i] == i;
    }
    if (!in_order) {
      // Cannot fail: the shards are k different ones, all in range.
      lt_fec_decode(h.fec_k, slot->idx, slot->data, shard, rx->rebuilt);
      frame = rx->rebuilt;
    }
    if (h.frag_idx == h.fec_k - 1) {
      st->frames_first++;
    } else {
      st->frames_recovered++;
    }
    st->done_at_shard[h.frag_idx]++;
    late_add(rx, h.frame_us);
    if (rx->cb != NULL) {
      rx->cb(rx->ctx, &h, frame, slot->frame_len);
    }
    return;
  }
  memcpy(slot->data + h.frag_off, pkt + LT_HEADER_SIZE, len - LT_HEADER_SIZE);
  slot->have |= bit;
  if (h.copy_idx > slot->max_copy) {
    slot->max_copy = h.copy_idx;
  }
  if (slot->have != (uint16_t)((1U << h.frag_count) - 1)) {
    return;
  }

  slot->done = true;
  if (slot->max_copy == 0) {
    st->frames_first++;
  } else {
    st->frames_recovered++;
  }
  st->done_by_copy[slot->max_copy]++;
  late_add(rx, h.frame_us);
  if (rx->cb != NULL) {
    rx->cb(rx->ctx, &h, slot->data, slot->frame_len);
  }
}

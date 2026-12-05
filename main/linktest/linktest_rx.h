// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "linktest_proto.h"

/**
 * The listener's side of the link test: puts frames back together from the
 * first good copy of each fragment, or from the first shards to arrive when
 * the erasure code is in use, and keeps the loss, burst, jitter and
 * signal-strength counts.
 *
 * No ESP-IDF dependencies.
 */

/** Frames kept open at once; a frame is given up on when it leaves. */
#define LT_RX_WINDOW 8

/** Loss bursts of 1, 2, 3, 4, 5-8 and 9 or more frames in a row. */
#define LT_BURST_BINS 6
/** |jitter| under 0.25, 0.5, 1, 2, 5, 10, 20 and 50 ms, then the rest. */
#define LT_JITTER_BINS 9

/**
 * Lateness of complete frames under 2, 5, 10, 15, 20, 25, 30, 40, 50, 60, 80,
 * 100 and 150 ms, then the rest.
 */
#define LT_LATE_BINS 14
/** Complete frames per window of the lateness reference. */
#define LT_LATE_WINDOW 1024

/** Loss bursts kept with their place and time, newest overwriting oldest. */
#define LT_BURST_LOG 8

typedef struct {
  uint32_t first_frame; /**< first frame number lost */
  uint32_t frames;      /**< how many in a row */
  uint32_t end_us;      /**< callback clock at the packet that ended it */
} lt_burst_t;

typedef struct {
  uint32_t hist[LT_JITTER_BINS];
  uint32_t max_us;
} lt_jitter_t;

typedef struct {
  uint32_t hist[LT_LATE_BINS];
  uint32_t max_us;
} lt_late_t;

typedef struct {
  uint32_t streams; /**< runs seen; the counts below are the latest run's */
  uint16_t stream_id;
  uint8_t format;
  uint8_t copy_count;
  uint8_t fec_k; /**< data and parity shards, 0 and 0 for plain copies */
  uint8_t fec_m;
  uint8_t rate_mbps;
  uint8_t spacing_ms;
  uint16_t frame_len;
  uint32_t first_frame_no;
  uint32_t last_frame_no;

  uint32_t packets;      /**< valid packets of this run */
  uint32_t bad_packets;  /**< not ours, or malformed */
  uint32_t dup_packets;  /**< copies of a fragment already held */
  uint32_t late_packets; /**< for a frame already given up on */

  uint32_t frames_first;     /**< complete from first copies alone */
  uint32_t frames_recovered; /**< complete, needing at least one repeat */
  uint32_t frames_lost;      /**< never completed */
  uint32_t frames_partial;   /**< of those lost, some fragments did arrive */
  /** Complete frames by the latest copy they needed. */
  uint32_t done_by_copy[LT_MAX_COPIES];
  /**
   * With the erasure code: complete frames by the number of the shard that
   * completed them. Entry k-1 is frames that lost nothing; each one further
   * on is one more shard that had to be waited for.
   */
  uint32_t done_at_shard[LT_FEC_MAX_DATA + LT_FEC_MAX_PARITY];

  uint32_t burst_hist[LT_BURST_BINS];
  uint32_t burst_max;
  uint32_t bursts;                    /**< finished bursts of any length */
  lt_burst_t burst_log[LT_BURST_LOG]; /**< burst n is at n % LT_BURST_LOG */
  lt_burst_t burst_longest;

  /** Interarrival jitter against the sender's own send times. */
  lt_jitter_t jitter_mac; /**< by the radio's receive timestamp */
  lt_jitter_t jitter_cb;  /**< by the clock read in the receive callback */

  /**
   * How long after its own time each frame became whole, against the
   * quickest frame of the last one to two windows: what a playout buffer
   * has to cover. The sender's lateness and the wait for repeats are in it;
   * frames never completed are not. The reference follows the two boards'
   * clocks as they drift apart.
   */
  lt_late_t lateness;

  int8_t rssi_min;
  int8_t rssi_max;
  int32_t rssi_sum; /**< over `packets` */
} lt_rx_stats_t;

/** A frame is whole. `h` is the header of the packet that completed it. */
typedef void (*lt_rx_frame_cb_t)(void *ctx, const lt_header_t *h,
                                 const uint8_t *frame, size_t len);

typedef struct {
  uint32_t frame_no;
  uint16_t frame_len;
  uint16_t have;    /**< bit per fragment or shard seen */
  uint8_t max_copy; /**< latest copy used so far */
  uint8_t fec_k;
  uint8_t got;                  /**< shards held, in the order they came */
  uint8_t idx[LT_FEC_MAX_DATA]; /**< and which they are */
  bool active;
  bool done;
  uint8_t data[LT_MAX_SHARDED];
} lt_rx_slot_t;

typedef struct {
  lt_rx_frame_cb_t cb;
  void *ctx;
  bool started;
  uint32_t base; /**< oldest frame number still open */
  uint32_t cur_burst;
  uint32_t cur_first;     /**< first frame of the burst now running */
  uint32_t now_us;        /**< callback clock of the packet in hand */
  uint32_t late_n;        /**< complete frames in the window now filling */
  bool late_have_prev;    /**< a full window came before it */
  uint32_t late_min_cur;  /**< least (arrival - frame time) in this window */
  uint32_t late_min_prev; /**< and in the one before */
  bool have_prev;
  uint32_t prev_tx_us;
  uint32_t prev_mac_us;
  uint32_t prev_cb_us;
  lt_rx_stats_t stats;
  lt_rx_slot_t slots[LT_RX_WINDOW];
  uint8_t rebuilt[LT_MAX_SHARDED]; /**< a frame the erasure code gave back */
} lt_rx_t;

void lt_rx_init(lt_rx_t *rx, lt_rx_frame_cb_t cb, void *ctx);

/** Zero the counts and forget the open frames; the next packet starts over. */
void lt_rx_reset(lt_rx_t *rx);

/**
 * Take one received packet. `mac_us` is the radio's receive timestamp and
 * `cb_us` the clock as the callback ran, both in microseconds.
 */
void lt_rx_packet(lt_rx_t *rx, const uint8_t *pkt, size_t len, uint32_t mac_us,
                  uint32_t cb_us, int8_t rssi);

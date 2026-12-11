// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

/**
 * ESP-NOW link test: the sender, the listener and the AC-3 decode load.
 *
 * Sender: frames come from the USB host (linktest_usb_feed) or from the
 * pattern generator, wait in a small table, and a task woken every
 * millisecond sends each one's copies when they fall due.
 *
 * Listener: the receive callback puts frames back together (linktest_rx.c)
 * and hands whole AC-3 frames to a low-priority task that decodes them with
 * liba52 and throws the output away.
 */

#include "linktest.h"

#include "ac3_frame.h"
#include "iec61937.h"
#include "linktest_player.h"
#include "linktest_proto.h"
#include "linktest_rx.h"
#include "wifi.h"

#include "a52.h"
#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM || \
    CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "esp_console.h"
#define LINKTEST_CONSOLE 1
#endif

static const char *TAG = "linktest";

static const uint8_t BROADCAST[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF,
                                                    0xFF, 0xFF, 0xFF};

// Frames waiting for their copies to go out. The longest wait is four copies
// 30 ms apart, 90 ms, against a new PCM frame every 2 ms at worst.
#define TX_POOL 48
// 48 kHz, 16-bit, one channel.
#define PCM_BYTES_PER_MS 96

#define SENDER_TASK_STACK 6144
#define SENDER_TASK_PRIO  12
#define DECODE_TASK_STACK 8192
#define DECODE_TASK_PRIO  5
#define DECODE_POOL       4
#define AC3_FRAME_US      32000
// A copy the radio has refused for this long is dropped, not sent stale.
// What send_packet() answers when the cap on packets in the driver is
// reached: nothing was handed over, and the packet waits like a refused one.
#define LT_ERR_HELD ESP_ERR_NOT_FINISHED
// The rate a USB host sends at, where the chip can be a USB speaker at all.
#ifdef CONFIG_UAC_SAMPLE_RATE
#define AUDIO_RATE_HZ CONFIG_UAC_SAMPLE_RATE
#else
#define AUDIO_RATE_HZ CONFIG_OUTPUT_SAMPLE_RATE_HZ
#endif
// The USB host silent for this long and its audio starts a new stream.
#define AUDIO_GAP_US 200000
// And for this long, a sender that left its access point joins it again.
#define AUDIO_IDLE_US 30000000
// A packet unconfirmed for this long is taken to be lost to the count.
#define CAP_STUCK_US    500000
#define CHANNEL_MOVE_US 5000000

#if CONFIG_FREERTOS_UNICORE
#define TASK_CORE 0
#else
#define TASK_CORE 1
#endif

// ============================================================================
// Sender state
// ============================================================================

typedef struct {
  bool active;
  uint8_t format;
  uint8_t next_copy;
  uint8_t next_frag; // of next_copy, when the radio refused the rest
  uint8_t copies;
  uint8_t spacing_ms;
  uint8_t fec_k; // data shards, 0 to send copies; next_copy counts shards
  uint8_t fec_m;
  uint16_t len;
  uint32_t frame_no;
  uint32_t frame_us;
  int64_t due_us;
  uint8_t *data; // LT_MAX_FRAME bytes
} tx_rec_t;

// Upper edges, in ms, of the bins that time a packet inside the driver.
#define CONFIRM_BINS 14
static const uint16_t CONFIRM_EDGES_MS[CONFIRM_BINS - 1] = {
    1, 2, 5, 10, 15, 20, 30, 40, 50, 60, 80, 100, 150};

typedef struct {
  uint32_t bursts_other; // IEC 61937 bursts that were not AC-3
  uint32_t ac3_ok;
  uint32_t ac3_crc_fail;
  uint16_t ac3_kbps;
  uint32_t audio_frames; // PCM frames made from the USB host's stream
  uint32_t frames_queued;
  uint32_t frames_sent; // every copy handed over
  uint32_t packets_sent;
  uint32_t send_no_mem;  // esp_now_send had no buffer; tried again later
  uint32_t send_held;    // waited instead, the driver holding tx_cap packets
  uint32_t cap_resync;   // times the count of packets in the driver was reset
  uint32_t inflight_max; // most packets in the driver at once
  uint32_t send_gave_up; // copies abandoned after waiting too long for one
  uint32_t send_err;     // esp_now_send failed some other way
  uint32_t send_cb_ok;
  uint32_t send_cb_fail;
  uint32_t send_cb_rate; // wifi_phy_rate_t the radio last reported using
  uint32_t stalls;       // times the radio stopped confirming packets
  uint32_t overflow;     // frames dropped because the table was full
  uint32_t active_max;
  uint32_t late_max_us;      // longest a copy went out after it fell due
  uint32_t lock_max_us;      // longest esp_now_send held the driver's lock
  uint32_t lock_wait_max_us; // and longest it waited to get it
  // From a packet being accepted to the radio confirming it.
  uint32_t confirm_hist[CONFIRM_BINS];
  uint32_t confirm_max_us;
} tx_counts_t;

static struct {
  SemaphoreHandle_t lock;
  TaskHandle_t task;
  iec61937_t *parser;

  // Settings, as last applied.
  uint8_t copies;
  uint8_t spacing_ms;
  uint8_t rate_mbps;
  uint8_t pcm_slots;
  uint8_t pcm_frame_ms;
  uint16_t pat_bytes;     // frame size for a pattern run, 0 for the PCM size
  uint8_t pat_period_ms;  // and how often one is made
  int32_t pcm_request;    // seconds asked for since the last apply, -1 for none
  esp_err_t rate_err;     // what esp_now_set_peer_rate_config answered
  bool standalone;        // leave the access point for the length of a run
  uint16_t diag_s;        // print the driver's counts this often in a run
  bool tx_lock;           // hold the driver's lock across esp_now_send
  bool tx_raw;            // send through esp_wifi_80211_tx instead
  volatile bool waiting;  // a packet waits for the driver to confirm one
  uint8_t tx_cap;         // most packets left in the driver at once, 0: any
  uint8_t give_up_ms;     // a copy or shard this late is skipped
  uint16_t relay_samples; // pairs in a frame made from the relay link
  uint8_t fec_data;       // erasure code: data shards per frame, 0 for copies
  uint8_t fec_parity;     // and parity shards
  uint8_t run_channel;    // channel to use while off the access point, 0: its
  bool audio;             // relay the USB host's stream as mono PCM frames
  volatile int64_t audio_last_us; // when the host last sent any
  int64_t away_until_us;          // a listener's leave of absence ends then

  // The run.
  uint16_t stream_id;
  uint32_t next_frame_no;
  int64_t run_start_us;
  bool pcm_running;
  int64_t pcm_next_us;
  int64_t pcm_end_us;
  tx_rec_t rec[TX_POOL];
  tx_counts_t n;
} s_tx;

// ============================================================================
// Listener state
// ============================================================================

#define HOLD_US         20000
#define HOLD_LONG_US    40000
#define HOLD_PHASE_BINS 16
// 100 time units of 1024 us: what nearly every access point uses.
#define BEACON_US 102400

typedef struct {
  uint8_t sender[ESP_NOW_ETH_ALEN];
  int64_t first_us;
  int64_t last_us;
  uint32_t ac3_crc_fail;
  uint32_t pattern_fail;
  // The callback's clock less the radio's timestamp: a steady few hundred
  // microseconds if the two are the same clock.
  int32_t cb_lag_min_us;
  int32_t cb_lag_max_us;
  uint32_t decoded;
  uint32_t decode_err;
  uint32_t decode_dropped; // frames that found the decoder's queue full
  uint64_t decode_sum_us;
  uint32_t decode_max_us;
  // Hold-ups: a packet arriving HOLD_US or more later than the sender's own
  // stamps say it should follow the one before. Counted by where in the
  // access point's beacon interval the hold-up began, beacons being at 0.
  bool have_prev;
  int64_t prev_us;
  uint32_t prev_tx_us;
  uint32_t hold_phase[HOLD_PHASE_BINS];
  uint32_t hold_phase_long[HOLD_PHASE_BINS]; // those of HOLD_LONG_US or more
} rx_extra_t;

typedef struct {
  uint8_t idx;
  uint16_t len;
} decode_job_t;

static struct {
  SemaphoreHandle_t lock;
  lt_rx_t *rx;
  rx_extra_t x;
  bool decode;
  QueueHandle_t jobs;
  QueueHandle_t free_bufs;
  uint8_t *bufs[DECODE_POOL];
} s_rx;

static bool s_ready;
// Fed by a Relay-EH radio module (linktest_relay_feed) rather than USB.
static volatile bool s_relay_fed;

static void *alloc_big(size_t size) {
  void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p != NULL ? p : malloc(size);
}

// ============================================================================
// Sender
// ============================================================================

static esp_err_t apply_rate(uint8_t mbps) {
  esp_now_rate_config_t cfg = {.phymode = WIFI_PHY_MODE_11G};
  switch (mbps) {
  case 1:
    cfg.phymode = WIFI_PHY_MODE_11B;
    cfg.rate = WIFI_PHY_RATE_1M_L;
    break;
  case 6:
    cfg.rate = WIFI_PHY_RATE_6M;
    break;
  case 9:
    cfg.rate = WIFI_PHY_RATE_9M;
    break;
  case 12:
    cfg.rate = WIFI_PHY_RATE_12M;
    break;
  case 18:
    cfg.rate = WIFI_PHY_RATE_18M;
    break;
  case 24:
    cfg.rate = WIFI_PHY_RATE_24M;
    break;
  case 36:
    cfg.rate = WIFI_PHY_RATE_36M;
    break;
  case 48:
    cfg.rate = WIFI_PHY_RATE_48M;
    break;
  case 54:
    cfg.rate = WIFI_PHY_RATE_54M;
    break;
  default:
    return ESP_ERR_INVALID_ARG;
  }
  // The raw path has its own rate setting, kept the same. On 5 GHz it has to
  // be told that the rate is an 802.11a one, or the radio falls back to
  // 6 Mbps.
  uint8_t channel = 0;
  wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
  esp_wifi_get_channel(&channel, &second);
  esp_err_t raw;
  if (channel > 14) {
#if CONFIG_SOC_WIFI_SUPPORT_5G
    wifi_tx_rate_config_t raw_cfg = {.phymode = WIFI_PHY_MODE_11A,
                                     .rate = cfg.rate};
    raw = esp_wifi_config_80211_tx(WIFI_IF_STA, &raw_cfg);
    cfg.phymode = WIFI_PHY_MODE_11A;
#else
    raw = ESP_ERR_NOT_SUPPORTED;
#endif
  } else {
    raw = esp_wifi_config_80211_tx_rate(WIFI_IF_STA, cfg.rate);
  }
  if (raw != ESP_OK) {
    ESP_LOGW(TAG, "Raw send rate not set: %s", esp_err_to_name(raw));
  }
  return esp_now_set_peer_rate_config(BROADCAST, &cfg);
}

// Lock held. A new stream id makes every listener start its counts again.
static void new_run(void) {
  uint16_t id;
  do {
    id = (uint16_t)esp_random();
  } while (id == s_tx.stream_id);
  s_tx.stream_id = id;
  s_tx.next_frame_no = 0;
  s_tx.run_start_us = esp_timer_get_time();
  s_tx.pcm_running = false;
  for (int i = 0; i < TX_POOL; i++) {
    s_tx.rec[i].active = false;
  }
  memset(&s_tx.n, 0, sizeof(s_tx.n));
}

// Lock held. NULL, and one more overflow, if every record is in use.
static tx_rec_t *rec_alloc(void) {
  tx_rec_t *found = NULL;
  uint32_t active = 1;
  for (int i = 0; i < TX_POOL; i++) {
    if (s_tx.rec[i].active) {
      active++;
    } else if (found == NULL) {
      found = &s_tx.rec[i];
    }
  }
  if (found == NULL) {
    s_tx.n.overflow++;
    return NULL;
  }
  if (active > s_tx.n.active_max) {
    s_tx.n.active_max = active;
  }
  found->active = true;
  found->next_copy = 0;
  found->next_frag = 0;
  found->copies = s_tx.copies;
  found->spacing_ms = s_tx.spacing_ms;
  found->fec_k = s_tx.fec_data;
  found->fec_m = s_tx.fec_data != 0 ? s_tx.fec_parity : 0;
  found->frame_no = s_tx.next_frame_no++;
  s_tx.n.frames_queued++;
  return found;
}

// The Wi-Fi driver's own lock, a recursive mutex made by esp_wifi_init(). The
// ESP-NOW send path puts its packet on the driver's transmit queue without
// it, while the Wi-Fi task takes packets off under it, so the two can leave
// the queue broken: packets are accepted, never sent and never confirmed
// (esp-idf issues 18682 and 19269). Holding it across the send closes that.
// An internal symbol, so one to check again on every ESP-IDF update.
extern void *g_wifi_global_lock;

// The other way to send (`tx_raw`): the same frame ESP-NOW would put on air,
// built here and handed to esp_wifi_80211_tx(), which takes the driver's lock
// itself. A listener cannot tell the two apart. One frame holds 1500 bytes.
#define RAW_MAX_FRAME 1500
#define RAW_HEAD      32 // MAC header, category, identifier, random value
#define RAW_ELEM_HEAD 7
#define RAW_ELEM_BODY 250
#define RAW_MAX_DATA  (RAW_MAX_FRAME - RAW_HEAD - 6 * RAW_ELEM_HEAD)
_Static_assert(LT_MAX_PACKET <= RAW_MAX_DATA, "a packet must fit a raw frame");

static const uint8_t ESPRESSIF_OUI[3] = {0x18, 0xFE, 0x34};

// Lock held (ours): one frame buffer, used by the sender task only.
static esp_err_t send_raw(const uint8_t *pkt, size_t len) {
  static uint8_t *frame;
  if (len == 0 || len > RAW_MAX_DATA) {
    return ESP_ERR_INVALID_SIZE;
  }
  if (frame == NULL) {
    frame = malloc(RAW_MAX_FRAME);
    if (frame == NULL) {
      return ESP_ERR_NO_MEM;
    }
    // An action frame from us to everyone, vendor-specific, Espressif's.
    memset(frame, 0, RAW_HEAD);
    frame[0] = 0xD0;
    memcpy(frame + 4, BROADCAST, 6);
    esp_wifi_get_mac(WIFI_IF_STA, frame + 10);
    memcpy(frame + 16, BROADCAST, 6);
    frame[24] = 127;
    memcpy(frame + 25, ESPRESSIF_OUI, 3);
  }
  uint32_t random = esp_random();
  memcpy(frame + 28, &random, 4);
  size_t at = RAW_HEAD;
  while (len > 0) {
    size_t n = len > RAW_ELEM_BODY ? RAW_ELEM_BODY : len;
    len -= n;
    frame[at] = 221;
    frame[at + 1] = (uint8_t)(n + 5);
    memcpy(frame + at + 2, ESPRESSIF_OUI, 3);
    frame[at + 5] = 4;
    // Version 2, and bit 4 says another element follows.
    frame[at + 6] = (uint8_t)(2 | (len > 0 ? 0x10 : 0));
    memcpy(frame + at + RAW_ELEM_HEAD, pkt, n);
    pkt += n;
    at += RAW_ELEM_HEAD + n;
  }
  esp_err_t err = esp_wifi_80211_tx(WIFI_IF_STA, frame, (int)at, true);
  if (err == ESP_ERR_NO_MEM) {
    err = ESP_ERR_ESPNOW_NO_MEM;
  }
  return err;
}

// When each packet in the driver was handed over. The driver confirms them
// in the order it took them, so the oldest entry is the one being confirmed.
// The sender task writes the head, the confirmation callback the tail.
#define SENT_RING 64
static uint32_t s_sent_at[SENT_RING];
static volatile uint32_t s_sent_head;
static volatile uint32_t s_sent_tail;

static esp_err_t send_packet_now(const uint8_t *pkt, size_t len);

// Lock held (ours). Send one packet either way, noting when.
static esp_err_t send_packet(const uint8_t *pkt, size_t len) {
  uint32_t head = s_sent_head;
  uint32_t now = (uint32_t)esp_timer_get_time();
  uint32_t inflight = head - s_sent_tail;
  if (s_tx.tx_cap != 0 && inflight >= s_tx.tx_cap) {
    // The driver has enough. What it holds cannot be taken back, so the
    // less it holds while the channel is busy, the less stale audio goes
    // out ahead of fresh when the channel clears.
    if (now - s_sent_at[s_sent_tail % SENT_RING] < CAP_STUCK_US) {
      s_tx.waiting = true;
      return LT_ERR_HELD;
    }
    // Confirmations went missing: start the count again.
    s_sent_tail = head;
    s_tx.n.cap_resync++;
    inflight = 0;
  }
  if (inflight + 1 > s_tx.n.inflight_max) {
    s_tx.n.inflight_max = inflight + 1;
  }
  // Noted first: the confirmation can come before the send call returns.
  s_sent_at[head % SENT_RING] = now;
  s_sent_head = head + 1;
  esp_err_t err = send_packet_now(pkt, len);
  if (err != ESP_OK) {
    s_sent_head = head;
  }
  return err;
}

// Lock held. Whether a send was put off, counting which way.
static bool put_off(esp_err_t err) {
  if (err == ESP_ERR_ESPNOW_NO_MEM) {
    s_tx.n.send_no_mem++;
    return true;
  }
  if (err == LT_ERR_HELD) {
    s_tx.n.send_held++;
    return true;
  }
  return false;
}

// On the Wi-Fi task, for every confirmation.
static void confirm_timed(void) {
  uint32_t tail = s_sent_tail;
  if (tail == s_sent_head) {
    return;
  }
  uint32_t took = (uint32_t)esp_timer_get_time() - s_sent_at[tail % SENT_RING];
  s_sent_tail = tail + 1;
  unsigned bin = 0;
  while (bin < CONFIRM_BINS - 1 && took >= CONFIRM_EDGES_MS[bin] * 1000U) {
    bin++;
  }
  s_tx.n.confirm_hist[bin]++;
  if (took > s_tx.n.confirm_max_us) {
    s_tx.n.confirm_max_us = took;
  }
  // A packet is waiting for this room: no need to wait for the next tick.
  if (s_tx.waiting && s_tx.task != NULL) {
    s_tx.waiting = false;
    xTaskNotifyGive(s_tx.task);
  }
}

// Lock held (ours). esp_now_send(), under the driver's lock when asked for.
static esp_err_t send_packet_now(const uint8_t *pkt, size_t len) {
  if (s_tx.tx_raw) {
    return send_raw(pkt, len);
  }
  void *lock = s_tx.tx_lock ? g_wifi_global_lock : NULL;
  if (lock == NULL) {
    return esp_now_send(BROADCAST, pkt, len);
  }
  int64_t t0 = esp_timer_get_time();
  xSemaphoreTakeRecursive((SemaphoreHandle_t)lock, portMAX_DELAY);
  int64_t t1 = esp_timer_get_time();
  esp_err_t err = esp_now_send(BROADCAST, pkt, len);
  uint32_t held = (uint32_t)(esp_timer_get_time() - t1);
  xSemaphoreGiveRecursive((SemaphoreHandle_t)lock);
  uint32_t waited = (uint32_t)(t1 - t0);
  if (held > s_tx.n.lock_max_us) {
    s_tx.n.lock_max_us = held;
  }
  if (waited > s_tx.n.lock_wait_max_us) {
    s_tx.n.lock_wait_max_us = waited;
  }
  return err;
}

// Lock held. Send the record's next shard: the frame goes once, cut into
// fec_k pieces with fec_m parity pieces after them, `spacing_ms` apart. False
// if the radio has no buffer free: the shard waits for the next tick.
static bool send_shard(tx_rec_t *rec, uint8_t *pkt, int64_t now) {
  unsigned total = (unsigned)rec->fec_k + rec->fec_m;
  size_t shard = lt_fec_shard_len(rec->len, rec->fec_k);
  unsigned i = rec->next_copy;
  uint32_t late = (uint32_t)(now - rec->due_us);
  if (late > s_tx.n.late_max_us) {
    s_tx.n.late_max_us = late;
  }
  if (shard > LT_MAX_FRAG) {
    // Too few shards for a frame this long.
    s_tx.n.send_err++;
    rec->active = false;
    return true;
  }
  if (late > s_tx.give_up_ms * 1000U) {
    s_tx.n.send_gave_up++;
  } else {
    lt_header_t h = {
        .format = rec->format,
        .stream_id = s_tx.stream_id,
        .frag_idx = (uint8_t)i,
        .frag_count = (uint8_t)total,
        .frame_no = rec->frame_no,
        .frame_len = rec->len,
        .fec_k = rec->fec_k,
        .fec_m = rec->fec_m,
        .copy_idx = 0,
        .copy_count = 1,
        .rate_mbps = s_tx.rate_mbps,
        .spacing_ms = rec->spacing_ms,
        .tx_us = (uint32_t)esp_timer_get_time(),
        .frame_us = rec->frame_us,
    };
    lt_header_pack(&h, pkt);
    uint8_t *body = pkt + LT_HEADER_SIZE;
    if (i < rec->fec_k) {
      size_t off = i * shard;
      size_t n = off >= rec->len ? 0 : rec->len - off;
      if (n > shard) {
        n = shard;
      }
      memcpy(body, rec->data + off, n);
      memset(body + n, 0, shard - n);
    } else {
      lt_fec_parity(rec->data, rec->len, rec->fec_k, i - rec->fec_k, body);
    }
    esp_err_t err = send_packet(pkt, LT_HEADER_SIZE + shard);
    if (err == ESP_OK) {
      s_tx.n.packets_sent++;
    } else if (put_off(err)) {
      return false;
    } else {
      s_tx.n.send_err++;
    }
  }
  rec->next_copy++;
  if (rec->next_copy >= total) {
    rec->active = false;
    s_tx.n.frames_sent++;
  } else {
    rec->due_us += (int64_t)rec->spacing_ms * 1000;
  }
  return true;
}

// Lock held. Send the fragments of the record's next copy. False if the
// radio has no buffer free: the rest of the copy waits for the next tick.
static bool send_copy(tx_rec_t *rec, uint8_t *pkt, int64_t now) {
  if (rec->fec_k != 0) {
    return send_shard(rec, pkt, now);
  }
  lt_header_t h = {
      .format = rec->format,
      .stream_id = s_tx.stream_id,
      .frag_count = (uint8_t)lt_frag_count(rec->len),
      .frame_no = rec->frame_no,
      .frame_len = rec->len,
      .copy_idx = rec->next_copy,
      .copy_count = rec->copies,
      .rate_mbps = s_tx.rate_mbps,
      .spacing_ms = rec->spacing_ms,
      .frame_us = rec->frame_us,
  };
  uint32_t late = (uint32_t)(now - rec->due_us);
  if (late > s_tx.n.late_max_us) {
    s_tx.n.late_max_us = late;
  }
  bool give_up = late > s_tx.give_up_ms * 1000U;
  for (unsigned frag = rec->next_frag; frag < h.frag_count && !give_up;
       frag++) {
    size_t off = (size_t)frag * LT_MAX_FRAG;
    size_t n = rec->len - off;
    if (n > LT_MAX_FRAG) {
      n = LT_MAX_FRAG;
    }
    h.frag_idx = (uint8_t)frag;
    h.frag_off = (uint16_t)off;
    h.tx_us = (uint32_t)esp_timer_get_time();
    lt_header_pack(&h, pkt);
    memcpy(pkt + LT_HEADER_SIZE, rec->data + off, n);
    esp_err_t err = send_packet(pkt, LT_HEADER_SIZE + n);
    if (err == ESP_OK) {
      s_tx.n.packets_sent++;
    } else if (put_off(err)) {
      rec->next_frag = (uint8_t)frag;
      return false;
    } else {
      s_tx.n.send_err++;
    }
  }
  if (give_up) {
    s_tx.n.send_gave_up++;
  }
  rec->next_frag = 0;
  rec->next_copy++;
  if (rec->next_copy >= rec->copies) {
    rec->active = false;
    s_tx.n.frames_sent++;
  } else {
    rec->due_us += (int64_t)rec->spacing_ms * 1000;
  }
  return true;
}

// Lock held. Make the pattern frames that have fallen due.
static void pcm_generate(int64_t now) {
  if (!s_tx.pcm_running) {
    return;
  }
  if (now >= s_tx.pcm_end_us) {
    s_tx.pcm_running = false;
    ESP_LOGI(TAG, "PCM run finished: %" PRIu32 " frames", s_tx.next_frame_no);
    return;
  }
  size_t len = (size_t)s_tx.pcm_slots * s_tx.pcm_frame_ms * PCM_BYTES_PER_MS;
  int64_t period_us = (int64_t)s_tx.pcm_frame_ms * 1000;
  if (s_tx.pat_bytes != 0) {
    // Any frame at any pace: 2560 bytes every 32 ms is AC-3 at 640 kbps.
    len = s_tx.pat_bytes;
    period_us = (int64_t)s_tx.pat_period_ms * 1000;
  }
  // Bounded, so a long stall is not answered with a flood.
  for (int i = 0; i < 4 && now >= s_tx.pcm_next_us; i++) {
    tx_rec_t *rec = rec_alloc();
    if (rec != NULL) {
      rec->format = LT_FORMAT_PATTERN;
      rec->len = (uint16_t)len;
      rec->frame_us = (uint32_t)s_tx.pcm_next_us;
      rec->due_us = s_tx.pcm_next_us;
      lt_pattern_fill(rec->data, len, rec->frame_no);
    }
    s_tx.pcm_next_us += period_us;
  }
}

static void watch_radio(int64_t now);

static void sender_task(void *arg) {
  (void)arg;
  uint8_t *pkt = malloc(LT_MAX_PACKET);
  if (pkt == NULL) {
    ESP_LOGE(TAG, "No memory for the sender's packet");
    vTaskDelete(NULL);
    return;
  }
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    xSemaphoreTake(s_tx.lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    pcm_generate(now);
    bool full = false;
    for (int i = 0; i < TX_POOL && !full; i++) {
      tx_rec_t *rec = &s_tx.rec[i];
      // A spacing of zero sends the copies back to back.
      while (rec->active && rec->due_us <= now) {
        if (!send_copy(rec, pkt, now)) {
          full = true;
          break;
        }
      }
    }
    xSemaphoreGive(s_tx.lock);
    watch_radio(now);
  }
}

static void tick_cb(void *arg) {
  (void)arg;
  if (s_tx.task != NULL) {
    xTaskNotifyGive(s_tx.task);
  }
}

static void on_sent(const esp_now_send_info_t *info,
                    esp_now_send_status_t status) {
  // Lone counters, written here only.
  if (status == ESP_NOW_SEND_SUCCESS) {
    s_tx.n.send_cb_ok++;
  } else {
    s_tx.n.send_cb_fail++;
  }
  if (info != NULL) {
    s_tx.n.send_cb_rate = (uint32_t)info->rate;
  }
  confirm_timed();
}

// The raw path's confirmations: the driver reports those separately.
static void on_raw_sent(const esp_80211_tx_info_t *info) {
  if (info->tx_status == WIFI_SEND_SUCCESS) {
    s_tx.n.send_cb_ok++;
  } else {
    s_tx.n.send_cb_fail++;
  }
  s_tx.n.send_cb_rate = (uint32_t)info->rate;
  confirm_timed();
}

// Once a second on the sender task, lock not held. With `standalone` set the
// board leaves its access point while a run lasts, staying on the channel it
// was on, and joins again afterwards: nothing then makes the radio serve the
// access point during the run.
static void go_standalone(bool running) {
  static bool away;
  static bool had_ap;
  static uint8_t home_channel;
  // A board relaying audio stays away while its host keeps playing.
  int64_t now = esp_timer_get_time();
  bool relaying = (s_tx.audio || s_relay_fed) && s_tx.audio_last_us != 0 &&
                  now - s_tx.audio_last_us < AUDIO_IDLE_US;
  bool want =
      ((running || relaying) && s_tx.standalone) || now < s_tx.away_until_us;
  if (want && !away) {
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&home_channel, &second);
    if (s_tx.run_channel != 0) {
      // The check below moves the radio there once it has let go.
      home_channel = s_tx.run_channel;
    }
    wifi_hold_offline(true);
    // A board with no network stored runs its own access point for setting
    // one up, and that keeps the radio on its channel.
    wifi_mode_t mode = WIFI_MODE_STA;
    had_ap = esp_wifi_get_mode(&mode) == ESP_OK && mode == WIFI_MODE_APSTA;
    if (had_ap) {
      esp_wifi_set_mode(WIFI_MODE_STA);
    }
    ESP_LOGI(TAG, "Left the access point, to be on channel %u", home_channel);
  } else if (!want && away) {
    if (had_ap) {
      esp_wifi_set_mode(WIFI_MODE_APSTA);
    }
    wifi_hold_offline(false);
    ESP_LOGI(TAG, "Joining the access point again");
  } else if (away && !wifi_is_connected()) {
    uint8_t channel = 0;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&channel, &second);
    if (channel != home_channel) {
      ESP_LOGW(TAG, "Channel moved to %u, back to %u (%s)", channel,
               home_channel,
               esp_err_to_name(
                   esp_wifi_set_channel(home_channel, WIFI_SECOND_CHAN_NONE)));
      // The rate is set for a band, so again on the new channel.
      s_tx.rate_err = apply_rate(s_tx.rate_mbps);
    }
  }
  away = want;
}

// The driver's own counts, printed from a task that may be kept waiting by
// the console without holding the sender up.
static void diag_task(void *arg) {
  (void)arg;
  int waited = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    uint16_t every = s_tx.diag_s;
    if (every == 0 || !s_tx.pcm_running) {
      waited = 0;
    } else if (++waited >= every) {
      waited = 0;
      esp_wifi_statis_dump(WIFI_STATIS_ALL);
    }
  }
}

// Once a second on the sender task, lock not held. The radio has been seen
// to stop sending and receiving while everything else carries on; this
// catches the moment and prints what the driver knows.
static void watch_radio(int64_t now) {
  static int64_t next_us;
  static uint32_t last_handed;
  static uint32_t last_confirmed;
  static bool stalled;
  static int stalled_s;
  static int quiet_s;
  if (now < next_us) {
    return;
  }
  next_us = now + 1000000;

  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  tx_counts_t n = s_tx.n;
  bool running = s_tx.pcm_running;
  xSemaphoreGive(s_tx.lock);
  uint32_t handed = n.packets_sent + n.send_no_mem + n.send_held;
  uint32_t confirmed = n.send_cb_ok + n.send_cb_fail;
  bool trying = handed != last_handed;
  bool moving = confirmed != last_confirmed;
  // A new run zeroes the counts, which looks like movement: harmless.
  last_handed = handed;
  last_confirmed = confirmed;

  go_standalone(running);
  linktest_player_tick();
  if (running && ++quiet_s >= 5) {
    quiet_s = 0;
    uint8_t ch = 0;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&ch, &sec);
    ESP_LOGI(TAG,
             "sent %" PRIu32 " confirmed %" PRIu32 " failed %" PRIu32
             " no_mem %" PRIu32 " gave_up %" PRIu32 " rate %" PRIu32
             " frame %" PRIu32 " ch %u %s",
             n.packets_sent, n.send_cb_ok, n.send_cb_fail, n.send_no_mem,
             n.send_gave_up, n.send_cb_rate, s_tx.next_frame_no, ch,
             wifi_is_connected() ? "joined" : "alone");
  }
  if (!trying || moving) {
    if (stalled && moving) {
      ESP_LOGW(TAG, "Radio is confirming packets again after %d s", stalled_s);
    }
    stalled = false;
    return;
  }
  if (stalled) {
    // Try to free it, gentlest first, to learn what does. wifi.c reconnects
    // by itself after a disconnect and after a restart.
    stalled_s++;
    if (stalled_s == 2) {
      ESP_LOGW(TAG, "Still stalled: disconnecting from the access point (%s)",
               esp_err_to_name(esp_wifi_disconnect()));
    } else if (stalled_s == 10) {
      esp_err_t stop = esp_wifi_stop();
      esp_err_t start = esp_wifi_start();
      ESP_LOGW(TAG, "Still stalled: restarted Wi-Fi (stop %s, start %s)",
               esp_err_to_name(stop), esp_err_to_name(start));
    } else if (stalled_s == 30) {
      ESP_LOGE(TAG, "Radio did not recover");
    }
    return;
  }
  stalled = true;
  stalled_s = 0;
  s_tx.n.stalls++;
  uint8_t channel = 0;
  wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
  esp_wifi_get_channel(&channel, &second);
  ESP_LOGE(TAG,
           "RADIO STALL: sent %" PRIu32 " confirmed %" PRIu32 " failed %" PRIu32
           " no_mem %" PRIu32 " gave_up %" PRIu32 ", channel %u, wifi %s",
           n.packets_sent, n.send_cb_ok, n.send_cb_fail, n.send_no_mem,
           n.send_gave_up, channel,
           wifi_is_connected() ? "connected" : "not connected");
  esp_wifi_statis_dump(WIFI_STATIS_ALL);
}

// From iec61937_feed(), on the USB speaker task.
static void on_burst(void *ctx, uint8_t type, const uint8_t *payload,
                     size_t len, uint64_t offset) {
  (void)ctx;
  (void)offset;
  int64_t now = esp_timer_get_time();
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  ac3_frame_info_t info;
  if (type != IEC61937_TYPE_AC3) {
    s_tx.n.bursts_other++;
  } else if (!ac3_frame_check(payload, len) ||
             !ac3_frame_parse(payload, len, &info)) {
    // The host is not bit-exact, or USB dropped part of the burst.
    s_tx.n.ac3_crc_fail++;
  } else {
    s_tx.n.ac3_ok++;
    s_tx.n.ac3_kbps = info.bitrate_kbps;
    tx_rec_t *rec = s_tx.pcm_running ? NULL : rec_alloc();
    if (rec != NULL) {
      rec->format = LT_FORMAT_AC3;
      rec->len = (uint16_t)len;
      rec->frame_us = (uint32_t)now;
      rec->due_us = now;
      memcpy(rec->data, payload, len);
    }
  }
  xSemaphoreGive(s_tx.lock);
}

// The host's stereo stream as mono PCM frames (`audio`), on the USB speaker
// task. The frames hold as many samples as an AC-3 frame and go out like one.
static void audio_feed(const uint8_t *data, size_t len, int64_t now) {
  static uint8_t frame[LT_PCM_FRAME];
  static size_t samples;
  static int64_t last_us;
  static uint16_t stream_id;
  bool fresh = now - last_us > AUDIO_GAP_US;
  last_us = now;
  s_tx.audio_last_us = now;
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  if (fresh || stream_id != s_tx.stream_id) {
    // Listeners place the samples by when they arrive, which a pause in
    // the stream breaks: after one, they are told to start over.
    if (fresh) {
      new_run();
    }
    stream_id = s_tx.stream_id;
    samples = 0;
  }
  xSemaphoreGive(s_tx.lock);
  for (size_t i = 0; i + 4 <= len; i += 4) {
    int32_t left = (int16_t)(data[i] | (data[i + 1] << 8));
    int32_t right = (int16_t)(data[i + 2] | (data[i + 3] << 8));
    int32_t mono = (left + right) / 2;
    uint8_t *out = frame + LT_PCM_HEAD + samples * 2;
    out[0] = (uint8_t)mono;
    out[1] = (uint8_t)(mono >> 8);
    if (++samples < LT_PCM_SAMPLES) {
      continue;
    }
    samples = 0;
    xSemaphoreTake(s_tx.lock, portMAX_DELAY);
    tx_rec_t *rec = s_tx.pcm_running ? NULL : rec_alloc();
    if (rec != NULL) {
      // The frame's number is its place in the stream for the listeners.
      lt_pcm_head_t head = {.rate_hz = AUDIO_RATE_HZ,
                            .pos = rec->frame_no * LT_PCM_SAMPLES,
                            .gain_q15 = 32768};
      lt_pcm_head_pack(&head, frame);
      rec->format = LT_FORMAT_PCM;
      rec->len = LT_PCM_FRAME;
      rec->frame_us = (uint32_t)now;
      rec->due_us = now;
      memcpy(rec->data, frame, LT_PCM_FRAME);
      s_tx.n.audio_frames++;
    } else if (!s_tx.pcm_running) {
      // The table is full: these samples are gone, but keep their place.
      s_tx.next_frame_no++;
    }
    xSemaphoreGive(s_tx.lock);
  }
}

void linktest_usb_feed(const uint8_t *data, size_t len) {
  if (!s_ready) {
    return;
  }
  if (s_tx.audio) {
    audio_feed(data, len, esp_timer_get_time());
  } else {
    iec61937_feed(s_tx.parser, data, len);
  }
}

// A Relay-EH radio module's input (CONFIG_RELAY_LINK_RADIO): what the main
// module sends over the serial link, 16-bit stereo, re-cut into frames of
// LT_PCM_SAMPLES pairs and sent stereo (LT_FORMAT_PCM2) like the USB host's
// audio. Called from the link's receive task.
void linktest_relay_feed(const uint8_t *pairs, size_t frames, uint32_t rate_hz,
                         uint32_t gain_q15, uint16_t link_stream) {
  static uint8_t frame[LT_PCM_HEAD + LT_PCM_SAMPLES * 4];
  static size_t have;
  static int64_t last_us;
  static uint16_t stream_id, last_link_stream, last_len;
  static uint32_t last_rate;
  if (!s_ready) {
    return;
  }
  // Shorter frames wait less to fill: 512 pairs is 11.6 ms at 44.1 kHz.
  const uint16_t frame_pairs = s_tx.relay_samples;
  int64_t now = esp_timer_get_time();
  bool fresh = now - last_us > AUDIO_GAP_US ||
               link_stream != last_link_stream || rate_hz != last_rate ||
               frame_pairs != last_len;
  last_len = frame_pairs;
  last_us = now;
  last_link_stream = link_stream;
  last_rate = rate_hz;
  s_relay_fed = true;
  s_tx.audio_last_us = now;
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  if (fresh || stream_id != s_tx.stream_id) {
    if (fresh) {
      new_run();
    }
    stream_id = s_tx.stream_id;
    have = 0;
  }
  xSemaphoreGive(s_tx.lock);
  while (frames > 0) {
    size_t take = frame_pairs - have;
    if (take > frames) {
      take = frames;
    }
    memcpy(frame + LT_PCM_HEAD + have * 4, pairs, take * 4);
    pairs += take * 4;
    frames -= take;
    have += take;
    if (have < frame_pairs) {
      break;
    }
    have = 0;
    xSemaphoreTake(s_tx.lock, portMAX_DELAY);
    tx_rec_t *rec = s_tx.pcm_running ? NULL : rec_alloc();
    if (rec != NULL) {
      lt_pcm_head_t head = {.rate_hz = rate_hz,
                            .pos = rec->frame_no * frame_pairs,
                            .gain_q15 = gain_q15};
      lt_pcm_head_pack(&head, frame);
      rec->format = LT_FORMAT_PCM2;
      rec->len = (uint16_t)(LT_PCM_HEAD + frame_pairs * 4);
      rec->frame_us = (uint32_t)now;
      rec->due_us = now;
      memcpy(rec->data, frame, rec->len);
      s_tx.n.audio_frames++;
    } else if (!s_tx.pcm_running) {
      s_tx.next_frame_no++;
    }
    xSemaphoreGive(s_tx.lock);
  }
}

// A few of the sender's counts, small enough for the radio module's status
// frame over the serial link.
void linktest_sender_summary(cJSON *o) {
  tx_counts_t n;
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  n = s_tx.n;
  uint16_t id = s_tx.stream_id;
  uint32_t next = s_tx.next_frame_no;
  xSemaphoreGive(s_tx.lock);
  uint8_t ch = 0;
  wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
  esp_wifi_get_channel(&ch, &sec);
  cJSON_AddNumberToObject(o, "stream", id);
  cJSON_AddNumberToObject(o, "channel", ch);
  cJSON_AddBoolToObject(o, "joined", wifi_is_connected());
  cJSON_AddNumberToObject(o, "frames_made", n.audio_frames);
  cJSON_AddNumberToObject(o, "frame_no", next);
  cJSON_AddNumberToObject(o, "frames_sent", n.frames_sent);
  cJSON_AddNumberToObject(o, "overflow", n.overflow);
  cJSON_AddNumberToObject(o, "packets", n.packets_sent);
  cJSON_AddNumberToObject(o, "confirmed", n.send_cb_ok);
  cJSON_AddNumberToObject(o, "failed", n.send_cb_fail);
  cJSON_AddNumberToObject(o, "no_mem", n.send_no_mem);
  cJSON_AddNumberToObject(o, "held", n.send_held);
  cJSON_AddNumberToObject(o, "gave_up", n.send_gave_up);
  cJSON_AddNumberToObject(o, "send_err", n.send_err);
  cJSON_AddNumberToObject(o, "stalls", n.stalls);
  cJSON_AddNumberToObject(o, "late_max_us", n.late_max_us);
  cJSON_AddNumberToObject(o, "confirm_max_us", n.confirm_max_us);
  cJSON_AddNumberToObject(o, "inflight_max", n.inflight_max);
}

// ============================================================================
// Listener
// ============================================================================

// From lt_rx_packet(), on the Wi-Fi task with the listener's lock held.
static void on_frame(void *ctx, const lt_header_t *h, const uint8_t *frame,
                     size_t len) {
  (void)ctx;
  if (h->format == LT_FORMAT_PATTERN) {
    if (!lt_pattern_check(frame, len, h->frame_no)) {
      s_rx.x.pattern_fail++;
    }
    return;
  }
  if (h->format == LT_FORMAT_PCM || h->format == LT_FORMAT_PCM2) {
    linktest_player_frame(h, frame, len);
    return;
  }
  if (h->format != LT_FORMAT_AC3) {
    return;
  }
  if (!ac3_frame_check(frame, len)) {
    s_rx.x.ac3_crc_fail++;
    return;
  }
  if (!s_rx.decode) {
    return;
  }
  decode_job_t job = {.len = (uint16_t)len};
  if (xQueueReceive(s_rx.free_bufs, &job.idx, 0) != pdTRUE) {
    s_rx.x.decode_dropped++;
    return;
  }
  memcpy(s_rx.bufs[job.idx], frame, len);
  xQueueSend(s_rx.jobs, &job, 0);
}

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data,
                    int len) {
  int64_t now = esp_timer_get_time();
  if (len <= 0) {
    return;
  }
  uint32_t mac_us = info->rx_ctrl->timestamp;
  int8_t rssi = (int8_t)info->rx_ctrl->rssi;

  xSemaphoreTake(s_rx.lock, portMAX_DELAY);
  lt_header_t h;
  bool ours = lt_header_parse(data, (size_t)len, &h);
  // Before the packet is counted, as it may complete a frame by itself.
  if (ours && (!s_rx.rx->started || h.stream_id != s_rx.rx->stats.stream_id)) {
    memset(&s_rx.x, 0, sizeof(s_rx.x));
    memcpy(s_rx.x.sender, info->src_addr, ESP_NOW_ETH_ALEN);
    s_rx.x.first_us = now;
    s_rx.x.cb_lag_min_us = INT32_MAX;
    s_rx.x.cb_lag_max_us = INT32_MIN;
  }
  if (ours) {
    int32_t lag = (int32_t)((uint32_t)now - mac_us);
    if (lag < s_rx.x.cb_lag_min_us) {
      s_rx.x.cb_lag_min_us = lag;
    }
    if (lag > s_rx.x.cb_lag_max_us) {
      s_rx.x.cb_lag_max_us = lag;
    }
    s_rx.x.last_us = now;
    int64_t gap = now - s_rx.x.prev_us;
    int64_t excess = gap - (int32_t)(h.tx_us - s_rx.x.prev_tx_us);
    if (s_rx.x.have_prev && excess >= HOLD_US) {
      // This board's copy of the access point's clock, back at the packet
      // before the gap: the last thing sent before the hold-up.
      int64_t began = esp_wifi_get_tsf_time(WIFI_IF_STA) - gap;
      unsigned bin = (unsigned)((began % BEACON_US + BEACON_US) % BEACON_US *
                                HOLD_PHASE_BINS / BEACON_US);
      s_rx.x.hold_phase[bin]++;
      if (excess >= HOLD_LONG_US) {
        s_rx.x.hold_phase_long[bin]++;
      }
    }
    s_rx.x.have_prev = true;
    s_rx.x.prev_us = now;
    s_rx.x.prev_tx_us = h.tx_us;
    if ((h.format == LT_FORMAT_PCM || h.format == LT_FORMAT_PCM2) &&
        h.frame_len > LT_PCM_HEAD) {
      // The radio stamps arrivals with a clock of its own, a steady way off
      // this one: the quickest callback so far stands for the difference.
      linktest_player_packet(&h, now - (lag - s_rx.x.cb_lag_min_us));
    }
  }
  lt_rx_packet(s_rx.rx, data, (size_t)len, mac_us, (uint32_t)now, rssi);
  xSemaphoreGive(s_rx.lock);
}

// Decode one frame to 5.1 and discard it. False if liba52 refuses it.
static bool decode_frame(a52_state_t *state, uint8_t *buf, size_t len) {
  int flags = 0;
  int sample_rate = 0;
  int bit_rate = 0;
  if (a52_syncinfo(buf, &flags, &sample_rate, &bit_rate) != (int)len) {
    return false;
  }
  // Every channel, as the subwoofer needs for its bass sum.
  flags = A52_3F2R | A52_LFE | A52_ADJUST_LEVEL;
  sample_t level = 1;
  if (a52_frame(state, buf, &flags, &level, 0) != 0) {
    return false;
  }
  for (int block = 0; block < 6; block++) {
    if (a52_block(state) != 0) {
      return false;
    }
  }
  return true;
}

static void decode_task(void *arg) {
  (void)arg;
  a52_state_t *state = a52_init(0);
  if (state == NULL) {
    ESP_LOGE(TAG, "No memory for the AC-3 decoder");
    vTaskDelete(NULL);
    return;
  }
  for (;;) {
    decode_job_t job;
    xQueueReceive(s_rx.jobs, &job, portMAX_DELAY);
    // Wall time, so it includes whatever pre-empted the decode: the load a
    // speaker would see with its radio running.
    int64_t start = esp_timer_get_time();
    bool ok = decode_frame(state, s_rx.bufs[job.idx], job.len);
    uint32_t took = (uint32_t)(esp_timer_get_time() - start);
    xQueueSend(s_rx.free_bufs, &job.idx, 0);

    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    if (ok) {
      s_rx.x.decoded++;
      s_rx.x.decode_sum_us += took;
      if (took > s_rx.x.decode_max_us) {
        s_rx.x.decode_max_us = took;
      }
    } else {
      s_rx.x.decode_err++;
    }
    xSemaphoreGive(s_rx.lock);
  }
}

// ============================================================================
// Settings
// ============================================================================

// 2.4 GHz, or 5 GHz on a chip that has it; the radio refuses what it cannot
// use.
static bool channel_ok(int channel) {
  return (channel >= 1 && channel <= 13) || (channel >= 36 && channel <= 177);
}

esp_err_t linktest_set(const char *key, int value) {
  if (!s_ready) {
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = ESP_OK;
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  if (strcmp(key, "copies") == 0) {
    if (value >= 1 && value <= LT_MAX_COPIES) {
      s_tx.copies = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "spacing_ms") == 0) {
    if (value >= 0 && value <= 30) {
      s_tx.spacing_ms = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "rate") == 0) {
    err = value >= 1 && value <= 54 ? apply_rate((uint8_t)value)
                                    : ESP_ERR_INVALID_ARG;
    if (err != ESP_ERR_INVALID_ARG) {
      // Kept even when the radio refuses, so the status shows what it said.
      s_tx.rate_mbps = (uint8_t)value;
      s_tx.rate_err = err;
    }
  } else if (strcmp(key, "pcm_slots") == 0) {
    if (value >= 1 && value <= 6) {
      s_tx.pcm_slots = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "pcm_frame_ms") == 0) {
    if (value >= 2 && value <= 5) {
      s_tx.pcm_frame_ms = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "pat_bytes") == 0) {
    if (value >= 0 && value <= LT_MAX_FRAME) {
      s_tx.pat_bytes = (uint16_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "pat_period_ms") == 0) {
    if (value >= 2 && value <= 100) {
      s_tx.pat_period_ms = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "pcm_seconds") == 0) {
    if (value >= 0 && value <= 86400) {
      s_tx.pcm_request = value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "channel") == 0) {
    err = channel_ok(value)
              ? esp_wifi_set_channel((uint8_t)value, WIFI_SECOND_CHAN_NONE)
              : ESP_ERR_INVALID_ARG;
  } else if (strcmp(key, "standalone") == 0) {
    s_tx.standalone = value != 0;
  } else if (strcmp(key, "tx_lock") == 0) {
    s_tx.tx_lock = value != 0;
  } else if (strcmp(key, "tx_raw") == 0) {
    s_tx.tx_raw = value != 0;
  } else if (strcmp(key, "tx_cap") == 0) {
    if (value >= 0 && value <= 32) {
      s_tx.tx_cap = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "give_up_ms") == 0) {
    if (value >= 1 && value <= 200) {
      s_tx.give_up_ms = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "relay_samples") == 0) {
    if (value == 512 || value == 1024 || value == LT_PCM_SAMPLES) {
      s_tx.relay_samples = (uint16_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "fec_data") == 0) {
    if (value >= 0 && value <= LT_FEC_MAX_DATA) {
      s_tx.fec_data = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "fec_parity") == 0) {
    if (value >= 0 && value <= LT_FEC_MAX_PARITY) {
      s_tx.fec_parity = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "run_channel") == 0) {
    if (value == 0 || channel_ok(value)) {
      s_tx.run_channel = (uint8_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "away_s") == 0) {
    if (value >= 0 && value <= 86400) {
      s_tx.away_until_us = esp_timer_get_time() + (int64_t)value * 1000000;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "country") == 0) {
    // Fixed, not taken from whatever access point is heard.
    static const char *const CODES[] = {"01", "CA", "US"};
    err = value >= 0 && value <= 2
              ? esp_wifi_set_country_code(CODES[value], false)
              : ESP_ERR_INVALID_ARG;
  } else if (strcmp(key, "tx_power") == 0) {
    err = value >= 8 && value <= 84 ? esp_wifi_set_max_tx_power((int8_t)value)
                                    : ESP_ERR_INVALID_ARG;
  } else if (strcmp(key, "audio") == 0) {
    s_tx.audio = value != 0;
  } else if (strcmp(key, "play") == 0) {
    linktest_player_set_play(value != 0);
  } else if (strcmp(key, "play_ms") == 0) {
    if (value >= 40 && value <= 500) {
      linktest_player_set_delay_ms(value);
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "diag_s") == 0) {
    if (value >= 0 && value <= 3600) {
      s_tx.diag_s = (uint16_t)value;
    } else {
      err = ESP_ERR_INVALID_ARG;
    }
  } else if (strcmp(key, "decode") == 0) {
    s_rx.decode = value != 0;
  } else if (strcmp(key, "reset") == 0) {
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    lt_rx_reset(s_rx.rx);
    memset(&s_rx.x, 0, sizeof(s_rx.x));
    xSemaphoreGive(s_rx.lock);
  } else {
    err = ESP_ERR_NOT_FOUND;
  }
  xSemaphoreGive(s_tx.lock);
  return err;
}

void linktest_apply(void) {
  if (!s_ready) {
    return;
  }
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  new_run();
  if (s_tx.pcm_request > 0) {
    s_tx.pcm_running = true;
    s_tx.pcm_next_us = s_tx.run_start_us;
    s_tx.pcm_end_us = s_tx.run_start_us + (int64_t)s_tx.pcm_request * 1000000;
    if (s_tx.standalone && s_tx.run_channel != 0) {
      // Nothing goes out until the radio has had time to change channel.
      s_tx.pcm_next_us += CHANNEL_MOVE_US;
      s_tx.pcm_end_us += CHANNEL_MOVE_US;
    }
    if (s_tx.pat_bytes != 0) {
      ESP_LOGI(TAG, "Pattern run: %u bytes every %u ms, %" PRId32 " s",
               s_tx.pat_bytes, s_tx.pat_period_ms, s_tx.pcm_request);
    } else {
      ESP_LOGI(TAG, "PCM run: %u slots, %u ms frames, %" PRId32 " s",
               s_tx.pcm_slots, s_tx.pcm_frame_ms, s_tx.pcm_request);
    }
  }
  s_tx.pcm_request = -1;
  ESP_LOGI(TAG, "Run %04x: %u copies %u ms apart at %u Mbps (%s)",
           s_tx.stream_id, s_tx.copies, s_tx.spacing_ms, s_tx.rate_mbps,
           esp_err_to_name(s_tx.rate_err));
  xSemaphoreGive(s_tx.lock);
}

// ============================================================================
// Status
// ============================================================================

static void add_hist(cJSON *obj, const char *name, const uint32_t *hist,
                     int bins) {
  cJSON *arr = cJSON_AddArrayToObject(obj, name);
  for (int i = 0; i < bins; i++) {
    cJSON_AddItemToArray(arr, cJSON_CreateNumber(hist[i]));
  }
}

static void add_burst(cJSON *arr, const lt_burst_t *b, uint32_t now_us) {
  cJSON *o = cJSON_CreateObject();
  cJSON_AddNumberToObject(o, "first_frame", b->first_frame);
  cJSON_AddNumberToObject(o, "frames", b->frames);
  // Wraps after 71 minutes.
  cJSON_AddNumberToObject(o, "ago_s", (double)(now_us - b->end_us) / 1e6);
  cJSON_AddItemToArray(arr, o);
}

static void add_jitter(cJSON *obj, const char *name, const lt_jitter_t *j) {
  cJSON *o = cJSON_AddObjectToObject(obj, name);
  add_hist(o, "hist", j->hist, LT_JITTER_BINS);
  cJSON_AddNumberToObject(o, "max_us", j->max_us);
}

static void add_sender(cJSON *root) {
  xSemaphoreTake(s_tx.lock, portMAX_DELAY);
  tx_counts_t n = s_tx.n;
  cJSON *o = cJSON_AddObjectToObject(root, "sender");
  char id[8];
  snprintf(id, sizeof(id), "%04x", s_tx.stream_id);
  cJSON_AddStringToObject(o, "stream_id", id);
  cJSON_AddNumberToObject(o, "copies", s_tx.copies);
  cJSON_AddNumberToObject(o, "spacing_ms", s_tx.spacing_ms);
  cJSON_AddNumberToObject(o, "rate", s_tx.rate_mbps);
  cJSON_AddStringToObject(o, "rate_result", esp_err_to_name(s_tx.rate_err));
  cJSON_AddNumberToObject(o, "pcm_slots", s_tx.pcm_slots);
  cJSON_AddNumberToObject(o, "pcm_frame_ms", s_tx.pcm_frame_ms);
  cJSON_AddNumberToObject(o, "pat_bytes", s_tx.pat_bytes);
  cJSON_AddNumberToObject(o, "pat_period_ms", s_tx.pat_period_ms);
  cJSON_AddBoolToObject(o, "pcm_running", s_tx.pcm_running);
  cJSON_AddNumberToObject(o, "run_s",
                          (double)(esp_timer_get_time() - s_tx.run_start_us) /
                              1000000.0);
  cJSON_AddNumberToObject(o, "usb_bursts", s_tx.parser->bursts);
  cJSON_AddNumberToObject(o, "usb_oversized", s_tx.parser->oversized);
  xSemaphoreGive(s_tx.lock);

  cJSON_AddNumberToObject(o, "usb_other", n.bursts_other);
  cJSON_AddNumberToObject(o, "ac3_ok", n.ac3_ok);
  cJSON_AddNumberToObject(o, "ac3_crc_fail", n.ac3_crc_fail);
  cJSON_AddNumberToObject(o, "ac3_kbps", n.ac3_kbps);
  cJSON_AddNumberToObject(o, "frames_queued", n.frames_queued);
  cJSON_AddNumberToObject(o, "frames_sent", n.frames_sent);
  cJSON_AddNumberToObject(o, "packets_sent", n.packets_sent);
  cJSON_AddNumberToObject(o, "send_no_mem", n.send_no_mem);
  cJSON_AddNumberToObject(o, "send_held", n.send_held);
  cJSON_AddNumberToObject(o, "cap_resync", n.cap_resync);
  cJSON_AddNumberToObject(o, "inflight_max", n.inflight_max);
  cJSON_AddNumberToObject(o, "tx_cap", s_tx.tx_cap);
  cJSON_AddNumberToObject(o, "give_up_ms", s_tx.give_up_ms);
  cJSON_AddNumberToObject(o, "send_gave_up", n.send_gave_up);
  cJSON_AddNumberToObject(o, "send_err", n.send_err);
  cJSON_AddNumberToObject(o, "send_cb_ok", n.send_cb_ok);
  cJSON_AddNumberToObject(o, "send_cb_fail", n.send_cb_fail);
  cJSON_AddNumberToObject(o, "send_cb_rate", n.send_cb_rate);
  cJSON_AddNumberToObject(o, "stalls", n.stalls);
  cJSON_AddNumberToObject(o, "overflow", n.overflow);
  cJSON_AddNumberToObject(o, "active_max", n.active_max);
  cJSON_AddNumberToObject(o, "late_max_us", n.late_max_us);
  cJSON_AddNumberToObject(o, "tx_lock", s_tx.tx_lock);
  cJSON_AddNumberToObject(o, "tx_raw", s_tx.tx_raw);
  cJSON_AddNumberToObject(o, "relay_samples", s_tx.relay_samples);
  cJSON_AddNumberToObject(o, "fec_data", s_tx.fec_data);
  cJSON_AddNumberToObject(o, "fec_parity", s_tx.fec_parity);
  cJSON_AddNumberToObject(o, "run_channel", s_tx.run_channel);
  cJSON_AddBoolToObject(o, "audio", s_tx.audio);
  cJSON_AddNumberToObject(o, "audio_frames", n.audio_frames);
  cJSON_AddNumberToObject(o, "lock_max_us", n.lock_max_us);
  cJSON_AddNumberToObject(o, "lock_wait_max_us", n.lock_wait_max_us);
  cJSON *confirm = cJSON_AddObjectToObject(o, "confirm");
  add_hist(confirm, "hist", n.confirm_hist, CONFIRM_BINS);
  cJSON_AddNumberToObject(confirm, "max_us", n.confirm_max_us);
}

static void add_listener(cJSON *root) {
  xSemaphoreTake(s_rx.lock, portMAX_DELAY);
  lt_rx_stats_t st = s_rx.rx->stats;
  rx_extra_t x = s_rx.x;
  bool started = s_rx.rx->started;
  bool decode = s_rx.decode;
  xSemaphoreGive(s_rx.lock);

  cJSON *o = cJSON_AddObjectToObject(root, "listener");
  cJSON_AddBoolToObject(o, "receiving", started);
  cJSON_AddNumberToObject(o, "bad_packets", st.bad_packets);
  if (!started) {
    return;
  }
  char text[20];
  snprintf(text, sizeof(text), "%04x", st.stream_id);
  cJSON_AddStringToObject(o, "stream_id", text);
  snprintf(text, sizeof(text), MACSTR, MAC2STR(x.sender));
  cJSON_AddStringToObject(o, "sender", text);
  cJSON_AddStringToObject(o, "format",
                          st.format == LT_FORMAT_AC3    ? "ac3"
                          : st.format == LT_FORMAT_PCM  ? "pcm"
                          : st.format == LT_FORMAT_PCM2 ? "pcm2"
                                                        : "pattern");
  if (st.format == LT_FORMAT_PCM || st.format == LT_FORMAT_PCM2) {
    linktest_player_status(cJSON_AddObjectToObject(o, "player"));
  }
  cJSON_AddNumberToObject(o, "streams", st.streams);
  cJSON_AddNumberToObject(o, "copies", st.copy_count);
  cJSON_AddNumberToObject(o, "spacing_ms", st.spacing_ms);
  cJSON_AddNumberToObject(o, "rate", st.rate_mbps);
  cJSON_AddNumberToObject(o, "frame_len", st.frame_len);
  cJSON_AddNumberToObject(o, "run_s",
                          (double)(x.last_us - x.first_us) / 1000000.0);
  cJSON_AddNumberToObject(
      o, "idle_s", (double)(esp_timer_get_time() - x.last_us) / 1000000.0);
  cJSON_AddNumberToObject(o, "first_frame", st.first_frame_no);
  cJSON_AddNumberToObject(o, "last_frame", st.last_frame_no);
  cJSON_AddNumberToObject(o, "packets", st.packets);
  cJSON_AddNumberToObject(o, "dup_packets", st.dup_packets);
  cJSON_AddNumberToObject(o, "late_packets", st.late_packets);
  cJSON_AddNumberToObject(o, "frames_first", st.frames_first);
  cJSON_AddNumberToObject(o, "frames_recovered", st.frames_recovered);
  cJSON_AddNumberToObject(o, "frames_lost", st.frames_lost);
  cJSON_AddNumberToObject(o, "frames_partial", st.frames_partial);
  add_hist(o, "done_by_copy", st.done_by_copy, LT_MAX_COPIES);
  cJSON_AddNumberToObject(o, "fec_data", st.fec_k);
  cJSON_AddNumberToObject(o, "fec_parity", st.fec_m);
  add_hist(o, "done_at_shard", st.done_at_shard, st.fec_k + st.fec_m);
  add_hist(o, "burst_hist", st.burst_hist, LT_BURST_BINS);
  cJSON_AddNumberToObject(o, "burst_max", st.burst_max);
  // Newest first. A frame number places a burst on the sender's clock; the
  // age places it on this board's.
  uint32_t now_us = (uint32_t)esp_timer_get_time();
  cJSON *log = cJSON_AddArrayToObject(o, "bursts");
  for (uint32_t i = 0; i < LT_BURST_LOG && i < st.bursts; i++) {
    add_burst(log, &st.burst_log[(st.bursts - 1 - i) % LT_BURST_LOG], now_us);
  }
  if (st.burst_longest.frames != 0) {
    add_burst(cJSON_AddArrayToObject(o, "burst_longest"), &st.burst_longest,
              now_us);
  }
  add_jitter(o, "jitter_radio", &st.jitter_mac);
  add_jitter(o, "jitter_callback", &st.jitter_cb);
  cJSON *late = cJSON_AddObjectToObject(o, "lateness");
  add_hist(late, "hist", st.lateness.hist, LT_LATE_BINS);
  cJSON_AddNumberToObject(late, "max_us", st.lateness.max_us);
  cJSON *holds = cJSON_AddObjectToObject(o, "holds");
  add_hist(holds, "phase_hist", x.hold_phase, HOLD_PHASE_BINS);
  add_hist(holds, "phase_hist_long", x.hold_phase_long, HOLD_PHASE_BINS);
  cJSON_AddNumberToObject(o, "callback_lag_min_us", x.cb_lag_min_us);
  cJSON_AddNumberToObject(o, "callback_lag_max_us", x.cb_lag_max_us);
  cJSON_AddNumberToObject(o, "rssi_min", st.rssi_min);
  cJSON_AddNumberToObject(o, "rssi_max", st.rssi_max);
  cJSON_AddNumberToObject(o, "rssi_avg",
                          st.packets ? (double)st.rssi_sum / st.packets : 0.0);
  cJSON_AddNumberToObject(o, "ac3_crc_fail", x.ac3_crc_fail);
  cJSON_AddNumberToObject(o, "pattern_fail", x.pattern_fail);

  cJSON *d = cJSON_AddObjectToObject(o, "decode");
  cJSON_AddBoolToObject(d, "enabled", decode);
  cJSON_AddNumberToObject(d, "frames", x.decoded);
  cJSON_AddNumberToObject(d, "errors", x.decode_err);
  cJSON_AddNumberToObject(d, "dropped", x.decode_dropped);
  cJSON_AddNumberToObject(d, "max_us", x.decode_max_us);
  double avg = x.decoded ? (double)x.decode_sum_us / x.decoded : 0.0;
  cJSON_AddNumberToObject(d, "avg_us", avg);
  // Of one core, at one frame every 32 ms.
  cJSON_AddNumberToObject(d, "load_pct", avg * 100.0 / AC3_FRAME_US);
}

char *linktest_status_json(void) {
  cJSON *root = cJSON_CreateObject();
  cJSON_AddBoolToObject(root, "ready", s_ready);
  if (s_ready) {
    char mac[18];
    wifi_get_mac_str(mac, sizeof(mac));
    cJSON_AddStringToObject(root, "mac", mac);
    uint8_t channel = 0;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&channel, &second);
    cJSON_AddNumberToObject(root, "channel", channel);
    cJSON_AddBoolToObject(root, "wifi_connected", wifi_is_connected());
    char country[3] = "";
    if (esp_wifi_get_country_code(country) == ESP_OK) {
      country[2] = '\0';
      cJSON_AddStringToObject(root, "country", country);
    }
    int8_t power = 0;
    if (esp_wifi_get_max_tx_power(&power) == ESP_OK) {
      cJSON_AddNumberToObject(root, "tx_power", power);
    }
    uint32_t version = 0;
    esp_now_get_version(&version);
    cJSON_AddNumberToObject(root, "espnow_version", version);
    cJSON_AddNumberToObject(root, "uptime_s",
                            (double)esp_timer_get_time() / 1000000.0);
    add_sender(root);
    add_listener(root);
  }
  char *text = cJSON_PrintUnformatted(root);
  cJSON_Delete(root);
  return text;
}

// ============================================================================
// UART console, for a sender that is not on Wi-Fi
// ============================================================================

#ifdef LINKTEST_CONSOLE
// "lt" prints the status; "lt copies=3 spacing_ms=5" changes settings and
// starts a new run.
static int console_lt(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    char *eq = strchr(argv[i], '=');
    if (eq == NULL) {
      printf("expected key=value, got %s\n", argv[i]);
      return 1;
    }
    *eq = '\0';
    esp_err_t err = linktest_set(argv[i], atoi(eq + 1));
    if (err != ESP_OK) {
      printf("%s: %s\n", argv[i], esp_err_to_name(err));
      return 1;
    }
  }
  if (argc > 1) {
    linktest_apply();
  }
  char *text = linktest_status_json();
  if (text != NULL) {
    printf("%s\n", text);
    free(text);
  }
  return 0;
}

static void console_start(void) {
  esp_console_repl_t *repl = NULL;
  esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
  repl_config.prompt = "lt>";
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
  esp_console_dev_usb_serial_jtag_config_t dev_config =
      ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
  esp_err_t made =
      esp_console_new_repl_usb_serial_jtag(&dev_config, &repl_config, &repl);
#else
  esp_console_dev_uart_config_t uart_config =
      ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
  esp_err_t made = esp_console_new_repl_uart(&uart_config, &repl_config, &repl);
#endif
  const esp_console_cmd_t cmd = {
      .command = "lt",
      .help = "Link test: status, or key=value settings",
      .func = console_lt,
  };
  if (made != ESP_OK || esp_console_cmd_register(&cmd) != ESP_OK ||
      esp_console_start_repl(repl) != ESP_OK) {
    ESP_LOGW(TAG, "No console for the link test");
  }
}
#endif

// ============================================================================
// Start
// ============================================================================

esp_err_t linktest_init(void) {
  if (s_ready) {
    return ESP_ERR_INVALID_STATE;
  }

  s_tx.lock = xSemaphoreCreateMutex();
  s_rx.lock = xSemaphoreCreateMutex();
  s_tx.parser = alloc_big(sizeof(*s_tx.parser));
  s_rx.rx = alloc_big(sizeof(*s_rx.rx));
  s_rx.jobs = xQueueCreate(DECODE_POOL, sizeof(decode_job_t));
  s_rx.free_bufs = xQueueCreate(DECODE_POOL, sizeof(uint8_t));
  bool ok = s_tx.lock != NULL && s_rx.lock != NULL && s_tx.parser != NULL &&
            s_rx.rx != NULL && s_rx.jobs != NULL && s_rx.free_bufs != NULL;
  for (int i = 0; ok && i < TX_POOL; i++) {
    s_tx.rec[i].data = alloc_big(LT_MAX_FRAME);
    ok = s_tx.rec[i].data != NULL;
  }
  for (uint8_t i = 0; ok && i < DECODE_POOL; i++) {
    s_rx.bufs[i] = alloc_big(LT_MAX_FRAME);
    ok = s_rx.bufs[i] != NULL;
    if (ok) {
      xQueueSend(s_rx.free_bufs, &i, 0);
    }
  }
  if (!ok) {
    ESP_LOGE(TAG, "No memory for the link test");
    return ESP_ERR_NO_MEM;
  }
  iec61937_init(s_tx.parser, on_burst, NULL);
  lt_rx_init(s_rx.rx, on_frame, NULL);
  s_rx.decode = true;

  // A radio that sleeps between beacons would sleep through frames.
  esp_wifi_set_ps(WIFI_PS_NONE);

  esp_err_t err = esp_now_init();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_now_init failed: %s", esp_err_to_name(err));
    return err;
  }
  esp_now_peer_info_t peer = {.channel = 0, .ifidx = WIFI_IF_STA};
  memcpy(peer.peer_addr, BROADCAST, ESP_NOW_ETH_ALEN);
  err = esp_now_add_peer(&peer);
  if (err == ESP_OK) {
    err = esp_now_register_recv_cb(on_recv);
  }
  if (err == ESP_OK) {
    err = esp_now_register_send_cb(on_sent);
  }
  if (err == ESP_OK) {
    err = esp_wifi_register_80211_tx_cb(on_raw_sent);
  }
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "ESP-NOW setup failed: %s", esp_err_to_name(err));
    esp_now_deinit();
    return err;
  }

  s_tx.copies = 2;
  s_tx.spacing_ms = 5;
  s_tx.rate_mbps = 24;
  s_tx.pcm_slots = 2;
  s_tx.pcm_frame_ms = 2;
  s_tx.pat_period_ms = 32;
  s_tx.pcm_request = -1;
  s_tx.tx_lock = true;
  s_tx.give_up_ms = 20;
  s_tx.relay_samples = LT_PCM_SAMPLES;
  s_tx.rate_err = apply_rate(s_tx.rate_mbps);
  new_run();

  if (xTaskCreatePinnedToCore(sender_task, "lt_send", SENDER_TASK_STACK, NULL,
                              SENDER_TASK_PRIO, &s_tx.task,
                              TASK_CORE) != pdPASS ||
      xTaskCreatePinnedToCore(decode_task, "lt_decode", DECODE_TASK_STACK, NULL,
                              DECODE_TASK_PRIO, NULL, TASK_CORE) != pdPASS ||
      xTaskCreatePinnedToCore(diag_task, "lt_diag", 4096, NULL, 1, NULL,
                              TASK_CORE) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create the link test's tasks");
    return ESP_ERR_NO_MEM;
  }
  const esp_timer_create_args_t tick = {.callback = tick_cb, .name = "lt_tick"};
  esp_timer_handle_t timer = NULL;
  err = esp_timer_create(&tick, &timer);
  if (err == ESP_OK) {
    err = esp_timer_start_periodic(timer, 1000);
  }
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Link test timer failed: %s", esp_err_to_name(err));
    return err;
  }

  s_ready = true;
#ifdef LINKTEST_CONSOLE
  console_start();
#endif
  uint32_t version = 0;
  esp_now_get_version(&version);
  ESP_LOGI(TAG, "Link test ready: ESP-NOW v%" PRIu32 ", %u Mbps (%s)", version,
           s_tx.rate_mbps, esp_err_to_name(s_tx.rate_err));
  return ESP_OK;
}
